// ============================================================================
// 文件：optimizer.hpp
// 功能：MPPI 优化器核心，执行采样、评分、加权更新
// ============================================================================
#ifndef MPPI_OPTIMIZER_HPP_
#define MPPI_OPTIMIZER_HPP_

#include <cmath>
#include <vector>
#include <thread>
#include <stdexcept>
#include <algorithm>
#include <optional>
#include <array>
#include <limits>

#include <Eigen/Core>
#include <xtensor/xtensor.hpp>
#include <xtensor/xview.hpp>
#include <xtensor/xmath.hpp>
#include <xtensor/xnoalias.hpp>
#include <xtensor/xnorm.hpp>
#include <xtensor/xsort.hpp>

#include "models/types.hpp"
#include "models/constraints.hpp"
#include "models/control_sequence.hpp"
#include "models/state.hpp"
#include "models/trajectories.hpp"
#include "models/path.hpp"
#include "models/optimizer_settings.hpp"
#include "motion_models.hpp"
#include "critics/critic_data.hpp"
#include "critics/critic_manager.hpp"
#include "critics/esdf_critic.hpp"
#include "tools/noise_generator.hpp"
#include "tools/math_utils.hpp"

namespace mppi
{

/**
 * @brief MPPI 优化器核心，执行采样、评分、加权更新
 */
class Optimizer
{
public:
    /**
     * @brief 初始化优化器
     * @param settings 优化器设置
     * @param motion_model 运动模型
     * @param critic_manager 代价函数管理器
     */
    void initialize(const OptimizerSettings & settings,
                    std::shared_ptr<MotionModel> motion_model,
                    CriticManager * critic_manager,
                    const EsdfCritic* esdf_critic = nullptr)
    {
        const auto& sd = settings.sampling_std;
        if (settings.batch_size == 0 || settings.time_steps == 0 ||
            settings.iteration_count == 0 || settings.thread_count == 0 ||
            !std::isfinite(settings.model_dt) || settings.model_dt <= 0.0f ||
            !std::isfinite(settings.temperature) || settings.temperature <= 0.0f ||
            !std::isfinite(settings.base_constraints.az_max) || settings.base_constraints.az_max < 0.0f ||
            !std::isfinite(settings.base_constraints.wz_max) || settings.base_constraints.wz_max < 0.0f ||
            !std::isfinite(sd.vx) || sd.vx < 0.0f || !std::isfinite(sd.vy) || sd.vy < 0.0f ||
            !std::isfinite(sd.wz) || sd.wz < 0.0f) {
            throw std::invalid_argument("Invalid MPPI optimizer settings");
        }
        settings_ = settings;
        esdf_critic_ = esdf_critic;
        motion_model_ = motion_model;
        critic_manager_ = critic_manager;

        motion_model_->setAccelerationConstraints(
            settings_.base_constraints.ax_max,
            settings_.base_constraints.ay_max,
            settings_.base_constraints.az_max,
            settings_.model_dt
        );

        noise_generator_.initialize(settings_, isHolonomic());
        reset();
    }

    /** @brief 重置优化器内部状态 */
    void reset()
    {
        state_.reset(settings_.batch_size, settings_.time_steps);
        control_sequence_.reset(settings_.time_steps);
        settings_.constraints = settings_.base_constraints;
        costs_ = xt::zeros<float>({settings_.batch_size});
        generated_trajectories_.reset(settings_.batch_size, settings_.time_steps);
        nominal_state_.reset(1, settings_.time_steps);
        nominal_trajectory_.reset(1, settings_.time_steps);
        sample_sides_.assign(settings_.batch_size, 0);
        clearDetourSide();
        control_history_[0] = {0.0f, 0.0f, 0.0f};
        control_history_[1] = {0.0f, 0.0f, 0.0f};
        control_history_[2] = {0.0f, 0.0f, 0.0f};
        control_history_[3] = {0.0f, 0.0f, 0.0f};
    }

    /**
     * @brief 计算最优控制指令（主入口）
     * @param robot_pose 当前机器人位姿
     * @param robot_speed 当前机器人速度
     * @param path 全局路径
     * @param path_pts_valid 路径点有效性标志（可选）
     * @return 最优控制量（Twist2D）
     */
    Twist2D evalControl(const Pose2D & robot_pose, const Twist2D & robot_speed, const Path & path,
                        const std::vector<bool> * path_pts_valid = nullptr)
    {
        if (path.empty()) return {};
        if (!std::isfinite(robot_pose.x) || !std::isfinite(robot_pose.y) ||
            !std::isfinite(robot_pose.theta) || !std::isfinite(robot_speed.vx) ||
            !std::isfinite(robot_speed.vy) || !std::isfinite(robot_speed.wz)) {
            throw std::invalid_argument("MPPI requires finite odometry");
        }
        prepare(robot_pose, robot_speed, path, path_pts_valid);
        detour_seen_ = false;
        side_compared_ = false;

        const bool check_esdf = esdf_critic_ && esdf_critic_->active();
        float prev_min_cost = std::numeric_limits<float>::infinity();
        for (size_t iter = 0; iter < settings_.iteration_count; ++iter) {
            float min_cost = optimize();
            for (int retry = 0; !std::isfinite(min_cost) && retry < settings_.retry_attempt_limit; ++retry) {
                control_sequence_.reset(settings_.time_steps);
                min_cost = optimize();
            }
            if (!std::isfinite(min_cost)) {
                reset();
                throw std::runtime_error("MPPI found no feasible trajectory");
            }
            if (std::abs(prev_min_cost - min_cost) < 0.01f && min_cost < 100.0f) break;
            prev_min_cost = min_cost;
        }

        if (!side_compared_) switch_cycles_ = 0;
        if (detour_seen_) {
            clear_cycles_ = 0;
        } else {
            if (detour_side_ != 0 && ++clear_cycles_ >= 5) clearDetourSide();
        }

        if (settings_.use_sg_filter && settings_.time_steps >= 5) {
            const auto unfiltered = control_sequence_;
            savitskyGolayFilter(control_sequence_, control_history_, settings_);
            applyControlSequenceConstraints();
            rolloutNominal();
            if (check_esdf && esdf_critic_->collides(nominal_trajectory_, dynamic_obstacles_)) {
                control_sequence_ = unfiltered;
            }
        }

        rolloutNominal();
        for (size_t j = 0; j < settings_.time_steps; ++j) {
            control_sequence_.vx(j) = nominal_state_.cvx(0, j);
            control_sequence_.vy(j) = nominal_state_.cvy(0, j);
            control_sequence_.wz(j) = nominal_state_.cwz(0, j);
        }
        const Twist2D control = getControlFromSequence();
        updateControlHistory();

        if (settings_.shift_control_sequence) shiftControlSequence();
        return control;
    }

    /** @return 生成的采样轨迹（用于可视化） */
    Trajectories & getGeneratedTrajectories() { return generated_trajectories_; }

    /**
     * @brief 获取最优轨迹（根据更新后的控制序列重新积分）
     * @return 最优轨迹矩阵 (time_steps x 3) [x, y, yaw]
     */
    xt::xtensor<float, 2> getOptimizedTrajectory()
    {
        xt::xtensor<float, 2> trajectory = xt::zeros<float>({settings_.time_steps, 3u});
        for (size_t j = 0; j < settings_.time_steps; ++j) {
            trajectory(j, 0) = nominal_trajectory_.x(0, j);
            trajectory(j, 1) = nominal_trajectory_.y(0, j);
            trajectory(j, 2) = nominal_trajectory_.yaws(0, j);
        }
        return trajectory;
    }

    /** @return 优化器设置 */
    const OptimizerSettings & getSettings() const { return settings_; }
    /** @brief 设置动态障碍物列表 */
    void setDynamicObstacles(const std::vector<ObstaclePrediction> & obstacles) { dynamic_obstacles_ = obstacles; }

private:
    /**
     * @brief 准备本次优化：更新状态中的位姿和速度，存储路径（裁剪后）
     */
    void prepare(const Pose2D & robot_pose, const Twist2D & robot_speed, const Path & path,
                 const std::vector<bool> * path_pts_valid = nullptr)
    {
        state_.pose = robot_pose;
        state_.speed = robot_speed;
        const auto goal = path.getGoal();
        if (std::hypot(goal.x - goal_.x, goal.y - goal_.y) > 0.3f) clearDetourSide();
        goal_ = goal;

        // 找到机器人当前位置在路径上的最近点索引（用于同步裁剪 path_pts_valid）
        size_t closest_idx = 0;
        float min_dist = std::numeric_limits<float>::max();
        for (size_t k = 0; k < path.size(); ++k) {
            float dist = std::hypot(robot_pose.x - path.x(k), robot_pose.y - path.y(k));
            if (dist < min_dist) {
                min_dist = dist;
                closest_idx = k;
            }
        }

        // 裁剪路径，使索引0对应机器人当前位置
        path_ = prunePath(path, robot_pose, settings_.prune_distance);

        // 同步裁剪path_pts_valid：使用 closest_idx 作为偏移量
        if (path_pts_valid && !path_pts_valid->empty()) {
            size_t pruned_size = path_.size();
            pruned_path_pts_valid_.resize(pruned_size);
            for (size_t i = 0; i < pruned_size; ++i) {
                size_t src_idx = closest_idx + i;
                pruned_path_pts_valid_[i] = (src_idx < path_pts_valid->size()) ?
                    (*path_pts_valid)[src_idx] : true;
            }
            path_pts_valid_ = &pruned_path_pts_valid_;
        } else {
            path_pts_valid_ = nullptr;
        }

        settings_.constraints = settings_.base_constraints;
        costs_ = xt::zeros<float>({settings_.batch_size});
    }

    /**
     * @brief 单次优化迭代：生成轨迹、评分、更新控制序列
     */
    float optimize()
    {
        generateNoisedTrajectories();
        CriticData data{state_, generated_trajectories_, path_, costs_,
                        settings_.model_dt, false, motion_model_, findFurthestReachedPathPoint(),
                        &dynamic_obstacles_};
        data.path_pts_valid = path_pts_valid_;
        data.collisions = &collisions_;
        data.goal = &goal_;
        critic_manager_->evalTrajectoriesScores(data);

        const float invalid = std::numeric_limits<float>::infinity();
        if (data.fail_flag) return invalid;
        const bool check_esdf = esdf_critic_ && esdf_critic_->active();
        for (size_t i = 0; i < settings_.batch_size; ++i) {
            if (collisions_[i] || !std::isfinite(costs_(i)) ||
                (!check_esdf && costs_(i) >= settings_.constraints.collision_cost_threshold)) {
                costs_(i) = invalid;
            }
        }

        const size_t best = updateControlSequence();
        if (best == settings_.batch_size) return invalid;
        applyControlSequenceConstraints();

        if (check_esdf) {
            rolloutNominal();
            if (esdf_critic_->collides(nominal_trajectory_, dynamic_obstacles_)) {
                for (size_t j = 0; j < settings_.time_steps; ++j) {
                    control_sequence_.vx(j) = state_.cvx(best, j);
                    control_sequence_.vy(j) = state_.cvy(best, j);
                    control_sequence_.wz(j) = state_.cwz(best, j);
                }
            }
        }
        return costs_(best);
    }

    /**
     * @brief 查找路径上最远可达点索引
     */
    std::optional<size_t> findFurthestReachedPathPoint()
    {
        if (path_.empty() || generated_trajectories_.x.shape(0) == 0) {
            return std::nullopt;
        }

        const size_t batch_size = generated_trajectories_.x.shape(0);
        const size_t path_size = path_.size();
        size_t max_reached_idx = 0;

        for (size_t i = 0; i < batch_size; ++i) {
            float traj_end_x = generated_trajectories_.x(i, settings_.time_steps - 1);
            float traj_end_y = generated_trajectories_.y(i, settings_.time_steps - 1);

            size_t closest_idx = 0;
            float min_dist = std::numeric_limits<float>::max();
            for (size_t j = max_reached_idx; j < path_size; ++j) {
                float dist = std::hypot(traj_end_x - path_.x(j), traj_end_y - path_.y(j));
                if (dist < min_dist) {
                    min_dist = dist;
                    closest_idx = j;
                }
            }
            max_reached_idx = std::max(max_reached_idx, closest_idx);
        }

        return max_reached_idx;
    }

    /**
     * @brief 裁剪路径：移除机器人当前位置之前的路径点
     */
    Path prunePath(const Path& path, const Pose2D& robot_pose, float prune_distance = 1.0f)
    {
        if (path.empty()) return path;

        if (prune_distance < 0) {
            prune_distance = settings_.prune_distance;
        }

        // 找到机器人当前位置在路径上的最近点
        size_t closest_idx = 0;
        float min_dist = std::numeric_limits<float>::max();
        for (size_t k = 0; k < path.size(); ++k) {
            float dist = std::hypot(robot_pose.x - path.x(k), robot_pose.y - path.y(k));
            if (dist < min_dist) {
                min_dist = dist;
                closest_idx = k;
            }
        }

        // 计算从closest_idx开始的路径累计距离，限制在prune_distance内
        float accumulated_dist = 0.0f;
        size_t max_idx = closest_idx;

        for (size_t i = closest_idx + 1; i < path.size(); ++i) {
            float dx = path.x(i) - path.x(i - 1);
            float dy = path.y(i) - path.y(i - 1);
            accumulated_dist += std::hypot(dx, dy);

            if (accumulated_dist >= prune_distance) {
                max_idx = i;
                break;
            }
            max_idx = i;
        }

        // 创建裁剪后的路径
        Path pruned_path;
        size_t new_size = max_idx - closest_idx + 1;
        pruned_path.reset(new_size);

        for (size_t i = 0; i < new_size; ++i) {
            pruned_path.x(i) = path.x(closest_idx + i);
            pruned_path.y(i) = path.y(closest_idx + i);
            pruned_path.yaws(i) = path.yaws(closest_idx + i);
        }

        return pruned_path;
    }

    void generateNoisedTrajectories()
    {
        std::fill(sample_sides_.begin(), sample_sides_.end(), 0);
        noise_generator_.setNoisedControls(state_, control_sequence_);
        noise_generator_.generateNextNoises();

        if (esdf_critic_ && esdf_critic_->active()) {
            for (size_t j = 0; j < settings_.time_steps; ++j) {
                state_.cvx(0, j) = control_sequence_.vx(j);
                state_.cvy(0, j) = control_sequence_.vy(j);
                state_.cwz(0, j) = control_sequence_.wz(j);
            }
            if (esdf_critic_->samplingEnabled() && settings_.batch_size > 1) {
                rolloutNominal();
                const auto& stddev = settings_.sampling_std;
                const size_t first_biased = (settings_.batch_size + 1) / 2;
                for (size_t j = 0; j + 2 < settings_.time_steps; ++j) {
                    // The current measured speed drives the first integration step.
                    const auto direction = esdf_critic_->samplingDirection(
                        nominal_trajectory_, j + 2, dynamic_obstacles_);
                    for (size_t i = first_biased; i < settings_.batch_size; ++i) {
                        state_.cvx(i, j) += stddev.vx * direction.vx;
                        state_.cwz(i, j) += stddev.wz * direction.wz;
                        if (isHolonomic()) state_.cvy(i, j) += stddev.vy * direction.vy;
                    }
                }
                biasSteeringAlongClearance(first_biased);
            }
        }

        applyControlConstraintsBatch(state_);
        motion_model_->applyConstraints(state_.cvx, state_.cvy, state_.cwz);
        motion_model_->predict(state_);
        integrateStateVelocities();
    }

    void biasSteeringAlongClearance(size_t first_biased)
    {
        const auto& limits = settings_.constraints;
        if (isHolonomic() || limits.vx_max <= 0.0f || limits.wz_max <= 0.0f ||
            settings_.time_steps < 3 || settings_.sampling_std.wz == 0.0f) return;

        const float horizon = (settings_.time_steps - 1) * settings_.model_dt;
        const float cruise = 0.55f * limits.vx_max;
        size_t target = 0;
        while (target + 1 < path_.size() &&
               std::hypot(path_.x(target) - state_.pose.x, path_.y(target) - state_.pose.y) < cruise * horizon) {
            ++target;
        }
        const float dx = path_.x(target) - state_.pose.x;
        const float dy = path_.y(target) - state_.pose.y;
        const float course = std::atan2(dy, dx);
        const float travel = std::min(std::hypot(dx, dy), cruise * horizon);
        if (travel < 0.10f) return;

        Eigen::Vector2f clearance_gradient = Eigen::Vector2f::Zero();
        const float cos_course = std::cos(course);
        const float sin_course = std::sin(course);
        for (size_t j = 1; j < settings_.time_steps; ++j) {
            const float t = j * settings_.model_dt;
            const float dist = std::min(travel, cruise * t);
            const Pose2D preview(state_.pose.x + dist * cos_course,
                                 state_.pose.y + dist * sin_course, course);
            const auto gradient = esdf_critic_->samplingDirection(preview, t, dynamic_obstacles_);
            if (gradient.vx < clearance_gradient.x()) {
                clearance_gradient = {gradient.vx, gradient.vy};
            }
        }
        if (clearance_gradient.x() >= -EPSILON) return;

        detour_seen_ = true;
        const Eigen::Vector2f tangent(clearance_gradient.y(), -clearance_gradient.x());
        const Eigen::Vector2f forward = Eigen::Vector2f::UnitX() + 0.5f * clearance_gradient;
        const size_t last = settings_.time_steps - 1;
        for (size_t i = first_biased; i < settings_.batch_size; ++i) {
            // The last angular noise is independent of the controls used in the rollout.
            const float noise = (state_.cwz(i, last) - control_sequence_.wz(last)) /
                                settings_.sampling_std.wz;
            sample_sides_[i] = noise < 0.0f ? -1 : 1;
            const float scale = std::copysign(1.0f + std::min(std::abs(noise), 2.0f), noise);
            const Eigen::Vector2f direction = forward + scale * tangent;
            const float heading_bias = std::atan2(direction.y(), direction.x());
            float yaw = state_.pose.theta;
            float wz = state_.speed.wz;
            for (size_t j = 0; j + 2 < settings_.time_steps; ++j) {
                const float t = j * settings_.model_dt;
                const float taper = std::min(1.0f, (horizon - t) / (0.55f * horizon));
                const float error = shortestAngularDistance(yaw, course + heading_bias * taper);
                const float turn = std::clamp(2.8f * error, -limits.wz_max, limits.wz_max);
                if (settings_.sampling_std.vx > 0.0f) {
                    const float speed = cruise * std::clamp(std::cos(error), 0.25f, 1.0f);
                    state_.cvx(i, j) += speed - control_sequence_.vx(j);
                }
                state_.cwz(i, j) += turn - control_sequence_.wz(j);
                yaw += wz * settings_.model_dt;
                const float max_delta = limits.az_max * settings_.model_dt;
                wz += std::clamp(turn - wz, -max_delta, max_delta);
            }
        }
    }

    void clearDetourSide()
    {
        detour_side_ = 0;
        switch_cycles_ = 0;
        clear_cycles_ = 0;
    }

    int selectDetourSide(float left, float right, float temperature)
    {
        if (!std::isfinite(left) && !std::isfinite(right)) return 0;

        const float current = detour_side_ > 0 ? left : right;
        const float other = detour_side_ > 0 ? right : left;
        if (detour_side_ == 0 || !std::isfinite(current)) {
            detour_side_ = left <= right ? 1 : -1;
            switch_cycles_ = 0;
        } else if (!side_compared_) {
            if (other + 2.0f * temperature < current) {
                if (++switch_cycles_ >= 3) {
                    detour_side_ = -detour_side_;
                    switch_cycles_ = 0;
                }
            } else {
                switch_cycles_ = 0;
            }
        }
        side_compared_ = true;
        return detour_side_;
    }

    void rolloutNominal()
    {
        nominal_state_.pose = state_.pose;
        nominal_state_.speed = state_.speed;
        for (size_t j = 0; j < settings_.time_steps; ++j) {
            nominal_state_.cvx(0, j) = control_sequence_.vx(j);
            nominal_state_.cvy(0, j) = isHolonomic() ? control_sequence_.vy(j) : 0.0f;
            nominal_state_.cwz(0, j) = control_sequence_.wz(j);
        }
        applyControlConstraintsBatch(nominal_state_);
        motion_model_->applyConstraints(nominal_state_.cvx, nominal_state_.cvy, nominal_state_.cwz);
        motion_model_->predict(nominal_state_);
        integrateTrajectory(nominal_trajectory_, nominal_state_, 0);
    }

    /**
     * @brief 对一批含噪声控制量施加边界约束
     */
    void applyControlConstraintsBatch(State & state)
    {
        auto & s = settings_;
        state.cvx = xt::clip(state.cvx, s.constraints.vx_min, s.constraints.vx_max);
        state.cwz = xt::clip(state.cwz, -s.constraints.wz_max, s.constraints.wz_max);
        const float yaw_step = s.constraints.az_max * s.model_dt;
        const float wz_max = s.constraints.wz_max;
        const float wz_lo = std::clamp(state.speed.wz - yaw_step, -wz_max, wz_max);
        const float wz_hi = std::clamp(state.speed.wz + yaw_step, -wz_max, wz_max);
        for (size_t i = 0; i < state.cwz.shape(0); ++i) {
            state.cwz(i, 0) = std::clamp(state.cwz(i, 0), wz_lo, wz_hi);
        }
        if (isHolonomic()) {
            state.cvy = xt::clip(state.cvy, -s.constraints.vy_max, s.constraints.vy_max);
        }
    }

    void integrateTrajectory(Trajectories& trajectories, const State& state, size_t row) const
    {
        const float dt = settings_.model_dt;
        float x = state.pose.x;
        float y = state.pose.y;
        float yaw = state.pose.theta;
        trajectories.x(row, 0) = x;
        trajectories.y(row, 0) = y;
        trajectories.yaws(row, 0) = yaw;
        trajectories.times(row, 0) = 0.0f;
        for (size_t j = 1; j < settings_.time_steps; ++j) {
            yaw += state.wz(row, j - 1) * dt;
            const float c = std::cos(yaw);
            const float s = std::sin(yaw);
            const float vx = state.vx(row, j - 1);
            const float vy = isHolonomic() ? state.vy(row, j - 1) : 0.0f;
            x += (vx * c - vy * s) * dt;
            y += (vx * s + vy * c) * dt;
            trajectories.x(row, j) = x;
            trajectories.y(row, j) = y;
            trajectories.yaws(row, j) = yaw;
            trajectories.times(row, j) = j * dt;
        }
    }

    void integrateStateVelocities()
    {
        const size_t batch_size = settings_.batch_size;
        const size_t num_threads = std::min(settings_.thread_count, settings_.batch_size);
        const size_t chunk = (batch_size + num_threads - 1) / num_threads;
        const auto worker = [&](size_t start, size_t end) {
            for (size_t i = start; i < end; ++i) integrateTrajectory(generated_trajectories_, state_, i);
        };

        std::vector<std::thread> threads;
        for (size_t start = chunk; start < batch_size; start += chunk) {
            threads.emplace_back(worker, start, std::min(start + chunk, batch_size));
        }
        worker(0, chunk);
        for (auto& thread : threads) thread.join();
    }

    size_t updateControlSequence()
    {
        const auto addControlCost = [&](const auto& samples, const auto& nominal, float stddev, size_t i) {
            if (stddev <= 0.0f || settings_.gamma == 0.0f) return;
            float cost = 0.0f;
            for (size_t j = 0; j < settings_.time_steps; ++j) {
                cost += nominal(j) * (samples(i, j) - nominal(j));
            }
            costs_(i) += settings_.gamma * cost / (stddev * stddev);
        };

        size_t best = settings_.batch_size;
        float min_cost = std::numeric_limits<float>::infinity();
        float max_cost = -min_cost;
        float left = min_cost, right = min_cost;
        const float yaw_step = settings_.constraints.az_max * settings_.model_dt;
        const float steering_weight = settings_.time_steps > 1 && yaw_step > EPSILON ?
            settings_.steering_smoothness_weight / ((settings_.time_steps - 1) * yaw_step * yaw_step) : 0.0f;
        for (size_t i = 0; i < settings_.batch_size; ++i) {
            if (!std::isfinite(costs_(i))) continue;
            addControlCost(state_.cvx, control_sequence_.vx, settings_.sampling_std.vx, i);
            addControlCost(state_.cwz, control_sequence_.wz, settings_.sampling_std.wz, i);
            if (isHolonomic()) {
                addControlCost(state_.cvy, control_sequence_.vy, settings_.sampling_std.vy, i);
            }
            if (steering_weight > 0.0f) {
                float variation = 0.0f;
                for (size_t j = 1; j < settings_.time_steps; ++j) {
                    const float delta = state_.wz(i, j) - state_.wz(i, j - 1);
                    variation += delta * delta;
                }
                costs_(i) += steering_weight * variation;
            }
            if (!std::isfinite(costs_(i))) continue;
            if (sample_sides_[i] > 0) left = std::min(left, costs_(i));
            if (sample_sides_[i] < 0) right = std::min(right, costs_(i));
            max_cost = std::max(max_cost, costs_(i));
            if (costs_(i) < min_cost) {
                min_cost = costs_(i);
                best = i;
            }
        }
        if (best == settings_.batch_size) return best;

        float temperature = settings_.temperature;
        if (settings_.adaptive_temperature) {
            const float factor = std::log1p(max_cost - min_cost) / 5.0f;
            temperature = clamp(temperature * (1.0f + factor),
                                settings_.adaptive_temperature_min, settings_.adaptive_temperature_max);
        }
        temperature = std::max(temperature, 1e-3f);

        const int side = selectDetourSide(left, right, temperature);
        if (side != 0 && sample_sides_[best] == -side) {
            min_cost = std::numeric_limits<float>::infinity();
            for (size_t i = 0; i < costs_.size(); ++i) {
                if (sample_sides_[i] != -side && costs_(i) < min_cost) {
                    min_cost = costs_(i);
                    best = i;
                }
            }
        }

        // Subtracting a common offset leaves the normalized weights unchanged.
        std::vector<float> weights(settings_.batch_size, 0.0f);
        float sum_weights = 0.0f;
        for (size_t i = 0; i < weights.size(); ++i) {
            if ((side == 0 || sample_sides_[i] != -side) && std::isfinite(costs_(i))) {
                weights[i] = std::exp((min_cost - costs_(i)) / temperature);
            }
            sum_weights += weights[i];
        }
        for (size_t j = 0; j < settings_.time_steps; ++j) {
            float vx = 0.0f, vy = 0.0f, wz = 0.0f;
            for (size_t i = 0; i < settings_.batch_size; ++i) {
                if (weights[i] == 0.0f) continue;
                vx += weights[i] * state_.cvx(i, j);
                if (isHolonomic()) vy += weights[i] * state_.cvy(i, j);
                wz += weights[i] * state_.cwz(i, j);
            }
            control_sequence_.vx(j) = vx / sum_weights;
            control_sequence_.vy(j) = vy / sum_weights;
            control_sequence_.wz(j) = wz / sum_weights;
        }
        return best;
    }

    /** @brief 对控制序列施加边界约束 */
    void applyControlSequenceConstraints()
    {
        auto & s = settings_;
        for (size_t j = 0; j < settings_.time_steps; ++j) {
            control_sequence_.vx(j) = clamp(control_sequence_.vx(j), s.constraints.vx_min, s.constraints.vx_max);
            control_sequence_.wz(j) = clamp(control_sequence_.wz(j), -s.constraints.wz_max, s.constraints.wz_max);
            if (isHolonomic()) control_sequence_.vy(j) = clamp(control_sequence_.vy(j), -s.constraints.vy_max, s.constraints.vy_max);
        }
    }

    /** @brief 将控制序列左移一位（用于时序平滑） */
    void shiftControlSequence()
    {
        for (size_t j = 0; j < settings_.time_steps - 1; ++j) {
            control_sequence_.vx(j) = control_sequence_.vx(j+1);
            control_sequence_.wz(j) = control_sequence_.wz(j+1);
            if (isHolonomic()) control_sequence_.vy(j) = control_sequence_.vy(j+1);
        }
        control_sequence_.vx(settings_.time_steps - 1) = 0.0f;
        control_sequence_.wz(settings_.time_steps - 1) = 0.0f;
        if (isHolonomic()) control_sequence_.vy(settings_.time_steps - 1) = 0.0f;
    }

    /** @return 当前控制序列的第一个控制量 */
    Twist2D getControlFromSequence()
    {
        return Twist2D(control_sequence_.vx(0),
                       isHolonomic() ? control_sequence_.vy(0) : 0.0f,
                       control_sequence_.wz(0));
    }

    /** @return 是否为全向模型 */
    bool isHolonomic() const { return motion_model_->isHolonomic(); }

    /** @brief 更新控制历史（用于SG滤波） */
    void updateControlHistory()
    {
        control_history_[3] = control_history_[2];
        control_history_[2] = control_history_[1];
        control_history_[1] = control_history_[0];
        control_history_[0] = {control_sequence_.vx(0),
                               isHolonomic() ? control_sequence_.vy(0) : 0.0f,
                               control_sequence_.wz(0)};
    }

    /**
     * @brief Savitzky-Golay滤波器（对整个控制序列滤波）
     */
    void savitskyGolayFilter(ControlSequence & control_sequence,
                             const std::array<Control, 4> & control_history,
                             const OptimizerSettings & settings)
    {
        // 序列太短时跳过滤波，避免过度平滑
        if (settings.time_steps < 10) return;

        const std::vector<float> sg_coeffs = {-0.085714f, 0.342857f, 0.485714f, 0.342857f, -0.085714f};
        const int half_window = 2;

        std::vector<float> vx_temp(control_sequence.vx.begin(), control_sequence.vx.end());
        std::vector<float> vy_temp(control_sequence.vy.begin(), control_sequence.vy.end());
        std::vector<float> wz_temp(control_sequence.wz.begin(), control_sequence.wz.end());

        for (size_t i = 0; i < settings.time_steps; ++i) {
            // vx滤波
            float vx_filtered = 0.0f;
            for (int j = -half_window; j <= half_window; ++j) {
                int idx = static_cast<int>(i) + j;
                float value;
                if (idx < 0) {
                    int hist_idx = -idx - 1;
                    value = (hist_idx < 4) ? control_history[hist_idx].vx : vx_temp[0];
                } else if (idx >= static_cast<int>(settings.time_steps)) {
                    value = vx_temp.back();
                } else {
                    value = vx_temp[idx];
                }
                vx_filtered += sg_coeffs[j + half_window] * value;
            }
            control_sequence.vx(i) = vx_filtered;

            // wz滤波
            float wz_filtered = 0.0f;
            for (int j = -half_window; j <= half_window; ++j) {
                int idx = static_cast<int>(i) + j;
                float value;
                if (idx < 0) {
                    int hist_idx = -idx - 1;
                    value = (hist_idx < 4) ? control_history[hist_idx].wz : wz_temp[0];
                } else if (idx >= static_cast<int>(settings.time_steps)) {
                    value = wz_temp.back();
                } else {
                    value = wz_temp[idx];
                }
                wz_filtered += sg_coeffs[j + half_window] * value;
            }
            control_sequence.wz(i) = wz_filtered;

            // vy滤波（全向模型）
            if (isHolonomic()) {
                float vy_filtered = 0.0f;
                for (int j = -half_window; j <= half_window; ++j) {
                    int idx = static_cast<int>(i) + j;
                    float value;
                    if (idx < 0) {
                        int hist_idx = -idx - 1;
                        value = (hist_idx < 4) ? control_history[hist_idx].vy : vy_temp[0];
                    } else if (idx >= static_cast<int>(settings.time_steps)) {
                        value = vy_temp.back();
                    } else {
                        value = vy_temp[idx];
                    }
                    vy_filtered += sg_coeffs[j + half_window] * value;
                }
                control_sequence.vy(i) = vy_filtered;
            }
        }
    }

private:
    OptimizerSettings settings_;
    std::shared_ptr<MotionModel> motion_model_;
    CriticManager * critic_manager_ = nullptr;
    State state_;
    ControlSequence control_sequence_;
    Trajectories generated_trajectories_;
    Path path_;
    xt::xtensor<float, 1> costs_;
    NoiseGenerator noise_generator_;
    const EsdfCritic* esdf_critic_ = nullptr;
    State nominal_state_;
    Trajectories nominal_trajectory_;
    Pose2D goal_;
    std::vector<bool> collisions_;
    std::vector<ObstaclePrediction> dynamic_obstacles_;
    std::vector<int> sample_sides_;
    int detour_side_ = 0;
    unsigned int switch_cycles_ = 0;
    unsigned int clear_cycles_ = 0;
    bool detour_seen_ = false;
    bool side_compared_ = false;

    std::array<Control, 4> control_history_;

    const std::vector<bool> * path_pts_valid_ = nullptr;
    std::vector<bool> pruned_path_pts_valid_;
};

} // namespace mppi

#endif // MPPI_OPTIMIZER_HPP_
