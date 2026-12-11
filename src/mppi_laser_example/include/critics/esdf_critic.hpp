#ifndef MPPI_CRITICS_ESDF_CRITIC_HPP_
#define MPPI_CRITICS_ESDF_CRITIC_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <vector>

#include "rc_esdf.h"
#include "critics/critic_function.hpp"
#include "critics/critic_data.hpp"

namespace mppi
{

class EsdfCritic : public CriticFunction
{
public:
    void initialize() override {}

    void setParams(float weight, float collision_cost,
                   float d_hard, float d_margin, float cost_scaling,
                   float near_goal_distance,
                   double esdf_width, double esdf_height, double esdf_resolution,
                   float obstacle_range, int check_step,
                   float grad_weight = 0.5f,
                   float robot_radius = 0.25f,
                   float prefilter_threshold = 2.0f)
    {
        weight_ = std::max(0.0f, weight);
        collision_cost_ = std::max(0.0f, collision_cost);
        d_hard_ = std::isfinite(d_hard) ? d_hard : 0.0f;
        d_margin_ = std::isfinite(d_margin) ? std::max(d_hard_, d_margin) : d_hard_;
        cost_scaling_ = std::max(0.0f, cost_scaling);
        near_goal_distance_ = std::max(0.0f, near_goal_distance);
        check_step_ = std::max(1, check_step);
        grad_weight_ = std::isfinite(grad_weight) ? std::clamp(grad_weight, 0.0f, 1.0f) : 0.0f;
        robot_radius_ = std::isfinite(robot_radius) ? std::max(0.0f, robot_radius) : 0.0f;
        preferred_cell_size_ = std::max(0.0f, std::min(obstacle_range, prefilter_threshold));
        esdf_map_.initialize(esdf_width, esdf_height, esdf_resolution);
        updateIndex();
    }

    void setFootprint(const std::vector<Point2D>& footprint)
    {
        std::vector<Eigen::Vector2d> polygon;
        polygon.reserve(footprint.size());
        footprint_radius_ = 0.0;
        for (const auto& pt : footprint) {
            polygon.emplace_back(pt.x, pt.y);
            footprint_radius_ = std::max(footprint_radius_, std::hypot(double(pt.x), double(pt.y)));
        }
        esdf_map_.generateFromPolygon(polygon);
        updateIndex();
    }

    void setObstacles(const std::vector<Point2D>& obstacles)
    {
        obstacles_ = obstacles;
        updateIndex();
    }

    bool isEsdfInitialized() const { return esdf_map_.ready(); }
    bool active() const { return enabled_ && isEsdfInitialized(); }
    bool samplingEnabled() const { return active() && grad_weight_ > 0.0f; }

    void setVoxelSize(float size)
    {
        voxel_size_ = std::isfinite(size) ? std::max(0.0f, size) : 0.0f;
        updateIndex();
    }

    void setRobotRadius(float radius)
    {
        robot_radius_ = std::isfinite(radius) ? std::max(0.0f, radius) : 0.0f;
        updateIndex();
    }

    void score(CriticData& data) override
    {
        if (!active() || !hasObstacles(data.dynamic_obstacles)) return;
        const Pose2D goal = data.goal ? *data.goal : data.path.getGoal();
        const bool near_goal =
            std::hypot(data.state.pose.x - goal.x, data.state.pose.y - goal.y) < near_goal_distance_;
        const size_t batch_size = data.trajectories.x.shape(0);
        const size_t steps = data.trajectories.x.shape(1);
        size_t collision_count = 0;

        for (size_t i = 0; i < batch_size; ++i) {
            float cost = 0.0f;
            for (size_t j = 0; j < steps; ++j) {
                const bool soft = !near_goal && (j % check_step_ == 0 || j + 1 == steps);
                const double limit = soft ? d_margin_ : d_hard_;
                const auto result = clearanceAt(data.trajectories, i, j, data.dynamic_obstacles, limit);
                if (result.distance <= d_hard_) {
                    if (data.collisions) (*data.collisions)[i] = true;
                    ++collision_count;
                    cost = collision_cost_;
                    break;
                }
                if (soft && result.distance < d_margin_) {
                    const double gap = result.distance - d_hard_;
                    const double margin = d_margin_ - d_hard_;
                    const size_t remainder = j % check_step_;
                    const size_t span = remainder == 0 ? std::min(j, check_step_) : remainder;
                    cost += weight_ * data.model_dt * span *
                            std::exp(-cost_scaling_ * gap) * (1.0 - gap / margin);
                }
            }
            data.costs(i) += cost;
        }
        if (collision_count == batch_size && batch_size > 0) data.fail_flag = true;
    }

    bool collides(const Trajectories& trajectory,
                  const std::vector<ObstaclePrediction>& dynamic_obstacles) const
    {
        if (!active() || !hasObstacles(&dynamic_obstacles)) return false;
        for (size_t j = 0; j < trajectory.x.shape(1); ++j) {
            if (clearanceAt(trajectory, 0, j, &dynamic_obstacles, d_hard_).distance <= d_hard_) {
                return true;
            }
        }
        return false;
    }

    Twist2D samplingDirection(const Trajectories& nominal, size_t step,
                              const std::vector<ObstaclePrediction>& dynamic_obstacles) const
    {
        return samplingDirection({nominal.x(0, step), nominal.y(0, step), nominal.yaws(0, step)},
                                 nominal.times(0, step), dynamic_obstacles);
    }

    Twist2D samplingDirection(const Pose2D& pose, float time,
                              const std::vector<ObstaclePrediction>& dynamic_obstacles) const
    {
        if (!samplingEnabled() || !hasObstacles(&dynamic_obstacles)) return {};
        const auto result = clearanceAt(pose, time, &dynamic_obstacles, d_margin_);
        if (result.distance >= d_margin_) return {};

        const double band = std::max(1e-6, double(d_margin_) - d_hard_);
        const double gain = grad_weight_ * std::clamp((d_margin_ - result.distance) / band, 0.0, 1.0);
        const auto& g = result.gradient;
        const auto& p = result.point;
        // Derivative with respect to robot motion in the body frame.
        const double yaw = (g.x() * p.y() - g.y() * p.x()) / std::max(0.05, footprint_radius_);
        return {float(-gain * g.x()), float(-gain * g.y()),
                float(gain * std::clamp(yaw, -1.0, 1.0))};
    }

private:
    using Cell = std::array<double, 2>;
    struct CellHash
    {
        size_t operator()(const Cell& cell) const
        {
            const size_t x = std::hash<double>{}(cell[0]);
            const size_t y = std::hash<double>{}(cell[1]);
            return x ^ (y + 0x9e3779b9u + (x << 6) + (x >> 2));
        }
    };

    struct Clearance
    {
        double distance = std::numeric_limits<double>::infinity();
        Eigen::Vector2d point = Eigen::Vector2d::Zero();
        Eigen::Vector2d gradient = Eigen::Vector2d::Zero();
    };

    bool hasObstacles(const std::vector<ObstaclePrediction>* dynamic) const
    {
        return !bins_.empty() || (dynamic && !dynamic->empty());
    }

    Cell cellAt(double x, double y) const
    {
        return {std::floor(x / cell_size_), std::floor(y / cell_size_)};
    }

    void updateIndex()
    {
        bins_.clear();
        if (!isEsdfInitialized()) return;
        const double reach = std::max(footprint_radius_, double(robot_radius_)) + std::max(0.0f, d_margin_);
        cell_size_ = std::max({0.05, reach * 0.5, double(voxel_size_),
                               std::min(reach, double(preferred_cell_size_))});
        for (const auto& p : obstacles_) {
            if (std::isfinite(p.x) && std::isfinite(p.y)) bins_[cellAt(p.x, p.y)].push_back(p);
        }
    }

    Clearance clearanceAt(const Trajectories& trajectories, size_t row, size_t step,
                          const std::vector<ObstaclePrediction>* dynamic, double limit) const
    {
        return clearanceAt({trajectories.x(row, step), trajectories.y(row, step),
                            trajectories.yaws(row, step)}, trajectories.times(row, step), dynamic, limit);
    }

    Clearance clearanceAt(const Pose2D& pose, float time,
                          const std::vector<ObstaclePrediction>* dynamic, double limit) const
    {
        const double x = pose.x;
        const double y = pose.y;
        const double yaw = pose.theta;
        const double reach = std::max(footprint_radius_, double(robot_radius_)) + std::max(0.0, limit) + 1e-9;
        const double cos_yaw = std::cos(yaw);
        const double sin_yaw = std::sin(yaw);
        Clearance best;
        const auto consider = [&](double ox, double oy, double radius) {
            const double dx = ox - x;
            const double dy = oy - y;
            const double search = std::max(0.0, footprint_radius_ +
                                             std::min(limit, best.distance) + radius + 1e-9);
            if (!(dx * dx + dy * dy <= search * search)) return;
            const Eigen::Vector2d point(dx * cos_yaw + dy * sin_yaw,
                                       -dx * sin_yaw + dy * cos_yaw);
            double distance;
            Eigen::Vector2d grad;
            if (esdf_map_.query(point, distance, grad) && distance - radius < best.distance) {
                best = {distance - radius, point, grad};
            }
        };

        if (!bins_.empty()) {
            const Cell first = cellAt(x - reach, y - reach);
            const Cell last = cellAt(x + reach, y + reach);
            for (int iy = 0; iy <= last[1] - first[1]; ++iy) {
                for (int ix = 0; ix <= last[0] - first[0]; ++ix) {
                    const auto bin = bins_.find({first[0] + ix, first[1] + iy});
                    if (bin == bins_.end()) continue;
                    for (const auto& p : bin->second) consider(p.x, p.y, 0.0);
                }
            }
        }

        if (dynamic) {
            for (const auto& obs : *dynamic) {
                if (!std::isfinite(obs.radius)) continue;
                const auto pred = obs.positionAt(time);
                consider(pred.x, pred.y, std::max(0.0f, obs.radius));
            }
        }
        return best;
    }

    RcEsdfMap esdf_map_;
    std::vector<Point2D> obstacles_;
    std::unordered_map<Cell, std::vector<Point2D>, CellHash> bins_;
    double footprint_radius_ = 0.0;
    double cell_size_ = 0.05;
    float preferred_cell_size_ = 2.0f;
    float weight_ = 5.0f;
    float collision_cost_ = 100000.0f;
    float d_hard_ = 0.0f;
    float d_margin_ = 0.3f;
    float cost_scaling_ = 5.0f;
    float near_goal_distance_ = 0.3f;
    size_t check_step_ = 1;
    float voxel_size_ = 0.1f;
    float grad_weight_ = 0.5f;
    float robot_radius_ = 0.25f;
};

}

#endif
