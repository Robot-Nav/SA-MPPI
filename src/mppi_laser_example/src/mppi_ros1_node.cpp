#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/LaserScan.h>
#include <tf/transform_listener.h>

#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include <algorithm>

#include "controller.hpp"

class MPPIRos1Node
{
public:
    MPPIRos1Node(ros::NodeHandle& nh, ros::NodeHandle& pnh)
        : nh_(nh), pnh_(pnh)
    {
        initController();

        path_sub_ = nh_.subscribe("plan", 1, &MPPIRos1Node::pathCallback, this);
        odom_sub_ = nh_.subscribe("odom", 10, &MPPIRos1Node::odomCallback, this);
        scan_sub_ = nh_.subscribe("scan", 10, &MPPIRos1Node::scanCallback, this);

        cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("cmd_vel", 10);
        debug_traj_pub_ = nh_.advertise<nav_msgs::Path>("debug_optimal_trajectory", 10);

        control_timer_ = nh_.createTimer(ros::Duration(control_period_ms_ / 1000.0),
                                         &MPPIRos1Node::controlLoop, this);

        ROS_INFO("MPPI ROS1 Node initialized.");
    }

private:
    void initController()
    {
        mppi::OptimizerSettings settings;
        
        // MPPI核心参数 - 由于ROS1不支持unsigned int的param，使用中间int变量
        // 默认值与YAML文件保持一致
        int batch_size_tmp, time_steps_tmp, iteration_count_tmp, thread_count_tmp;
        pnh_.param("batch_size", batch_size_tmp, 1300);
        pnh_.param("time_steps", time_steps_tmp, 90);
        pnh_.param("iteration_count", iteration_count_tmp, 1);
        pnh_.param("thread_count", thread_count_tmp, 4);
        settings.batch_size = static_cast<unsigned int>(std::max(1, batch_size_tmp));
        settings.time_steps = static_cast<unsigned int>(std::max(1, time_steps_tmp));
        settings.iteration_count = static_cast<unsigned int>(std::max(1, iteration_count_tmp));
        settings.thread_count = static_cast<unsigned int>(std::max(1, thread_count_tmp));

        pnh_.param("model_dt", settings.model_dt, 0.05f);
        pnh_.param("temperature", settings.temperature, 0.3f);
        pnh_.param("gamma", settings.gamma, 0.015f);
        pnh_.param("steering_smoothness_weight", settings.steering_smoothness_weight, 0.6f);

        // 路径裁剪距离参数
        pnh_.param("prune_distance", prune_distance_, 2.0f);
        settings.prune_distance = prune_distance_;

        // 目标到达容差
        pnh_.param("goal_tolerance", goal_tolerance_, 0.30f);
 
         // 控制约束 - float类型（与YAML保持一致）
        pnh_.param("vx_max", settings.base_constraints.vx_max, 1.0f);
        pnh_.param("vx_min", settings.base_constraints.vx_min, 0.0f);
        pnh_.param("vy_max", settings.base_constraints.vy_max, 0.5f);
        pnh_.param("wz_max", settings.base_constraints.wz_max, 2.5f);
        pnh_.param("ax_max", settings.base_constraints.ax_max, 1.6f);
        pnh_.param("ay_max", settings.base_constraints.ay_max, 2.0f);
        pnh_.param("az_max", settings.base_constraints.az_max, 3.2f);
        pnh_.param("collision_cost_threshold", settings.base_constraints.collision_cost_threshold, 5000.0f);

        settings.constraints = settings.base_constraints;

        // 噪声采样标准差 - float类型（与YAML保持一致）
        pnh_.param("vx_std", settings.sampling_std.vx, 0.30f);
        pnh_.param("vy_std", settings.sampling_std.vy, 0.0f);
        pnh_.param("wz_std", settings.sampling_std.wz, 0.30f);

        // SG滤波器参数 - bool类型
        pnh_.param("use_sg_filter", settings.use_sg_filter, false);
        pnh_.param("shift_control_sequence", settings.shift_control_sequence, false);
        pnh_.param("retry_attempt_limit", settings.retry_attempt_limit, 1);
        pnh_.param("use_mean_normalization", settings.use_mean_normalization, false);
        pnh_.param("adaptive_temperature", settings.adaptive_temperature, false);
        pnh_.param("adaptive_temperature_min", settings.adaptive_temperature_min, 0.1f);
        pnh_.param("adaptive_temperature_max", settings.adaptive_temperature_max, 1.0f);

        // 运动模型参数
        std::string motion_model_str;
        pnh_.param("motion_model", motion_model_str, std::string("DiffDrive"));
        double ackermann_radius;
        pnh_.param("ackermann_min_turning_radius", ackermann_radius, 0.2);

        controller_ = std::make_unique<mppi::MPPIController>();
        controller_->initialize(settings, motion_model_str, ackermann_radius);

        ROS_INFO("vx_min = %f", settings.base_constraints.vx_min);

        // 设置ObstaclesCritic参数
        if (auto* critic = controller_->getObstaclesCritic()) {
            double repulsion_weight, critical_weight, collision_cost, collision_margin;
            double inflation_radius, cost_scaling, near_goal_distance, robot_radius;
            double grid_resolution;
            int grid_width, grid_height;
            bool consider_footprint;
            
            // 障碍物参数（与YAML保持一致）
            pnh_.param("obstacle_repulsion_weight", repulsion_weight, 0.5);
            pnh_.param("obstacle_critical_weight", critical_weight, 20.0);
            pnh_.param("obstacle_collision_cost", collision_cost, 10000.0);
            pnh_.param("obstacle_collision_margin", collision_margin, 0.8);
            pnh_.param("obstacle_inflation_radius", inflation_radius, 2.0);
            pnh_.param("obstacle_cost_scaling", cost_scaling, 5.0);
            pnh_.param("obstacle_near_goal_distance", near_goal_distance, 0.3);
            pnh_.param("robot_radius", robot_radius, 0.25);
            pnh_.param("grid_resolution", grid_resolution, 0.05);
            pnh_.param("grid_width", grid_width, 100);
            pnh_.param("grid_height", grid_height, 100);
            pnh_.param("consider_footprint", consider_footprint, false);
            
            std::vector<double> footprint_vec;
            pnh_.param("footprint", footprint_vec, std::vector<double>());
            
            // 转换footprint为Point2D向量
            std::vector<mppi::Point2D> footprint;
            if (consider_footprint && !footprint_vec.empty()) {
                for (size_t i = 0; i + 1 < footprint_vec.size(); i += 2) {
                    footprint.emplace_back(footprint_vec[i], footprint_vec[i+1]);
                }
            }
            
            critic->setParams(repulsion_weight, collision_cost,
                             collision_margin, inflation_radius, cost_scaling,
                             near_goal_distance, robot_radius, grid_resolution,
                             grid_width, grid_height, consider_footprint, footprint);
            
            // 设置机器人半径
            controller_->setRobotRadius(robot_radius);
        }
        
        // 设置路径对齐障碍物检查半径（与YAML保持一致）
        double path_align_check_radius;
        pnh_.param("path_align_obstacle_check_radius", path_align_check_radius, 0.10);
        controller_->setPathAlignObstacleCheckRadius(path_align_check_radius);

        // Path Align Critic（与YAML保持一致）
        if (auto* critic = controller_->getPathAlignCritic()) {
            double weight, threshold, max_occupancy_ratio;
            int offset, traj_step;
            bool use_orientations;
            pnh_.param("path_align_weight", weight, 6.0);
            pnh_.param("path_align_offset", offset, 16);
            pnh_.param("path_align_threshold", threshold, 0.40);
            pnh_.param("path_align_traj_step", traj_step, 3);
            pnh_.param("path_align_max_occupancy_ratio", max_occupancy_ratio, 0.50);
            pnh_.param("path_align_use_orientations", use_orientations, false);
            critic->setParams(weight, offset, threshold, traj_step, max_occupancy_ratio, use_orientations);
        }

        // Path Angle Critic（与YAML保持一致）
        if (auto* critic = controller_->getPathAngleCritic()) {
            double weight, threshold, angle_max;
            int offset, mode;
            pnh_.param("path_angle_weight", weight, 2.0);
            pnh_.param("path_angle_offset", offset, 4);
            pnh_.param("path_angle_threshold", threshold, 0.40);
            pnh_.param("path_angle_max", angle_max, 0.5);
            pnh_.param("path_angle_mode", mode, 0);
            critic->setParams(weight, offset, threshold, angle_max, mode);
        }

        // Path Follow Critic（与YAML保持一致）
        if (auto* critic = controller_->getPathFollowCritic()) {
            double weight, threshold;
            int offset;
            pnh_.param("path_follow_weight", weight, 4.0);
            pnh_.param("path_follow_offset", offset, 7);
            pnh_.param("path_follow_threshold", threshold, 0.6);
            critic->setParams(weight, offset, threshold);
        }

        // Goal Critic
        if (auto* critic = controller_->getGoalCritic()) {
            double weight, threshold;
            pnh_.param("goal_weight", weight, 5.0);
            pnh_.param("goal_threshold", threshold, 1.0);
            critic->setParams(weight, threshold);
        }

        // Goal Angle Critic
        if (auto* critic = controller_->getGoalAngleCritic()) {
            double weight, threshold;
            pnh_.param("goal_angle_weight", weight, 3.0);
            pnh_.param("goal_angle_threshold", threshold, 0.4);
            critic->setParams(weight, threshold);
        }

        // Prefer Forward Critic
        if (auto* critic = controller_->getPreferForwardCritic()) {
            double weight, threshold;
            pnh_.param("prefer_forward_weight", weight, 5.0);
            pnh_.param("prefer_forward_threshold", threshold, 0.5);
            critic->setParams(weight, threshold);
        }

        // Constraint Critic
        if (auto* critic = controller_->getConstraintCritic()) {
            double weight, c_vx_max, c_vx_min, c_vy_max, c_wz_max, min_turning_radius;
            int motion_model_type;
            pnh_.param("constraint_weight", weight, 4.0);
            pnh_.param("constraint_vx_max", c_vx_max, 1.2);
            pnh_.param("constraint_vx_min", c_vx_min, -0.25);
            pnh_.param("constraint_vy_max", c_vy_max, 1.2);
            pnh_.param("constraint_wz_max", c_wz_max, 2.0);
            pnh_.param("ackermann_min_turning_radius", min_turning_radius, 0.2);
            pnh_.param("motion_model_type", motion_model_type, 0);
            critic->setParams(weight, c_vx_max, c_vx_min, c_vy_max, c_wz_max, min_turning_radius, motion_model_type);
        }
        
        // Velocity Deadband Critic
        if (auto* critic = controller_->getVelocityDeadbandCritic()) {
            double weight, vx, vy, wz;
            pnh_.param("velocity_deadband_weight", weight, 35.0);
            pnh_.param("velocity_deadband_vx", vx, 0.05);
            pnh_.param("velocity_deadband_vy", vy, 0.05);
            pnh_.param("velocity_deadband_wz", wz, 0.1);
            critic->setParams(weight, vx, vy, wz);
        }

        // Twirling Critic
        if (auto* critic = controller_->getTwirlingCritic()) {
            double weight, threshold;
            pnh_.param("twirling_weight", weight, 10.0);
            pnh_.param("twirling_threshold", threshold, 0.5);
            critic->setParams(weight, threshold);
        }

        // ESDF Critic (RC-ESDF 形状感知避障)
        if (auto* critic = controller_->getEsdfCritic()) {
            bool use_esdf;
            pnh_.param("use_esdf_critic", use_esdf, false);

            if (use_esdf) {
                double esdf_weight, esdf_collision_cost, esdf_d_hard, esdf_d_margin;
                double esdf_cost_scaling, esdf_near_goal_distance;
                double esdf_width, esdf_height, esdf_resolution;
                double esdf_obstacle_range, esdf_voxel_size;
                int esdf_check_step;
                double esdf_grad_weight, esdf_robot_radius, esdf_prefilter_threshold;

                pnh_.param("esdf_weight", esdf_weight, 5.0);
                pnh_.param("esdf_collision_cost", esdf_collision_cost, 100000.0);
                pnh_.param("esdf_d_hard", esdf_d_hard, 0.0);
                pnh_.param("esdf_d_margin", esdf_d_margin, 0.3);
                pnh_.param("esdf_cost_scaling", esdf_cost_scaling, 5.0);
                pnh_.param("esdf_near_goal_distance", esdf_near_goal_distance, 0.3);
                pnh_.param("esdf_width", esdf_width, 10.0);
                pnh_.param("esdf_height", esdf_height, 10.0);
                pnh_.param("esdf_resolution", esdf_resolution, 0.05);
                pnh_.param("esdf_obstacle_range", esdf_obstacle_range, 5.0);
                pnh_.param("esdf_check_step", esdf_check_step, 2);
                pnh_.param("esdf_voxel_size", esdf_voxel_size, 0.1);
                pnh_.param("esdf_grad_weight", esdf_grad_weight, 0.5);
                pnh_.param("esdf_robot_radius", esdf_robot_radius, 0.25);
                pnh_.param("esdf_prefilter_threshold", esdf_prefilter_threshold, 2.0);

                std::vector<double> esdf_footprint_vec;
                pnh_.param("esdf_footprint", esdf_footprint_vec, std::vector<double>());

                std::vector<mppi::Point2D> esdf_footprint;
                if (esdf_footprint_vec.size() % 2 == 0) {
                    for (size_t i = 0; i + 1 < esdf_footprint_vec.size(); i += 2) {
                        esdf_footprint.emplace_back(esdf_footprint_vec[i], esdf_footprint_vec[i+1]);
                    }
                }

                critic->setFootprint(esdf_footprint);
                critic->setVoxelSize(esdf_voxel_size);
                critic->setParams(esdf_weight, esdf_collision_cost,
                                 esdf_d_hard, esdf_d_margin, esdf_cost_scaling,
                                 esdf_near_goal_distance,
                                 esdf_width, esdf_height, esdf_resolution,
                                 esdf_obstacle_range, esdf_check_step,
                                 esdf_grad_weight, esdf_robot_radius,
                                 esdf_prefilter_threshold);

                if (critic->isEsdfInitialized()) {
                    ROS_INFO("ESDF Critic initialized successfully with %zu footprint points",
                             esdf_footprint.size());

                    if (auto* obs_critic = controller_->getObstaclesCritic()) {
                        obs_critic->setEnabled(false);
                        ROS_INFO("ObstaclesCritic auto-disabled (ESDF takes over obstacle avoidance)");
                    }
                } else {
                    ROS_WARN("ESDF requires a valid simple polygon footprint");
                    critic->setEnabled(false);
                }
            } else {
                critic->setEnabled(false);
            }
        }

        pnh_.param("control_period_ms", control_period_ms_, 50);
        control_period_ms_ = std::max(1, control_period_ms_);
        pnh_.param("scan_timeout", scan_timeout_, 0.5);
    }

    void pathCallback(const nav_msgs::Path::ConstPtr& msg)
    {
        planning_frame_ = msg->header.frame_id;
        std::vector<mppi::Pose2D> path;
        path.reserve(msg->poses.size());
        for (const auto& pose : msg->poses) {
            path.emplace_back(pose.pose.position.x, pose.pose.position.y,
                              tf::getYaw(pose.pose.orientation));
        }
        controller_->setPath(path);
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
    {
        odometry_ = msg;
    }

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg)
    {
        scan_ = msg;
        scan_received_at_ = ros::Time::now();
    }

    tf::Transform transformTo(const std::string& target, const std::string& source,
                              const ros::Time& stamp) const
    {
        if (target == source) return tf::Transform::getIdentity();
        tf::StampedTransform transform;
        tf_listener_.lookupTransform(target, source, stamp, transform);
        return transform;
    }

    void controlLoop(const ros::TimerEvent&)
    {
        if (!odometry_ || controller_->getPath().empty()) {
            cmd_vel_pub_.publish(geometry_msgs::Twist());
            return;
        }
        const std::string frame = planning_frame_.empty() ? odometry_->header.frame_id : planning_frame_;
        const ros::Time now = ros::Time::now();
        if (!scan_ || (scan_timeout_ > 0.0 &&
                       (now - (scan_->header.stamp.isZero() ? scan_received_at_ :
                                                             scan_->header.stamp)).toSec() > scan_timeout_)) {
            cmd_vel_pub_.publish(geometry_msgs::Twist());
            ROS_WARN_THROTTLE(1.0, "Waiting for a current laser scan");
            return;
        }

        try {
            tf::Transform base;
            tf::poseMsgToTF(odometry_->pose.pose, base);
            base = transformTo(frame, odometry_->header.frame_id, odometry_->header.stamp) * base;
            const mppi::Pose2D robot_pose(base.getOrigin().x(), base.getOrigin().y(),
                                          tf::getYaw(base.getRotation()));
            const auto& odom_twist = odometry_->twist.twist;
            const mppi::Twist2D robot_speed(odom_twist.linear.x, odom_twist.linear.y,
                                            odom_twist.angular.z);

            const auto goal = controller_->getPath().getGoal();
            if (std::hypot(robot_pose.x - goal.x, robot_pose.y - goal.y) < goal_tolerance_) {
                cmd_vel_pub_.publish(geometry_msgs::Twist());
                return;
            }

            const auto laser_to_plan = transformTo(frame, scan_->header.frame_id, scan_->header.stamp);
            std::vector<mppi::Point2D> points;
            points.reserve(scan_->ranges.size());
            for (size_t i = 0; i < scan_->ranges.size(); ++i) {
                const float range = scan_->ranges[i];
                if (!std::isfinite(range) || range < scan_->range_min || range > scan_->range_max) continue;
                const double angle = scan_->angle_min + i * scan_->angle_increment;
                const auto p = laser_to_plan * tf::Vector3(range * std::cos(angle), range * std::sin(angle), 0);
                points.emplace_back(p.x(), p.y());
            }

            controller_->updateStaticObstacles(points, robot_pose);
            const auto cmd = controller_->computeVelocityCommands(robot_pose, robot_speed);
            geometry_msgs::Twist twist;
            twist.linear.x = cmd.vx;
            twist.linear.y = cmd.vy;
            twist.angular.z = cmd.wz;
            cmd_vel_pub_.publish(twist);
            publishDebugTrajectory(frame);
        } catch (const tf::TransformException& e) {
            ROS_WARN_THROTTLE(1.0, "MPPI transform unavailable: %s", e.what());
            cmd_vel_pub_.publish(geometry_msgs::Twist());
        } catch (const std::exception& e) {
            ROS_WARN_THROTTLE(1.0, "MPPI compute failed: %s", e.what());
            cmd_vel_pub_.publish(geometry_msgs::Twist());
        }
    }

    void publishDebugTrajectory(const std::string& frame)
    {
        auto optimal_traj = controller_->getOptimizedTrajectory();
        size_t T = optimal_traj.shape(0);
        nav_msgs::Path path_msg;
        path_msg.header.stamp = ros::Time::now();
        path_msg.header.frame_id = frame;
        path_msg.poses.resize(T);
        for (size_t i = 0; i < T; ++i) {
            path_msg.poses[i].header = path_msg.header;
            path_msg.poses[i].pose.position.x = optimal_traj(i, 0);
            path_msg.poses[i].pose.position.y = optimal_traj(i, 1);
            float yaw = optimal_traj(i, 2);
            path_msg.poses[i].pose.orientation.z = std::sin(yaw / 2.0);
            path_msg.poses[i].pose.orientation.w = std::cos(yaw / 2.0);
        }
        debug_traj_pub_.publish(path_msg);
    }

    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    std::unique_ptr<mppi::MPPIController> controller_;
    tf::TransformListener tf_listener_;
    nav_msgs::Odometry::ConstPtr odometry_;
    sensor_msgs::LaserScan::ConstPtr scan_;
    ros::Time scan_received_at_;
    std::string planning_frame_;
    int control_period_ms_;
    float prune_distance_ = 2.0f;
    float goal_tolerance_ = 0.30f;
    double scan_timeout_ = 0.5;

    ros::Subscriber path_sub_;
    ros::Subscriber odom_sub_;
    ros::Subscriber scan_sub_;
    ros::Publisher cmd_vel_pub_;
    ros::Publisher debug_traj_pub_;
    ros::Timer control_timer_;
};

int main(int argc, char * argv[])
{
    ros::init(argc, argv, "mppi_ros1_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");
    
    MPPIRos1Node node(nh, pnh);
    ros::spin();
    
    return 0;
}
