#include <chrono>
#include <cmath>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "turtlebot_commander/PID/PID.h"

using namespace std::chrono_literals;

struct Waypoint {
    double x;
    double y;
};

// ==========================================
// 1. PATH SMOOTHER CLASS (Catmull-Rom)
// ==========================================
class PathSmoother {
public:
    static std::vector<Waypoint> generateSmoothPath(const std::vector<Waypoint> &waypoints, int points_per_segment = 15) {
        std::vector<Waypoint> smooth_path;
        if (waypoints.size() < 2) return waypoints;

        std::vector<Waypoint> pts = waypoints;
        pts.insert(pts.begin(), waypoints.front()); 
        pts.push_back(waypoints.back());            

        for (size_t i = 1; i < pts.size() - 2; ++i) {
            for (int j = 0; j <= points_per_segment; ++j) {
                double t = static_cast<double>(j) / points_per_segment;
                if (j == points_per_segment && i != pts.size() - 3) continue;
                smooth_path.push_back(calculateCatmullRom(t, pts[i - 1], pts[i], pts[i + 1], pts[i + 2]));
            }
        }
        return smooth_path;
    }

private:
    static Waypoint calculateCatmullRom(double t, const Waypoint &p0, const Waypoint &p1, const Waypoint &p2, const Waypoint &p3) {
        double t2 = t * t;
        double t3 = t2 * t;
        Waypoint p;
        p.x = 0.5 * ((2.0 * p1.x) + (-p0.x + p2.x) * t + (2.0 * p0.x - 5.0 * p1.x + 4.0 * p2.x - p3.x) * t2 + (-p0.x + 3.0 * p1.x - 3.0 * p2.x + p3.x) * t3);
        p.y = 0.5 * ((2.0 * p1.y) + (-p0.y + p2.y) * t + (2.0 * p0.y - 5.0 * p1.y + 4.0 * p2.y - p3.y) * t2 + (-p0.y + 3.0 * p1.y - 3.0 * p2.y + p3.y) * t3);
        return p;
    }
};

// ==========================================
// 2. MAIN NAVIGATOR NODE
// ==========================================
class WaypointNavigator : public rclcpp::Node {
public:
    WaypointNavigator() : Node("waypoint_navigator"),
        current_waypoint_idx_(0), current_x_(0.0), current_y_(0.0), current_yaw_(0.0),
        linear_pid(0.3f, 0.0f, 0.05f, 0.22f, 0.05f), // PMAX set to 0.22 m/s
        angular_pid(1.0f, 0.0f, 0.05f, 0.8f, 0.2f)   // PMAX set to 0.8 rad/s
    {
        // Define raw global path
        std::vector<Waypoint> raw_waypoints = {{2.0, 2.0}, {2.0, 0.0}, {0.0, 2.0}, {0.0, 0.0}};

        // Smooth the path
        waypoints_ = PathSmoother::generateSmoothPath(raw_waypoints, 15);

        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&WaypointNavigator::odom_callback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(50ms, std::bind(&WaypointNavigator::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "PID Navigator Started. Tracking %zu smooth points.", waypoints_.size());
    }

private:
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;

        tf2::Quaternion q(
            msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
        tf2::Matrix3x3 m(q);
        double r, p, yaw;
        m.getRPY(r, p, yaw);
        current_yaw_ = yaw;
    }

    void control_loop() {
        if (current_waypoint_idx_ >= waypoints_.size()) {
            stop_robot();
            return;
        }

        Waypoint target = waypoints_[current_waypoint_idx_];
        Waypoint final_goal = waypoints_.back(); // The very last point in the path

        // 1. Distance to immediate lookahead point (used to advance the path)
        double dx = target.x - current_x_;
        double dy = target.y - current_y_;
        double dist_to_go = std::sqrt(dx * dx + dy * dy);

        // 2. Distance to the final destination (used for the Linear PID)
        double final_dx = final_goal.x - current_x_;
        double final_dy = final_goal.y - current_y_;
        double final_dist = std::sqrt(final_dx * final_dx + final_dy * final_dy);

        // 3. Heading Error to immediate lookahead point
        double target_yaw = std::atan2(dy, dx);
        double yaw_error = target_yaw - current_yaw_;
        while (yaw_error > M_PI) yaw_error -= 2 * M_PI;
        while (yaw_error < -M_PI) yaw_error += 2 * M_PI;

        double now_seconds = this->get_clock()->now().seconds();
        auto drive_msg = geometry_msgs::msg::TwistStamped();
        drive_msg.header.stamp = this->get_clock()->now();
        drive_msg.header.frame_id = "base_link";

        // 4. Calculate PID outputs
        drive_msg.twist.angular.z = angular_pid.get_pid(yaw_error, 1.0, now_seconds);

        // If the robot is facing the wrong direction drastically, slow down linear speed to turn first
        if (std::abs(yaw_error) > 0.5) {
            drive_msg.twist.linear.x = 0.02; // Crawl while turning
            linear_pid.reset_I();            // Prevent integral windup while stuck turning
        } else {
            // Standard smooth movement towards the final goal
            drive_msg.twist.linear.x = linear_pid.get_pid(final_dist, 1.0, now_seconds);
        }

        // 5. Waypoint Transition
        // Advance to the next smooth point when we get close (0.15m lookahead distance)
        // Notice we do NOT reset the PID here, allowing continuous fluid motion.
        if (dist_to_go < 0.15) { 
            current_waypoint_idx_++;
        }

        cmd_vel_pub_->publish(drive_msg);
    }

    void stop_robot() {
        auto stop_msg = geometry_msgs::msg::TwistStamped();
        stop_msg.header.stamp = this->get_clock()->now();
        stop_msg.header.frame_id = "base_link";
        cmd_vel_pub_->publish(stop_msg);
        RCLCPP_INFO_ONCE(this->get_logger(), "All Waypoints Reached. Stopping.");
    }

    // Class Members
    PID linear_pid;
    PID angular_pid;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::vector<Waypoint> waypoints_;
    size_t current_waypoint_idx_;
    double current_x_, current_y_, current_yaw_;
};

// ==========================================
// 3. MAIN FUNCTION
// ==========================================
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WaypointNavigator>());
    rclcpp::shutdown();
    return 0;
}