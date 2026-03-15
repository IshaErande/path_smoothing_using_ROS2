#include <chrono>
#include <cmath>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
// #include "PID/PID.h" // Ensure this matches your include path
#include "turtlebot_commander/PID/PID.h"

using namespace std::chrono_literals;

struct Waypoint {
    double x;
    double y;
};

class WaypointNavigator : public rclcpp::Node {
public:
    WaypointNavigator() : Node("waypoint_navigator"), 
        current_waypoint_idx_(0), current_x_(0.0), current_y_(0.0), current_yaw_(0.0),
        // Initialize PID controllers: KP, KI, KD, PMAX, IMAX
        linear_pid(1.0f, 0.00f, 0.0f, 0.22f, 0.1f), 
        angular_pid(1.5f, 0.02f, 0.05f, 1.0f, 0.5f) 
    {
        waypoints_ = {{2.0, 2.0}, {2.0, 0.0}, {0.0, 2.0}, {0.0, 0.0}};

        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&WaypointNavigator::odom_callback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(50ms, std::bind(&WaypointNavigator::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "PID Navigator Started.");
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
    
    // 1. Calculate Distances
    double dx = target.x - current_x_;
    double dy = target.y - current_y_;
    double dist_to_go = std::sqrt(dx * dx + dy * dy);
    
    // We need the total distance of this segment to calculate the 1/3rds
    // Store this when the waypoint index changes
    static double total_segment_dist = dist_to_go;
    static int last_idx = -1;
    if (current_waypoint_idx_ != last_idx) {
        total_segment_dist = dist_to_go;
        last_idx = current_waypoint_idx_;
    }

    double dist_traveled = total_segment_dist - dist_to_go;

    // 2. Trapezoidal Velocity Logic
    float v_max = 0.22f; // Max speed for TurtleBot3 Burger
    float v_target = 0.0f;
    float one_third = total_segment_dist / 3.0;

    if (dist_traveled < one_third) {
        // Phase 1: Acceleration (Linear ramp up)
        v_target = v_max * (dist_traveled / one_third);
        if (v_target < 0.05) v_target = 0.05; // Min start speed
    } 
    else if (dist_traveled < 2.0 * one_third) {
        // Phase 2: Constant Speed
        v_target = v_max;
    } 
    else {
        // Phase 3: Deceleration (Linear ramp down)
        double remaining_in_last_third = total_segment_dist - dist_traveled;
        v_target = v_max * (remaining_in_last_third / one_third);
        if (v_target < 0.02) v_target = 0.02; // Slow crawl to target
    }

    // 3. Heading Logic
    double target_yaw = std::atan2(dy, dx);
    double yaw_error = target_yaw - current_yaw_;
    while (yaw_error > M_PI) yaw_error -= 2 * M_PI;
    while (yaw_error < -M_PI) yaw_error += 2 * M_PI;

    double now_seconds = this->get_clock()->now().seconds();
    auto drive_msg = geometry_msgs::msg::TwistStamped();
    drive_msg.header.stamp = this->get_clock()->now();
    drive_msg.header.frame_id = "base_link";

    // 4. PID Execution
    // Use PID to get the angular velocity to stay on track
    drive_msg.twist.angular.z = angular_pid.get_pid(yaw_error, 1.0, now_seconds);
    
    // Set linear velocity based on our trapezoidal target
    // We use the PID's pmax to ensure we don't exceed robot limits
    drive_msg.twist.linear.x = v_target;

    // 5. Waypoint Transition
    if (dist_to_go < 0.05) {
        RCLCPP_INFO(this->get_logger(), "Waypoint %zu reached!", current_waypoint_idx_);
        current_waypoint_idx_++;
        linear_pid.reset_I();
        angular_pid.reset_I();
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

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WaypointNavigator>());
    rclcpp::shutdown();
    return 0;
}