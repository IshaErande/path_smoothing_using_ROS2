#include <chrono>
#include <cmath>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace std::chrono_literals;

struct Waypoint {
    double x;
    double y;
};

class WaypointNavigator : public rclcpp::Node {
public:
    WaypointNavigator() : Node("waypoint_navigator"), current_waypoint_idx_(0), 
                          current_x_(0.0), current_y_(0.0), current_yaw_(0.0) {
        
        waypoints_ = {{2.0, 2.0}, {2.0, 0.0}, {0.0, 2.0}, {0.0, 0.0}};

        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&WaypointNavigator::odom_callback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(100ms, std::bind(&WaypointNavigator::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "Navigator Started. Moving to first waypoint...");
    }

private:
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;

        // Correct way to get Yaw from Quaternion
        tf2::Quaternion q(
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z,
            msg->pose.pose.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        current_yaw_ = yaw;
    }

    void control_loop() {
        if (current_waypoint_idx_ >= waypoints_.size()) {
            stop_robot();
            RCLCPP_INFO_ONCE(this->get_logger(), "Goal Reached!");
            return;
        }

        Waypoint target = waypoints_[current_waypoint_idx_];
        double dx = target.x - current_x_;
        double dy = target.y - current_y_;
        double distance = std::sqrt(dx * dx + dy * dy);
        double angle_to_target = std::atan2(dy, dx);
        double angle_error = angle_to_target - current_yaw_;

        // Normalize angle to [-PI, PI]
        while (angle_error > M_PI) angle_error -= 2 * M_PI;
        while (angle_error < -M_PI) angle_error += 2 * M_PI;

        auto drive_msg = geometry_msgs::msg::TwistStamped();
        drive_msg.header.stamp = this->get_clock()->now();
        drive_msg.header.frame_id = "base_link";

        if (std::abs(angle_error) > 0.15) { // Threshold for turning
            drive_msg.twist.angular.z = (angle_error > 0) ? 0.4 : -0.4;
            drive_msg.twist.linear.x = 0.0;
        } else if (distance > 0.1) { // Threshold for linear distance
            drive_msg.twist.linear.x = 0.2;
            drive_msg.twist.angular.z = 0.0;
        } else {
            RCLCPP_INFO(this->get_logger(), "Reached waypoint %zu", current_waypoint_idx_);
            current_waypoint_idx_++;
        }

        cmd_vel_pub_->publish(drive_msg);
    }

    void stop_robot() {
        auto stop_msg = geometry_msgs::msg::TwistStamped();
        stop_msg.header.stamp = this->get_clock()->now();
        stop_msg.header.frame_id = "base_link";
        cmd_vel_pub_->publish(stop_msg);
    }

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