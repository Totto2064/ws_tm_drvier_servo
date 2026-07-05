#pragma once

#include "tm_driver.h"

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>

class TmRos2VelMode
{
public:
	explicit TmRos2VelMode(rclcpp::Node::SharedPtr node, TmDriver &iface, bool is_fake);
	~TmRos2VelMode();

private:
	enum class VelModeState { IDLE, ACTIVE };

	rclcpp::Node::SharedPtr node_;
	TmDriver &iface_;
	bool is_fake_;

	std::string velocity_cmd_topic_;
	double timeout_zero_vel_sec_;
	double timeout_stop_sec_;
	double command_timeout_sec_;
	double max_update_rate_hz_;
	double max_linear_vel_;
	double max_angular_vel_;
	double motion_threshold_;
	double min_send_interval_sec_;

	VelModeState state_;
	rclcpp::Time last_nonzero_time_;
	rclcpp::Time last_send_time_;
	bool has_last_nonzero_time_;

	rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_cmd_sub_;
	rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_velocity_srv_;
	rclcpp::TimerBase::SharedPtr timeout_timer_;

	void declare_and_load_parameters();
	void velocity_cmd_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
	void timeout_timer_callback();
	void process_velocity_command(const geometry_msgs::msg::Twist &twist);
	geometry_msgs::msg::Twist clip_twist(const geometry_msgs::msg::Twist &twist) const;
	bool has_motion(const geometry_msgs::msg::Twist &twist) const;
	bool rate_limit_allows_send() const;
	void mark_send_time();
	void start_vel_mode();
	void send_vel_target(const geometry_msgs::msg::Twist &twist);
	void stop_vel_mode();
};
