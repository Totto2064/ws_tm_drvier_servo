#include "tm_driver/tm_ros2_vel_mode.h"

#include <algorithm>
#include <cmath>

namespace
{
double clip_value(double value, double limit)
{
	return std::max(-limit, std::min(limit, value));
}
}  // namespace

TmRos2VelMode::TmRos2VelMode(rclcpp::Node::SharedPtr node, TmDriver &iface, bool is_fake)
	: node_(node)
	, iface_(iface)
	, is_fake_(is_fake)
	, state_(VelModeState::IDLE)
	, has_last_nonzero_time_(false)
{
	declare_and_load_parameters();

	velocity_cmd_sub_ = node_->create_subscription<geometry_msgs::msg::TwistStamped>(
		velocity_cmd_topic_, rclcpp::SensorDataQoS(),
		std::bind(&TmRos2VelMode::velocity_cmd_callback, this, std::placeholders::_1));

	stop_velocity_srv_ = node_->create_service<std_srvs::srv::Trigger>(
		"stop_velocity_mode",
		[this](
			const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
			std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
			stop_vel_mode();
			res->success = true;
			res->message = "velocity mode stopped";
			return true;
		});

	const double timer_period_sec = (command_timeout_sec_ > 0.0)
		? std::min(command_timeout_sec_ * 0.5, 0.05)
		: 0.05;
	timeout_timer_ = node_->create_wall_timer(
		std::chrono::duration<double>(timer_period_sec),
		std::bind(&TmRos2VelMode::timeout_timer_callback, this));

	RCLCPP_INFO(node_->get_logger(), "TmRos2VelMode started (topic: %s)", velocity_cmd_topic_.c_str());
}

TmRos2VelMode::~TmRos2VelMode()
{
	stop_vel_mode();
}

void TmRos2VelMode::declare_and_load_parameters()
{
	node_->declare_parameter<std::string>("velocity_cmd_topic", "/tm_driver/velocity_cmd");
	node_->declare_parameter<double>("timeout_zero_vel_sec", 0.2);
	node_->declare_parameter<double>("timeout_stop_sec", 0.5);
	node_->declare_parameter<double>("command_timeout_sec", 0.15);
	node_->declare_parameter<double>("max_update_rate_hz", 30.0);
	node_->declare_parameter<double>("max_linear_vel", 0.10);
	node_->declare_parameter<double>("max_angular_vel", 0.30);
	node_->declare_parameter<double>("motion_threshold", 1.0e-4);

	velocity_cmd_topic_ = node_->get_parameter("velocity_cmd_topic").as_string();
	timeout_zero_vel_sec_ = node_->get_parameter("timeout_zero_vel_sec").as_double();
	timeout_stop_sec_ = node_->get_parameter("timeout_stop_sec").as_double();
	command_timeout_sec_ = node_->get_parameter("command_timeout_sec").as_double();
	max_update_rate_hz_ = node_->get_parameter("max_update_rate_hz").as_double();
	max_linear_vel_ = node_->get_parameter("max_linear_vel").as_double();
	max_angular_vel_ = node_->get_parameter("max_angular_vel").as_double();
	motion_threshold_ = node_->get_parameter("motion_threshold").as_double();

	min_send_interval_sec_ = (max_update_rate_hz_ > 0.0) ? (1.0 / max_update_rate_hz_) : 0.0;
}

void TmRos2VelMode::velocity_cmd_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
	process_velocity_command(msg->twist);
}

void TmRos2VelMode::timeout_timer_callback()
{
	if (state_ != VelModeState::ACTIVE || !has_last_nonzero_time_) {
		return;
	}

	const double elapsed = (node_->now() - last_nonzero_time_).seconds();
	if (elapsed >= command_timeout_sec_) {
		stop_vel_mode();
	}
}

geometry_msgs::msg::Twist TmRos2VelMode::clip_twist(const geometry_msgs::msg::Twist &twist) const
{
	geometry_msgs::msg::Twist clipped = twist;
	clipped.linear.x = clip_value(clipped.linear.x, max_linear_vel_);
	clipped.linear.y = clip_value(clipped.linear.y, max_linear_vel_);
	clipped.linear.z = clip_value(clipped.linear.z, max_linear_vel_);
	clipped.angular.x = clip_value(clipped.angular.x, max_angular_vel_);
	clipped.angular.y = clip_value(clipped.angular.y, max_angular_vel_);
	clipped.angular.z = clip_value(clipped.angular.z, max_angular_vel_);
	return clipped;
}

bool TmRos2VelMode::has_motion(const geometry_msgs::msg::Twist &twist) const
{
	const auto exceeds = [this](double value) {
		return std::abs(value) > motion_threshold_;
	};

	return exceeds(twist.linear.x) || exceeds(twist.linear.y) || exceeds(twist.linear.z)
		|| exceeds(twist.angular.x) || exceeds(twist.angular.y) || exceeds(twist.angular.z);
}

bool TmRos2VelMode::rate_limit_allows_send() const
{
	if (min_send_interval_sec_ <= 0.0) {
		return true;
	}

	const double elapsed = (node_->now() - last_send_time_).seconds();
	return elapsed >= min_send_interval_sec_;
}

void TmRos2VelMode::mark_send_time()
{
	last_send_time_ = node_->now();
}

void TmRos2VelMode::start_vel_mode()
{
	if (is_fake_) {
		RCLCPP_DEBUG(node_->get_logger(),
			"fake: set_vel_mode_start(Tool, %.3f, %.3f)",
			timeout_zero_vel_sec_, timeout_stop_sec_);
	} else if (!iface_.set_vel_mode_start(VelMode::Tool, timeout_zero_vel_sec_, timeout_stop_sec_)) {
		RCLCPP_WARN(node_->get_logger(), "set_vel_mode_start failed");
		return;
	}

	state_ = VelModeState::ACTIVE;
	iface_.set_velocity_mode_active(true);
}

void TmRos2VelMode::send_vel_target(const geometry_msgs::msg::Twist &twist)
{
	const std::vector<double> vel = {
		twist.linear.x, twist.linear.y, twist.linear.z,
		twist.angular.x, twist.angular.y, twist.angular.z
	};

	if (is_fake_) {
		RCLCPP_DEBUG(node_->get_logger(),
			"fake: set_vel_mode_target(Tool, [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f])",
			vel[0], vel[1], vel[2], vel[3], vel[4], vel[5]);
	} else if (!iface_.set_vel_mode_target(VelMode::Tool, vel)) {
		RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
			"set_vel_mode_target failed");
		return;
	}

	mark_send_time();
}

void TmRos2VelMode::stop_vel_mode()
{
	if (state_ == VelModeState::IDLE) {
		return;
	}

	if (is_fake_) {
		RCLCPP_DEBUG(node_->get_logger(), "fake: set_vel_mode_stop()");
	} else {
		iface_.set_vel_mode_stop();
	}

	state_ = VelModeState::IDLE;
	has_last_nonzero_time_ = false;
	iface_.set_velocity_mode_active(false);
}

void TmRos2VelMode::process_velocity_command(const geometry_msgs::msg::Twist &twist)
{
	const geometry_msgs::msg::Twist clipped = clip_twist(twist);
	const bool motion = has_motion(clipped);

	if (motion) {
		last_nonzero_time_ = node_->now();
		has_last_nonzero_time_ = true;

		if (state_ == VelModeState::IDLE) {
			start_vel_mode();
			if (state_ != VelModeState::ACTIVE) {
				return;
			}
		} else if (!rate_limit_allows_send()) {
			return;
		}

		send_vel_target(clipped);
		return;
	}

	if (state_ == VelModeState::ACTIVE) {
		if (!rate_limit_allows_send()) {
			return;
		}

		send_vel_target(clipped);
	}
}
