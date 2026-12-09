#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include <mavlink/v2.0/ardupilotmega/mavlink.h>
#include <mavros_msgs/msg/mavlink.hpp>
#include <mission_interfaces/msg/ardu_rover_ekf_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ardurover_ekf_adapter/ekf_health.hpp"
#include "ardurover_ekf_adapter/mavlink_decode.hpp"

namespace ardurover_ekf_adapter
{

class ArduRoverEkfAdapterNode : public rclcpp::Node
{
public:
  ArduRoverEkfAdapterNode()
  : Node("ardurover_ekf_adapter_node"), steady_clock_(RCL_STEADY_TIME)
  {
    source_topic_ = declare_parameter<std::string>(
      "mavlink_source_topic", "/uas1/mavlink_source");
    status_topic_ = declare_parameter<std::string>(
      "ekf_status_topic", "/parkur3/ekf_status");
    target_sysid_ = declare_parameter<int>("target_sysid", 1);
    target_compid_ = declare_parameter<int>("target_compid", 1);
    timeout_s_ = declare_parameter<double>("estimator_health_timeout_s", 1.5);
    hard_limit_ = declare_parameter<double>("variance_hard_limit", 0.8);
    const auto publish_rate = std::max(
      1.0, declare_parameter<double>("publish_rate_hz", 5.0));

    auto source_qos = rclcpp::QoS(rclcpp::KeepLast(20));
    source_qos.best_effort().durability_volatile();
    auto status_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    status_qos.reliable().transient_local();

    status_pub_ = create_publisher<mission_interfaces::msg::ArduRoverEkfStatus>(
      status_topic_, status_qos);
    source_sub_ = create_subscription<mavros_msgs::msg::Mavlink>(
      source_topic_, source_qos,
      std::bind(&ArduRoverEkfAdapterNode::on_mavlink, this, std::placeholders::_1));
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate),
      std::bind(&ArduRoverEkfAdapterNode::publish_status, this));
  }

private:
  void reject(const std::string & reason, bool invalidate = false)
  {
    last_rejection_ = reason;
    if (invalidate) {
      have_sample_ = false;
    }
  }

  void on_mavlink(const mavros_msgs::msg::Mavlink::SharedPtr msg)
  {
    if (msg->msgid != MAVLINK_MSG_ID_EKF_STATUS_REPORT) {
      return;
    }
    const auto envelope_error = validate_frame(
      msg->msgid, msg->sysid, msg->compid, msg->framing_status, msg->len,
      static_cast<uint8_t>(target_sysid_), static_cast<uint8_t>(target_compid_),
      mavros_msgs::msg::Mavlink::FRAMING_OK, true);
    if (!envelope_error.empty()) {
      reject(
        envelope_error,
        envelope_error == "estimator_bad_framing" ||
        envelope_error == "estimator_decode_error");
      return;
    }

    Sample decoded_sample{};
    if (!decode_ekf_status_report(
        msg->magic, msg->len, msg->payload64, decoded_sample))
    {
      reject("estimator_decode_error", true);
      return;
    }
    sample_ = decoded_sample;
    last_valid_rx_ = steady_clock_.now();
    have_sample_ = true;
    last_rejection_.clear();
  }

  void publish_status()
  {
    const double age = have_sample_ ?
      (steady_clock_.now() - last_valid_rx_).seconds() : INFINITY;
    auto health = evaluate(
      have_sample_ ? &sample_ : nullptr, age, timeout_s_,
      static_cast<float>(hard_limit_));
    if (!have_sample_ && !last_rejection_.empty()) {
      health.reason = last_rejection_;
    }

    mission_interfaces::msg::ArduRoverEkfStatus out;
    out.header.stamp = now();
    out.header.frame_id = "ardurover_ekf_status_report";
    out.estimator_health_available = health.available;
    out.estimator_healthy = health.healthy;
    out.estimator_health_fresh = health.fresh;
    out.estimator_degraded = health.degraded;
    out.estimator_health_age = std::isfinite(health.age_s) ?
      static_cast<float>(health.age_s) : -1.0F;
    out.estimator_flags = sample_.flags;
    out.velocity_variance = sample_.velocity_variance;
    out.pos_horiz_variance = sample_.pos_horiz_variance;
    out.pos_vert_variance = sample_.pos_vert_variance;
    out.compass_variance = sample_.compass_variance;
    out.terrain_alt_variance = sample_.terrain_alt_variance;
    out.airspeed_variance = sample_.airspeed_variance;
    out.estimator_blocking_reason = health.reason;
    status_pub_->publish(out);
  }

  std::string source_topic_;
  std::string status_topic_;
  int target_sysid_{1};
  int target_compid_{1};
  double timeout_s_{1.5};
  double hard_limit_{0.8};
  rclcpp::Clock steady_clock_;
  rclcpp::Time last_valid_rx_{0, 0, RCL_STEADY_TIME};
  bool have_sample_{false};
  Sample sample_{};
  std::string last_rejection_;
  rclcpp::Publisher<mission_interfaces::msg::ArduRoverEkfStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<mavros_msgs::msg::Mavlink>::SharedPtr source_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ardurover_ekf_adapter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ardurover_ekf_adapter::ArduRoverEkfAdapterNode>());
  rclcpp::shutdown();
  return 0;
}
