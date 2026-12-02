#include <chrono>
#include <csignal>
#include <cstdint>
#include <exception>
#include <iostream>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/bool.hpp"
#include "wheeltec_joy/galbot_joy_safety.hpp"

namespace
{

using wheeltec_joy::MotionCommand;
using wheeltec_joy::SteadyClock;
using namespace std::chrono_literals;

volatile std::sig_atomic_t stop_requested = 0;

// 信号处理器只通知执行器退出，使最后一次发布发生在 ROS 上下文关闭前。
void request_stop(int)
{
  stop_requested = 1;
}

class GalbotJoyControl : public rclcpp::Node
{
public:
  // 建立银河专用话题，普通轮趣底盘继续使用原入口。
  GalbotJoyControl() : Node("galbot_joy_control"), safety_(read_config())
  {
    auto command_qos = rclcpp::QoS(1).reliable().durability_volatile();
    command_qos.lifespan(rclcpp::Duration(0, 100000000));
    commands_ = create_publisher<geometry_msgs::msg::Twist>("/galbot_joy/cmd_vel", command_qos);
    rcl_interfaces::msg::ParameterDescriptor readonly;
    readonly.read_only = true;
    sdk_ready_ = declare_parameter("dry_run", true, readonly);
    if (sdk_ready_) {
      subscribe_to_joy();
    } else {
      auto ready_qos = rclcpp::QoS(1).reliable().transient_local();
      readiness_ = create_subscription<std_msgs::msg::Bool>(
        "/galbot_joy/sdk_ready", ready_qos,
        [this](std_msgs::msg::Bool::ConstSharedPtr state) {receive_readiness(state->data);});
    }
    timer_ = create_wall_timer(50ms, [this]() {
      if (sdk_ready_) {
        publish(safety_.current(SteadyClock::now()));
      }
    });
  }

  // 正常停机时清除旧输入并尝试立即发布全零指令。
  void stop()
  {
    safety_.reset();
    publish({});
  }

private:
  // 配置固定于启动时，拒绝运行中修改手柄映射或速度。
  wheeltec_joy::JoyConfig read_config()
  {
    wheeltec_joy::JoyConfig config;
    rcl_interfaces::msg::ParameterDescriptor readonly;
    readonly.read_only = true;
    config.axis_linear = declare_parameter("axis_linear", config.axis_linear, readonly);
    config.axis_angular = declare_parameter("axis_angular", config.axis_angular, readonly);
    config.enable_button = declare_parameter("enable_button", config.enable_button, readonly);
    config.axis_lateral = declare_parameter("axis_lateral", config.axis_lateral, readonly);
    config.axis_torso = declare_parameter("axis_torso", config.axis_torso, readonly);
    config.right_enable_button = declare_parameter(
      "right_enable_button", config.right_enable_button, readonly);
    config.deadzone = declare_parameter("deadzone", config.deadzone, readonly);
    config.v_linear = declare_parameter("v_linear", config.v_linear, readonly);
    config.v_angular = declare_parameter("v_angular", config.v_angular, readonly);
    config.v_lateral = declare_parameter("v_lateral", config.v_lateral, readonly);
    config.v_torso = declare_parameter("v_torso", config.v_torso, readonly);
    return config;
  }

  // 排除 DDS 中延迟过久的 Joy，废弃时不延长稳定时钟的输入有效期。
  bool recent_joy(const sensor_msgs::msg::Joy & msg)
  {
    const auto & stamp = msg.header.stamp;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) {
      return false;
    }
    const auto age = wall_clock_.now() - rclcpp::Time(stamp, RCL_SYSTEM_TIME);
    return age.nanoseconds() >= 0 &&
           age.nanoseconds() < std::chrono::nanoseconds(wheeltec_joy::kJoyTimeout).count();
  }

  // 只收匹配后发布的样本，避免积压输入及校时回拨后的长期门禁。
  void subscribe_to_joy()
  {
    auto joy_qos = rclcpp::QoS(1).best_effort().durability_volatile();
    joy_ = create_subscription<sensor_msgs::msg::Joy>(
      "/galbot_joy/joy", joy_qos, [this](sensor_msgs::msg::Joy::ConstSharedPtr msg) {receive(*msg);});
  }

  // SDK 状态切换时撤销旧使能；重复的就绪通知不重建订阅。
  void receive_readiness(bool ready)
  {
    if (sdk_ready_ == ready) {
      return;
    }
    sdk_ready_ = ready;
    safety_.reset();
    if (ready) {
      subscribe_to_joy();
    } else {
      joy_.reset();
      publish({});
    }
  }

  // 手柄松键或失效时即时发布零，非零速度由 20 Hz 定时器发布。
  void receive(const sensor_msgs::msg::Joy & msg)
  {
    if (!sdk_ready_) {
      return;
    }
    const auto now = SteadyClock::now();
    if (recent_joy(msg)) {
      safety_.receive(msg.axes, msg.buttons, now, msg.header.frame_id);
    } else {
      safety_.reset();
    }
    const auto command = safety_.current(now);
    if (command.stops_part_of(last_command_)) {
      publish(command);
    }
  }

  // 私有 Twist 的 linear.z 表示躯干请求，底盘 SDK 另行分流处理。
  void publish(MotionCommand command)
  {
    if (stop_requested) {
      command = {};
    }
    geometry_msgs::msg::Twist msg;
    msg.linear.x = command.linear_x;
    msg.linear.y = command.linear_y;
    msg.linear.z = command.torso_rate;
    msg.angular.z = command.angular_z;
    commands_->publish(msg);
    last_command_ = command;
  }

  rclcpp::Clock wall_clock_{RCL_SYSTEM_TIME};
  wheeltec_joy::GalbotJoySafety safety_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr commands_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr readiness_;
  MotionCommand last_command_;
  bool sdk_ready_ = false;
};

}  // namespace

// 为正常退出保留一次零速度发布，崩溃或强制终止仍由桥接器及 SDK 超时处理。
int main(int argc, char * argv[])
{
  try {
    rclcpp::init(argc, argv);
    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);
    const auto node = std::make_shared<GalbotJoyControl>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (!stop_requested && rclcpp::ok()) {
      executor.spin_once(50ms);
    }
    if (rclcpp::ok()) {
      node->stop();
      rclcpp::shutdown();
    }
  } catch (const std::exception & error) {
    std::cerr << "Galbot joy control failed: " << error.what() << std::endl;
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
  return 0;
}
