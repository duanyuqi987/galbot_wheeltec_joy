#include <chrono>
#include <csignal>
#include <cstdint>
#include <exception>
#include <iostream>
#include <memory>
#include <string>

#include "wheeltec_joy/msg/galbot_teleop_command.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/string.hpp"
#include "wheeltec_joy/galbot_teleop_safety.hpp"

namespace
{

using wheeltec_joy::InputState;
using wheeltec_joy::SteadyClock;
using wheeltec_joy::TeleopArm;
using wheeltec_joy::TeleopCommand;
using wheeltec_joy::TeleopMode;
using WireCommand = wheeltec_joy::msg::GalbotTeleopCommand;
using namespace std::chrono_literals;

static_assert(static_cast<std::uint8_t>(TeleopMode::Base) == WireCommand::MODE_BASE, "MODE_BASE");
static_assert(static_cast<std::uint8_t>(TeleopMode::Arm) == WireCommand::MODE_ARM, "MODE_ARM");
static_assert(static_cast<std::uint8_t>(TeleopArm::None) == WireCommand::ARM_NONE, "ARM_NONE");
static_assert(static_cast<std::uint8_t>(TeleopArm::Left) == WireCommand::ARM_LEFT, "ARM_LEFT");
static_assert(static_cast<std::uint8_t>(TeleopArm::Right) == WireCommand::ARM_RIGHT, "ARM_RIGHT");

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
  GalbotJoyControl()
  : Node("galbot_joy_control"), dry_run_(read_dry_run()), safety_(read_config(), dry_run_)
  {
    auto command_qos = rclcpp::QoS(1).reliable().durability_volatile();
    command_qos.lifespan(rclcpp::Duration(0, 100000000));
    commands_ = create_publisher<WireCommand>("/galbot_joy/control", command_qos);
    const auto status_qos = rclcpp::QoS(1).reliable().transient_local();
    status_ = create_publisher<std_msgs::msg::String>("/galbot_joy/status", status_qos);
    sdk_ready_ = dry_run_;
    if (sdk_ready_) {
      subscribe_to_joy();
    } else {
      auto ready_qos = rclcpp::QoS(1).reliable().transient_local();
      readiness_ = create_subscription<std_msgs::msg::Bool>(
        "/galbot_joy/sdk_ready", ready_qos,
        [this](std_msgs::msg::Bool::ConstSharedPtr state) {receive_readiness(state->data);});
    }
    // USB 可无限等待，空时间戳的零帧只表明节点存活。
    timer_ = create_wall_timer(wheeltec_joy::kCommandPeriod, [this]() {
      publish(safety_.current(SteadyClock::now()));
    });
  }

  // 正常停机时清除旧输入并尝试立即发布全零指令。
  void stop()
  {
    safety_.reset();
    publish(safety_.current(SteadyClock::now()));
  }

private:
  // SDL 快照缺少接收器代次，只按启动时的干运行参数放行。
  bool read_dry_run()
  {
    rcl_interfaces::msg::ParameterDescriptor readonly;
    readonly.read_only = true;
    return declare_parameter("dry_run", true, readonly);
  }

  // 配置固定于启动时，拒绝运行中修改手柄映射或速度。
  wheeltec_joy::JoyConfig read_config()
  {
    wheeltec_joy::JoyConfig config;
    rcl_interfaces::msg::ParameterDescriptor readonly;
    readonly.read_only = true;
    config.axis_linear = declare_parameter("axis_linear", config.axis_linear, readonly);
    config.axis_angular = declare_parameter("axis_angular", config.axis_angular, readonly);
    config.enable_button = declare_parameter("enable_button", config.enable_button, readonly);
    config.axis_waist = declare_parameter("axis_waist", config.axis_waist, readonly);
    config.axis_torso = declare_parameter("axis_torso", config.axis_torso, readonly);
    config.right_enable_button = declare_parameter(
      "right_enable_button", config.right_enable_button, readonly);
    config.deadzone = declare_parameter("deadzone", config.deadzone, readonly);
    config.v_linear = declare_parameter("v_linear", config.v_linear, readonly);
    config.v_angular = declare_parameter("v_angular", config.v_angular, readonly);
    config.v_waist = declare_parameter("v_waist", config.v_waist, readonly);
    config.v_torso = declare_parameter("v_torso", config.v_torso, readonly);
    return config;
  }

  // 把原始采样的剩余时限换算为单调时钟间隔，拒绝非法或未来时间戳。
  SteadyClock::duration remaining_time(const std_msgs::msg::Header & header)
  {
    const auto & stamp = header.stamp;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u ||
      (stamp.sec == 0 && stamp.nanosec == 0))
    {
      return SteadyClock::duration::zero();
    }
    const auto age = wall_clock_.now() - rclcpp::Time(stamp, RCL_SYSTEM_TIME);
    if (age.nanoseconds() < 0) {
      return SteadyClock::duration::zero();
    }
    return std::chrono::duration_cast<SteadyClock::duration>(
      wheeltec_joy::kJoyTimeout - std::chrono::nanoseconds(age.nanoseconds()));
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
    header_ = std_msgs::msg::Header{};
    if (ready) {
      subscribe_to_joy();
    } else {
      joy_.reset();
      publish(safety_.current(SteadyClock::now()));
    }
  }

  // 手柄松键或失效时即时发布零，非零速度由 20 Hz 定时器发布。
  void receive(const sensor_msgs::msg::Joy & msg)
  {
    if (!sdk_ready_) {
      return;
    }
    const auto now = SteadyClock::now();
    if (safety_.receive(msg.axes, msg.buttons, now, msg.header.frame_id, remaining_time(msg.header))) {
      header_ = msg.header;
    }
    const auto command = safety_.current(now);
    if (command.stops_part_of(last_command_)) {
      publish(command);
    }
  }

  // 仅状态有变化时更新易读提示，并保留一条状态给后来连接的观察者。
  void publish_status(const TeleopCommand & command)
  {
    std::string text = command.mode == TeleopMode::Base ? "模式=底盘" : "模式=机械臂";
    text += command.arm == TeleopArm::Left ? "，选臂=左臂" :
      (command.arm == TeleopArm::Right ? "，选臂=右臂" : "，选臂=锁定");
    text += command.precision ? "，档位=精细" : "，档位=普通";
    text += command.rotation_mode ? "，操作=姿态" : "，操作=平移";
    text += command.enabled ? "，使能=已启用" : "，使能=已撤销";
    text += "，输入=";
    text += input_description();
    if (text != last_status_) {
      std_msgs::msg::String msg;
      msg.data = text;
      status_->publish(msg);
      RCLCPP_INFO(get_logger(), "%s", text.c_str());
      last_status_ = text;
    }
  }

  // 就绪标志、输入超时和回中门禁是可区分的待命状态。
  const char * input_description() const
  {
    if (!sdk_ready_) {
      return "等待 SDK 就绪";
    }
    switch (safety_.input_state()) {
      case InputState::Waiting: return "等待新样本";
      case InputState::Invalid: return "格式或事件代次异常";
      case InputState::Expired: return "过期，等待回中";
      case InputState::NeutralRequired: return "等待回中及重新使能";
      case InputState::Ready: return "就绪";
    }
    return "未知";
  }

  // 有效样本沿用原采样时间，后台合成的撤销指令使用空消息头。
  void publish(TeleopCommand command)
  {
    if (stop_requested) {
      command.clear_motion();
      command.source_valid = false;
    }
    WireCommand msg;
    msg.header = command.source_header(header_);
    msg.epoch = command.epoch;
    msg.mode = static_cast<std::uint8_t>(command.mode);
    msg.arm = static_cast<std::uint8_t>(command.arm);
    msg.enabled = command.enabled;
    msg.rotation_mode = command.rotation_mode;
    msg.precision = command.precision;
    msg.base_linear = command.body.linear_x;
    msg.base_yaw = command.body.angular_z;
    msg.waist_rate = command.body.waist_rate;
    msg.torso_rate = command.body.torso_rate;
    msg.arm_velocity.linear.x = command.linear[0];
    msg.arm_velocity.linear.y = command.linear[1];
    msg.arm_velocity.linear.z = command.linear[2];
    msg.arm_velocity.angular.x = command.angular[0];
    msg.arm_velocity.angular.y = command.angular[1];
    msg.arm_velocity.angular.z = command.angular[2];
    msg.gripper_rate = command.gripper_rate;
    commands_->publish(msg);
    last_command_ = command;
    publish_status(command);
  }

  rclcpp::Clock wall_clock_{RCL_SYSTEM_TIME};
  const bool dry_run_;
  wheeltec_joy::GalbotTeleopSafety safety_;
  rclcpp::Publisher<WireCommand>::SharedPtr commands_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr readiness_;
  TeleopCommand last_command_;
  std_msgs::msg::Header header_;
  std::string last_status_;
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
    std::cerr << "银河手柄控制退出。 " << error.what() << std::endl;
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
  return 0;
}
