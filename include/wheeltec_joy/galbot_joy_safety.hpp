#ifndef WHEELTEC_JOY__GALBOT_JOY_SAFETY_HPP_
#define WHEELTEC_JOY__GALBOT_JOY_SAFETY_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace wheeltec_joy
{

using SteadyClock = std::chrono::steady_clock;
constexpr auto kJoyTimeout = std::chrono::milliseconds(300);
constexpr double kMaxLinear = 0.15;
constexpr double kMaxAngular = 0.30;

struct JoyConfig
{
  std::int64_t axis_linear = 1;
  std::int64_t axis_angular = 0;
  std::int64_t enable_button = 4;
  double deadzone = 0.12;
  double v_linear = kMaxLinear;
  double v_angular = kMaxAngular;

  // 启动时拒绝无效索引、重叠轴、死区和超出银河底盘遥控限值的速度。
  void validate() const
  {
    const auto valid_index = [](std::int64_t index) {return index >= 0 && index <= 255;};
    if (!valid_index(axis_linear) || !valid_index(axis_angular) ||
      !valid_index(enable_button) || axis_linear == axis_angular)
    {
      throw std::invalid_argument("Joy indices must be in [0, 255] and the axes must differ");
    }
    if (!(deadzone >= 0.0 && deadzone < 1.0) ||
      !(v_linear > 0.0 && v_linear <= kMaxLinear) ||
      !(v_angular > 0.0 && v_angular <= kMaxAngular))
    {
      throw std::invalid_argument("Invalid deadzone or speed limit (max 0.15 m/s, 0.30 rad/s)");
    }
  }
};

struct BaseVelocity
{
  // 默认构造全零速度，可直接作为停车指令使用。
  BaseVelocity(double x = 0.0, double z = 0.0) : linear_x(x), angular_z(z) {}

  double linear_x;
  double angular_z;

  // 判断是否需要让桥接器续发速度。
  bool moving() const {return linear_x != 0.0 || angular_z != 0.0;}
};

class GalbotJoySafety
{
public:
  // 固定本次进程的手柄映射和速度限值，初始等待松键及摇杆归中。
  explicit GalbotJoySafety(JoyConfig config) : config_(config) {config_.validate();}

  // 处理新收到的手柄状态。先检查间隔，以免消息回调先于超时定时器执行。
  void receive(
    const std::vector<float> & axes, const std::vector<std::int32_t> & buttons,
    SteadyClock::time_point now)
  {
    expire(now);
    if (!valid(axes, buttons)) {
      reset();
      return;
    }

    fresh_ = true;
    last_received_ = now;
    const auto linear = scale(axes[config_.axis_linear], config_.v_linear);
    const auto angular = scale(axes[config_.axis_angular], config_.v_angular);
    if (buttons[config_.enable_button] == 0) {
      state_ = (linear == 0.0 && angular == 0.0) ? State::ready : State::needs_neutral;
      velocity_ = {};
    } else if (state_ != State::needs_neutral) {
      state_ = State::enabled;
      velocity_ = {linear, angular};
    }
  }

  // 超时从最后一条有效输入起计，超时后即时返回零并清除使能状态。
  BaseVelocity current(SteadyClock::time_point now)
  {
    expire(now);
    return velocity_;
  }

  // 用于丢失手柄输入、拒绝异常时间戳或正常停机。
  void reset()
  {
    fresh_ = false;
    state_ = State::needs_neutral;
    velocity_ = {};
  }

private:
  enum class State {needs_neutral, ready, enabled};

  // 校验数组长度和数据协议后才允许读取所配置的索引。
  bool valid(const std::vector<float> & axes, const std::vector<std::int32_t> & buttons) const
  {
    return axes.size() > static_cast<std::size_t>(std::max(config_.axis_linear,
        config_.axis_angular)) &&
           buttons.size() > static_cast<std::size_t>(config_.enable_button) &&
           std::all_of(axes.begin(), axes.end(),
             [](float value) {return value >= -1.0f && value <= 1.0f;}) &&
           std::all_of(buttons.begin(), buttons.end(),
             [](std::int32_t value) {return value == 0 || value == 1;});
  }

  // 将死区外的剩余行程映射到 0 至限速，保留轴的符号。
  double scale(double axis, double limit) const
  {
    const auto magnitude = std::max(0.0, std::abs(axis) - config_.deadzone);
    return std::copysign(limit * (magnitude / (1.0 - config_.deadzone)), axis);
  }

  // 输入恰好达到超时边界时，同样要求重新确认归中和使能。
  void expire(SteadyClock::time_point now)
  {
    if (fresh_ && now - last_received_ >= kJoyTimeout) {
      reset();
    }
  }

  const JoyConfig config_;
  State state_ = State::needs_neutral;
  BaseVelocity velocity_;
  bool fresh_ = false;
  SteadyClock::time_point last_received_;
};

}  // namespace wheeltec_joy

#endif  // WHEELTEC_JOY__GALBOT_JOY_SAFETY_HPP_
