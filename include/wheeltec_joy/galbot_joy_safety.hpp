#ifndef WHEELTEC_JOY__GALBOT_JOY_SAFETY_HPP_
#define WHEELTEC_JOY__GALBOT_JOY_SAFETY_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace wheeltec_joy
{

using SteadyClock = std::chrono::steady_clock;
constexpr auto kJoyTimeout = std::chrono::milliseconds(300);
constexpr double kMaxLinear = 0.15;
constexpr double kMaxLateral = 0.10;
constexpr double kMaxAngular = 0.30;
constexpr double kMaxTorso = 0.02;

struct JoyConfig
{
  std::int64_t axis_linear = 1;
  std::int64_t axis_angular = 0;
  std::int64_t enable_button = 4;
  std::int64_t axis_lateral = 3;
  std::int64_t axis_torso = 4;
  std::int64_t right_enable_button = 5;
  double deadzone = 0.12;
  double v_linear = kMaxLinear;
  double v_lateral = 0.05;
  double v_angular = kMaxAngular;
  double v_torso = 0.01;

  // 启动时拒绝无效索引、重叠轴、死区和超出运动限值的速度。
  void validate() const
  {
    std::array<std::int64_t, 4> axes{{axis_linear, axis_angular, axis_lateral, axis_torso}};
    std::sort(axes.begin(), axes.end());
    if (axes.front() < 0 || axes.back() > 255 ||
      std::adjacent_find(axes.begin(), axes.end()) != axes.end() ||
      enable_button < 0 || enable_button > 255 || right_enable_button < 0 ||
      right_enable_button > 255 || enable_button == right_enable_button)
    {
      throw std::invalid_argument("Joy axes and buttons must be distinct and in [0, 255]");
    }
    if (!(deadzone >= 0.0 && deadzone < 1.0) ||
      !(v_linear > 0.0 && v_linear <= kMaxLinear) ||
      !(v_lateral > 0.0 && v_lateral <= kMaxLateral) ||
      !(v_angular > 0.0 && v_angular <= kMaxAngular) ||
      !(v_torso > 0.0 && v_torso <= kMaxTorso))
    {
      throw std::invalid_argument("Invalid deadzone or Galbot movement limit");
    }
  }
};

struct MotionCommand
{
  double linear_x = 0.0;
  double linear_y = 0.0;
  double torso_rate = 0.0;
  double angular_z = 0.0;

  // 检查有任一轴刚转为零，松键和异常不等下一个周期才发布。
  bool stops_part_of(const MotionCommand & previous) const
  {
    return (linear_x == 0.0 && previous.linear_x != 0.0) ||
           (linear_y == 0.0 && previous.linear_y != 0.0) ||
           (torso_rate == 0.0 && previous.torso_rate != 0.0) ||
           (angular_z == 0.0 && previous.angular_z != 0.0);
  }

  // 缩放组合平移的两个分量，保留方向和各轴的硬上限。
  void limit_translation()
  {
    const auto speed = std::hypot(linear_x, linear_y);
    if (speed > kMaxLinear) {
      const auto factor = std::nextafter(kMaxLinear, 0.0) / speed;
      linear_x *= factor;
      linear_y *= factor;
    }
  }
};

class GalbotJoySafety
{
public:
  // 验证并固定手柄映射，初始要求两个肩键松开且两个摇杆归中。
  explicit GalbotJoySafety(JoyConfig config) : config_(config) {config_.validate();}

  // 处理一条有效的新手柄快照，两个肩键分别控制其对应的两条轴。
  void receive(
    const std::vector<float> & axes, const std::vector<std::int32_t> & buttons,
    SteadyClock::time_point now, const std::string & source_frame = {})
  {
    expire(now);
    if (!valid(axes, buttons) || !update_source(source_frame)) {
      reset();
      return;
    }
    fresh_ = true;
    last_received_ = now;

    const auto x = scale(axes[config_.axis_linear], config_.v_linear);
    const auto yaw = scale(axes[config_.axis_angular], config_.v_angular);
    const auto y = scale(axes[config_.axis_lateral], config_.v_lateral);
    const auto torso = scale(axes[config_.axis_torso], config_.v_torso);
    const bool lb = buttons[config_.enable_button] != 0;
    const bool rb = buttons[config_.right_enable_button] != 0;

    if (needs_both_neutral_) {
      needs_both_neutral_ = lb || rb || x != 0.0 || yaw != 0.0 || y != 0.0 || torso != 0.0;
      if (needs_both_neutral_) {
        return;
      }
    }
    apply_channel(lb, x, yaw, left_ready_, command_.linear_x, command_.angular_z);
    apply_channel(rb, y, torso, right_ready_, command_.linear_y, command_.torso_rate);
  }

  // 超时即清零；每次发布独立计算平面速度限制，避免状态反复缩小。
  MotionCommand current(SteadyClock::time_point now)
  {
    expire(now);
    auto bounded = command_;
    bounded.limit_translation();
    return bounded;
  }

  // 全局故障同时撤销两组使能，但保留接收器代次，用于拒绝倒退的帧。
  void reset()
  {
    fresh_ = false;
    needs_both_neutral_ = true;
    reset_left();
    reset_right();
  }

private:
  // 左肩键松开只清除前后和转向，不影响右侧控制。
  void reset_left()
  {
    left_ready_ = false;
    command_.linear_x = 0.0;
    command_.angular_z = 0.0;
  }

  // 右肩键松开只清除横移和升降，不影响左侧控制。
  void reset_right()
  {
    right_ready_ = false;
    command_.linear_y = 0.0;
    command_.torso_rate = 0.0;
  }

  // 松键时输出零，只有实际松键且两轴回中才可再次按键使能。
  static void apply_channel(
    bool pressed, double first, double second, bool & ready, double & out_first,
    double & out_second)
  {
    if (!pressed) {
      ready = first == 0.0 && second == 0.0;
    }
    out_first = (pressed && ready) ? first : 0.0;
    out_second = (pressed && ready) ? second : 0.0;
  }

  // 严格解析用斜线分隔的三个无符号代次，避免坏字段导致控制进程异常。
  static bool parse_generations(const std::string & frame, std::array<std::uint64_t, 3> & ids)
  {
    std::size_t offset = sizeof("galbot_joy/") - 1;
    for (auto & id : ids) {
      const auto start = offset;
      while (offset < frame.size() && frame[offset] >= '0' && frame[offset] <= '9') {
        const auto digit = static_cast<std::uint64_t>(frame[offset++] - '0');
        if (id > (std::numeric_limits<std::uint64_t>::max() - digit) / 10) {
          return false;
        }
        id = 10 * id + digit;
      }
      if (offset == start || (offset < frame.size() && frame[offset] != '/')) {
        return false;
      }
      ++offset;
    }
    return offset == frame.size() + 1;
  }

  // 字段变化时只撤销松键的通道。新接收器或旧帧倒退时清除双通道。
  bool update_source(const std::string & frame)
  {
    if (frame == input_frame_) {
      return true;
    }
    const bool tracked = frame.compare(0, sizeof("galbot_joy/") - 1, "galbot_joy/") == 0;
    if (tracked_ && !tracked) {
      return false;
    }
    std::array<std::uint64_t, 3> ids{{0, 0, 0}};
    if (tracked && !parse_generations(frame, ids)) {
      return false;
    }
    if (tracked && tracked_ &&
      (ids[0] < generations_[0] || (ids[0] == generations_[0] &&
      (ids[1] < generations_[1] || ids[2] < generations_[2]))))
    {
      return false;
    }
    if (!tracked || !tracked_ || ids[0] != generations_[0]) {
      reset();
    } else {
      if (ids[1] != generations_[1]) {
        reset_left();
      }
      if (ids[2] != generations_[2]) {
        reset_right();
      }
    }
    input_frame_ = frame;
    tracked_ = tracked;
    generations_ = ids;
    return true;
  }

  // 校验数组长度和数值后才允许访问所配置的索引。
  bool valid(const std::vector<float> & axes, const std::vector<std::int32_t> & buttons) const
  {
    const auto axis = std::max({config_.axis_linear, config_.axis_angular,
        config_.axis_lateral, config_.axis_torso});
    const auto button = std::max(config_.enable_button, config_.right_enable_button);
    return axes.size() > static_cast<std::size_t>(axis) &&
           buttons.size() > static_cast<std::size_t>(button) &&
           std::all_of(axes.begin(), axes.end(),
             [](float value) {return value >= -1.0f && value <= 1.0f;}) &&
           std::all_of(buttons.begin(), buttons.end(),
             [](std::int32_t value) {return value == 0 || value == 1;});
  }

  // 将死区外的剩余行程映射到对应限速并保留轴符号。
  double scale(double axis, double limit) const
  {
    const auto magnitude = std::max(0.0, std::abs(axis) - config_.deadzone);
    return std::copysign(limit * (magnitude / (1.0 - config_.deadzone)), axis);
  }

  // 边界含 300 ms，迟到的持键帧不能沿用历史使能。
  void expire(SteadyClock::time_point now)
  {
    if (fresh_ && now - last_received_ >= kJoyTimeout) {
      reset();
    }
  }

  const JoyConfig config_;
  std::string input_frame_;
  std::array<std::uint64_t, 3> generations_{{0, 0, 0}};
  MotionCommand command_;
  bool tracked_ = false;
  bool needs_both_neutral_ = true;
  bool left_ready_ = false;
  bool right_ready_ = false;
  bool fresh_ = false;
  SteadyClock::time_point last_received_;
};

}  // namespace wheeltec_joy

#endif  // WHEELTEC_JOY__GALBOT_JOY_SAFETY_HPP_
