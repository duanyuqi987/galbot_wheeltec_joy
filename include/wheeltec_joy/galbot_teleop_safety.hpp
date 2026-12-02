#ifndef WHEELTEC_JOY__GALBOT_TELEOP_SAFETY_HPP_
#define WHEELTEC_JOY__GALBOT_TELEOP_SAFETY_HPP_

#include "wheeltec_joy/galbot_joy_safety.hpp"

namespace wheeltec_joy
{

constexpr std::size_t kAxisLt = 2;
constexpr std::size_t kAxisRt = 5;
constexpr double kTriggerDeadzone = 0.05;
constexpr double kPi = 3.14159265358979323846;
constexpr auto kCommandPeriod = std::chrono::milliseconds(50);

enum class TeleopMode : std::uint8_t {Base, Arm};
enum class TeleopArm : std::uint8_t {None, Left, Right};
enum class InputState {Waiting, Invalid, Expired, NeutralRequired, Ready};

struct TeleopCommand
{
  std::uint64_t epoch = 1;
  TeleopMode mode = TeleopMode::Base;
  TeleopArm arm = TeleopArm::None;
  bool enabled = false;
  bool rotation_mode = false;
  bool precision = false;
  bool source_valid = false;
  MotionCommand body;
  std::array<double, 3> linear{{0.0, 0.0, 0.0}};
  std::array<double, 3> angular{{0.0, 0.0, 0.0}};
  double gripper_rate = 0.0;

  // 真实输入保留 Joy Header。合成全零使用空 Header，只撤销旧动作。
  template<typename Header>
  Header source_header(const Header & sample) const
  {
    return source_valid ? sample : Header();
  }

  // 速度归零时保留上下文，桥接器据此停止当前控制目标。
  void clear_motion()
  {
    enabled = false;
    body = {};
    linear.fill(0.0);
    angular.fill(0.0);
    gripper_rate = 0.0;
  }

  // 任一分量归零、使能撤销或进入新代次时立即通知桥接器。
  bool stops_part_of(const TeleopCommand & previous) const
  {
    if (epoch != previous.epoch || (!enabled && previous.enabled) ||
      body.stops_part_of(previous.body) ||
      (gripper_rate == 0.0 && previous.gripper_rate != 0.0))
    {
      return true;
    }
    for (std::size_t index = 0; index < linear.size(); ++index) {
      if ((linear[index] == 0.0 && previous.linear[index] != 0.0) ||
        (angular[index] == 0.0 && previous.angular[index] != 0.0))
      {
        return true;
      }
    }
    return false;
  }
};

struct JoyEdges
{
  bool new_source = false;
  bool lb_released = false;
  bool rb_released = false;
  unsigned presses = 0;
  unsigned eligible = 0;
};

// 验证接收器代次及按键沿。丢失的单个沿可恢复，歧义的跳号只更新基准并报告故障。
class GalbotJoySource
{
public:
  // 返回当前帧可核实的边沿，SDL 仅在干运行下使用快照差分。
  bool update(
    const std::string & frame, unsigned buttons, bool allow_sdl, JoyEdges & edges)
  {
    if (allow_sdl && !tracked_ && (frame.empty() || frame == "joy")) {
      update_sdl(buttons, edges);
      return true;
    }

    Fields fields{{}};
    if (!parse(frame, fields) || (tracked_ && fields[0] < last_[0])) {
      return false;
    }
    edges.new_source = !tracked_ || fields[0] != last_[0];
    // 倒退帧不能改写基准，否则下一条正常快照会重放旧的按下沿。
    if (!edges.new_source && backwards(fields)) {
      return false;
    }
    const bool valid = edges.new_source || compare(fields, buttons, edges);
    seen_ = true;
    tracked_ = true;
    last_ = fields;
    buttons_ = buttons;
    return valid;
  }

  // 将已校验的两组肩键代次交给原有底盘门禁，保持两侧的独立停止行为。
  std::string body_frame() const
  {
    if (!tracked_) {
      return {};
    }
    return "galbot_joy/" + std::to_string(last_[0]) + "/" +
           std::to_string(last_[1]) + "/" + std::to_string(last_[2]);
  }

private:
  using Fields = std::array<std::uint64_t, 8>;
  static constexpr unsigned kFaceMask = 0x0f;
  static constexpr unsigned kLbMask = 0x10;
  static constexpr unsigned kRbMask = 0x20;

  // 精确读取 receiver/LB/RB/A/B/X/Y/mask，拒绝溢出、缺字段或尾随分隔符。
  static bool parse(const std::string & frame, Fields & fields)
  {
    constexpr auto prefix = "galbot_joy_v2/";
    std::size_t offset = sizeof("galbot_joy_v2/") - 1;
    if (frame.compare(0, offset, prefix) != 0) {
      return false;
    }
    for (std::size_t index = 0; index < fields.size(); ++index) {
      auto & value = fields[index];
      const auto start = offset;
      while (offset < frame.size() && frame[offset] >= '0' && frame[offset] <= '9') {
        const auto digit = static_cast<std::uint64_t>(frame[offset++] - '0');
        if (value > (std::numeric_limits<std::uint64_t>::max() - digit) / 10) {
          return false;
        }
        value = 10 * value + digit;
      }
      if (offset == start || (index + 1 < fields.size() &&
        (offset == frame.size() || frame[offset++] != '/')))
      {
        return false;
      }
    }
    if (offset != frame.size() || fields[0] == 0 || fields.back() > kFaceMask) {
      return false;
    }
    for (std::size_t index = 0; index < 4; ++index) {
      if ((fields.back() & (1u << index)) && fields[3 + index] == 0) {
        return false;
      }
    }
    return true;
  }

  // 判断同一接收器的边沿计数是否出现旧帧。
  bool backwards(const Fields & fields) const
  {
    for (std::size_t index = 1; index + 1 < fields.size(); ++index) {
      if (fields[index] < last_[index]) {
        return true;
      }
    }
    return false;
  }

  // 整批只接受相邻计数及一致的按键状态，资格位只能跟随相应的按下沿改变。
  bool compare(const Fields & fields, unsigned buttons, JoyEdges & edges) const
  {
    for (std::size_t index = 1; index + 1 < fields.size(); ++index) {
      if (fields[index] - last_[index] > 1) {
        return false;
      }
    }
    edges.lb_released = fields[1] != last_[1];
    edges.rb_released = fields[2] != last_[2];
    for (std::size_t index = 0; index < 4; ++index) {
      if (fields[3 + index] != last_[3 + index]) {
        edges.presses |= 1u << index;
      }
    }
    edges.eligible = static_cast<unsigned>(fields.back());
    const auto falling = buttons_ & ~buttons;
    const auto rising = buttons & ~buttons_;
    const auto changed_mask = static_cast<unsigned>(fields.back() ^ last_.back());
    return (!(falling & kLbMask) || edges.lb_released) &&
           (!(falling & kRbMask) || edges.rb_released) &&
           ((rising & kFaceMask & ~edges.presses) == 0) &&
           ((changed_mask & ~edges.presses) == 0);
  }

  // 干运行 SDL 不带代次，首帧只建立基准，后续按可见边沿更新。
  void update_sdl(unsigned buttons, JoyEdges & edges)
  {
    edges.new_source = !seen_;
    if (seen_) {
      const auto falling = buttons_ & ~buttons;
      edges.lb_released = falling & kLbMask;
      edges.rb_released = falling & kRbMask;
      edges.presses = (buttons & ~buttons_) & kFaceMask;
      edges.eligible = kFaceMask;
    }
    buttons_ = buttons;
    seen_ = true;
  }

  Fields last_{{}};
  unsigned buttons_ = 0;
  bool seen_ = false;
  bool tracked_ = false;
};

class GalbotTeleopSafety
{
public:
  // 固定双臂模式的面键及扳机，校验自定义底盘映射不与它们重叠。
  explicit GalbotTeleopSafety(JoyConfig config, bool allow_sdl = false)
  : config_(config), body_(config), allow_sdl_(allow_sdl)
  {
    const std::array<std::int64_t, 4> axes{{
      config.axis_linear, config.axis_angular, config.axis_waist, config.axis_torso}};
    if (config.enable_button < 4 || config.right_enable_button < 4 ||
      std::find(axes.begin(), axes.end(), kAxisLt) != axes.end() ||
      std::find(axes.begin(), axes.end(), kAxisRt) != axes.end())
    {
      throw std::invalid_argument("肩键和摇杆不能与面键或扳机共用索引");
    }
  }

  // 接收一条在源时限内的快照，余量从原始采样时间计算，不在接收时续期。
  bool receive(
    const std::vector<float> & axes, const std::vector<std::int32_t> & buttons,
    SteadyClock::time_point now, const std::string & frame,
    SteadyClock::duration remaining = kJoyTimeout)
  {
    current(now);
    if (remaining <= SteadyClock::duration::zero()) {
      reset(InputState::Expired);
      return false;
    }
    if (!valid(axes, buttons)) {
      reset(InputState::Invalid);
      return false;
    }
    const Input input = read_input(axes, buttons);
    JoyEdges edges;
    if (!source_.update(frame, input.buttons, allow_sdl_, edges)) {
      reset(InputState::Invalid);
      return false;
    }
    if (edges.new_source) {
      const auto next_epoch = command_.epoch + 1;
      reset();
      command_.epoch = next_epoch;
      command_.arm = TeleopArm::None;
      command_.precision = false;
    }
    deadline_ = now + std::min(remaining, SteadyClock::duration(kJoyTimeout));
    command_.source_valid = true;
    route(axes, buttons, input, edges, now);
    return true;
  }

  // 到达单调时钟截止点时立即撤销两组使能，切断活动目标。
  TeleopCommand current(SteadyClock::time_point now)
  {
    if (command_.source_valid && now >= deadline_) {
      reset(InputState::Expired);
    }
    return command_;
  }

  // 全局故障保留挡位上下文和接收器计数，禁止持键帧在恢复时重新授权动作。
  void reset(InputState state = InputState::Waiting)
  {
    if (command_.source_valid || input_state_ != state) {
      ++command_.epoch;
    }
    input_state_ = state;
    command_.source_valid = false;
    needs_neutral_ = true;
    arm_lb_ready_ = false;
    layer_pending_ = false;
    command_.rotation_mode = false;
    command_.clear_motion();
    body_.reset();
  }

  // 供状态话题报告输入故障、等待回中和已就绪。
  InputState input_state() const {return input_state_;}

private:
  static constexpr unsigned kA = 1u << 0;
  static constexpr unsigned kB = 1u << 1;
  static constexpr unsigned kX = 1u << 2;
  static constexpr unsigned kY = 1u << 3;

  struct Input
  {
    double left_up;
    double left_left;
    double right_up;
    double right_left;
    double lt;
    double rt;
    bool lb;
    bool rb;
    unsigned buttons;

    // 摇杆采用死区后的值，精确零表示可以切换解释层。
    bool sticks_neutral() const
    {
      return left_up == 0.0 && left_left == 0.0 && right_up == 0.0 && right_left == 0.0;
    }

    // 切换模式、选臂或档位时要求双肩、双杆和扳机全部处于中立。
    bool neutral() const {return !lb && !rb && controls_neutral();}

    // 使能新的手臂周期前，确认此前没有遗留的摇杆或抓取指令。
    bool controls_neutral() const {return sticks_neutral() && lt == 0.0 && rt == 0.0;}
  };

  // 校验全部输入值和配置对应的数组界限，拒绝 NaN 与越界。
  bool valid(const std::vector<float> & axes, const std::vector<std::int32_t> & buttons) const
  {
    const auto axis = std::max({config_.axis_linear, config_.axis_angular,
        config_.axis_waist, config_.axis_torso, static_cast<std::int64_t>(kAxisRt)});
    const auto button = std::max(config_.enable_button, config_.right_enable_button);
    return axes.size() > static_cast<std::size_t>(axis) &&
           buttons.size() > static_cast<std::size_t>(button) &&
           std::all_of(axes.begin(), axes.end(),
             [](float value) {return value >= -1.0f && value <= 1.0f;}) &&
           std::all_of(buttons.begin(), buttons.end(),
             [](std::int32_t value) {return value == 0 || value == 1;});
  }

  // 将死区以外的行程线性映射到满量程，保留原轴符号。
  double stick(double axis) const
  {
    const auto magnitude = std::max(0.0, std::abs(axis) - config_.deadzone);
    return std::copysign(magnitude / (1.0 - config_.deadzone), axis);
  }

  // 飞智扳机释放在 +1，按到底为 -1，压力归一后去除小幅噪声。
  static double trigger(double axis)
  {
    const auto pressure = (1.0 - axis) / 2.0;
    return std::max(0.0, pressure - kTriggerDeadzone) / (1.0 - kTriggerDeadzone);
  }

  // 提取归一轴值和六个受代次追踪的按键状态。
  Input read_input(
    const std::vector<float> & axes, const std::vector<std::int32_t> & buttons) const
  {
    const bool lb = buttons[config_.enable_button] != 0;
    const bool rb = buttons[config_.right_enable_button] != 0;
    unsigned mask = (static_cast<unsigned>(lb) << 4) | (static_cast<unsigned>(rb) << 5);
    for (std::size_t index = 0; index < 4; ++index) {
      mask |= static_cast<unsigned>(buttons[index]) << index;
    }
    return {stick(axes[config_.axis_linear]), stick(axes[config_.axis_angular]),
      stick(axes[config_.axis_torso]), stick(axes[config_.axis_waist]),
      trigger(axes[kAxisLt]), trigger(axes[kAxisRt]), lb, rb, mask};
  }

  // 保持原底盘双通道控制，手臂只接收本模式下已经过门禁的输入。
  void route(
    const std::vector<float> & axes, const std::vector<std::int32_t> & buttons,
    const Input & input, const JoyEdges & edges, SteadyClock::time_point now)
  {
    const bool was_waiting = needs_neutral_;
    if (needs_neutral_ && !input.neutral()) {
      if (edges.lb_released) {
        ++command_.epoch;
      }
      input_state_ = InputState::NeutralRequired;
      return;
    }
    needs_neutral_ = false;
    input_state_ = InputState::Ready;
    command_.clear_motion();
    if (!was_waiting && input.neutral()) {
      apply_press(edges, now);
    }
    if (command_.mode == TeleopMode::Base) {
      if (edges.lb_released) {
        ++command_.epoch;
      }
      body_.receive(axes, buttons, now, source_.body_frame());
      command_.body = body_.current(now);
      command_.enabled = MotionCommand{}.stops_part_of(command_.body);
    } else {
      apply_arm(input, edges, now);
    }
  }

  // 同帧多个面键或不合格的最新按下沿全部消费，防止松肩后补切。
  void apply_press(const JoyEdges & edges, SteadyClock::time_point now)
  {
    if ((edges.presses & edges.eligible) != edges.presses) {
      return;
    }
    if (edges.presses == kY) {
      command_.mode = command_.mode == TeleopMode::Base ? TeleopMode::Arm : TeleopMode::Base;
      command_.arm = TeleopArm::None;
      command_.precision = false;
      command_.rotation_mode = false;
      arm_lb_ready_ = false;
      layer_pending_ = false;
      body_.reset();
      arm_boundary(now);
    } else if (command_.mode == TeleopMode::Arm) {
      if (edges.presses == kX || edges.presses == kB) {
        const auto arm = edges.presses == kX ? TeleopArm::Left : TeleopArm::Right;
        command_.arm = command_.arm == arm ? TeleopArm::None : arm;
        arm_boundary(now);
      } else if (edges.presses == kA) {
        command_.precision = !command_.precision;
      }
    }
  }

  // 新手臂代次留出至少一个发布周期的全零窗口，供桥接器停止旧目标。
  void arm_boundary(SteadyClock::time_point now)
  {
    ++command_.epoch;
    arm_quiet_until_ = now + kCommandPeriod;
  }

  // 跟踪姿态层及 LB 重按，层改变后要求后续样本实际回中。
  void apply_arm(const Input & input, const JoyEdges & edges, SteadyClock::time_point now)
  {
    const bool selected = command_.arm != TeleopArm::None;
    const bool rotation = selected && input.lb && input.rb;
    const bool layer_changed = rotation != command_.rotation_mode ||
      (selected && input.lb && edges.rb_released);
    command_.rotation_mode = rotation;
    if (layer_changed || edges.lb_released) {
      arm_boundary(now);
      layer_pending_ = layer_changed && input.lb;
      arm_lb_ready_ = arm_lb_ready_ && !edges.lb_released;
    }
    if (!input.lb) {
      arm_lb_ready_ = selected && input.controls_neutral();
      layer_pending_ = false;
      return;
    }
    if (!selected || !arm_lb_ready_ || layer_pending_) {
      if (layer_pending_ && !layer_changed && input.sticks_neutral()) {
        layer_pending_ = false;
      }
      input_state_ = selected ? InputState::NeutralRequired : InputState::Ready;
      return;
    }
    if (now >= arm_quiet_until_) {
      set_arm_motion(input);
    }
  }

  // 按范数等比缩放，在多轴硬限边界预留跨语言重算范数的舍入余量。
  static std::array<double, 3> bounded(double x, double y, double z, double limit)
  {
    constexpr auto multi_axis_limit = 1.0 - 4 * std::numeric_limits<double>::epsilon();
    const auto active_axes = (x != 0.0) + (y != 0.0) + (z != 0.0);
    const auto target_norm = active_axes > 1 ? multi_axis_limit : 1.0;
    const auto norm = std::sqrt(x * x + y * y + z * z);
    const auto factor = norm > target_norm ? limit * target_norm / norm : limit;
    return {{x * factor, y * factor, z * factor}};
  }

  // 平移与姿态互斥，抓取方向由单独一侧的扳机授权。
  void set_arm_motion(const Input & input)
  {
    command_.enabled = true;
    if (command_.rotation_mode) {
      command_.angular = bounded(input.right_left, input.left_up, input.left_left,
          (command_.precision ? 1.0 : 5.0) * kPi / 180.0);
    } else {
      command_.linear = bounded(input.left_up, input.left_left, input.right_up,
          command_.precision ? 0.005 : 0.02);
    }
    if (input.lt == 0.0 || input.rt == 0.0) {
      command_.gripper_rate = (input.lt - input.rt) * (command_.precision ? 0.005 : 0.01);
    }
  }

  const JoyConfig config_;
  GalbotJoySafety body_;
  const bool allow_sdl_;
  GalbotJoySource source_;
  TeleopCommand command_;
  InputState input_state_ = InputState::Waiting;
  bool needs_neutral_ = true;
  bool arm_lb_ready_ = false;
  bool layer_pending_ = false;
  SteadyClock::time_point deadline_{};
  SteadyClock::time_point arm_quiet_until_{};
};

}  // namespace wheeltec_joy

#endif  // WHEELTEC_JOY__GALBOT_TELEOP_SAFETY_HPP_
