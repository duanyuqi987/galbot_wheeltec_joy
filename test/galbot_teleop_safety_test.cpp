#include <cmath>
#include <cstdlib>
#include <iostream>

#include "wheeltec_joy/galbot_teleop_safety.hpp"

namespace
{

using namespace std::chrono_literals;
using wheeltec_joy::GalbotTeleopSafety;
using wheeltec_joy::InputState;
using wheeltec_joy::JoyConfig;
using wheeltec_joy::SteadyClock;
using wheeltec_joy::TeleopArm;
using wheeltec_joy::TeleopCommand;
using wheeltec_joy::TeleopMode;

constexpr unsigned kA = 0;
constexpr unsigned kB = 1;
constexpr unsigned kX = 2;
constexpr unsigned kY = 3;
constexpr unsigned kLb = 4;
constexpr unsigned kRb = 5;
constexpr double kDegrees = wheeltec_joy::kPi / 180.0;

// Release 构建也执行断言，首个错误给出具体用例。
void check(bool passed, const char * scenario)
{
  if (!passed) {
    std::cerr << scenario << '\n';
    std::exit(1);
  }
}

// 遥控速度的比较允许浮点舍入误差。
bool near(double actual, double expected)
{
  return std::abs(actual - expected) < 1e-9;
}

// 验证三轴归一化的范数，覆盖对角线叠加。
double norm(const std::array<double, 3> & axes)
{
  return std::sqrt(axes[0] * axes[0] + axes[1] * axes[1] + axes[2] * axes[2]);
}

// 任一分量非零都属于潜在的执行器动作。
bool no_motion(const TeleopCommand & cmd)
{
  return cmd.body.linear_x == 0 && cmd.body.angular_z == 0 && cmd.body.waist_rate == 0 &&
         cmd.body.torso_rate == 0 && norm(cmd.linear) == 0 && norm(cmd.angular) == 0 &&
         cmd.gripper_rate == 0;
}

struct Pad
{
  GalbotTeleopSafety safety{JoyConfig{}};
  std::vector<float> axes{0, 0, 1, 0, 0, 1};
  std::vector<std::int32_t> buttons{0, 0, 0, 0, 0, 0};
  std::array<unsigned, 6> edges{{}};
  unsigned eligible = 0;
  unsigned receiver = 17;
  SteadyClock::time_point now{};

  // 同时模拟真实肩键值和释放计数。
  void shoulder(unsigned key, bool down)
  {
    if (buttons[key] && !down) {
      ++edges[key];
    }
    buttons[key] = down;
  }

  // 只用代次模拟可发生在同一读批内的短按，按钮快照仍为松开。
  void tap(unsigned key, bool valid_at_event = true)
  {
    ++edges[key];
    const auto bit = 1u << key;
    eligible &= ~bit;
    if (valid_at_event) {
      eligible |= bit;
    }
  }

  // 依照设备 guard 的 v2 格式构造快照标签。
  std::string frame() const
  {
    auto out = "galbot_joy_v2/" + std::to_string(receiver);
    const auto order = {kLb, kRb, kA, kB, kX, kY};
    for (auto key : order) {
      out += "/" + std::to_string(edges[key]);
    }
    return out + "/" + std::to_string(eligible);
  }

  // 时钟和源余量互相独立，便于模拟 DDS 内已经耗去的时间。
  TeleopCommand tick(SteadyClock::duration remaining = 300ms)
  {
    now += 50ms;
    check(safety.receive(axes, buttons, now, frame(), remaining), "valid pad sample");
    return safety.current(now);
  }

  // 模拟完整的自然松肩和静止扳机。
  void neutral()
  {
    shoulder(kLb, false);
    shoulder(kRb, false);
    axes = {0, 0, 1, 0, 0, 1};
  }

  // 从开机待命进入已选手臂并获得稳定的全零边界。
  void select(unsigned face = kX)
  {
    tick();
    tap(kY);
    tick();
    tap(face);
    tick();
    tick();
  }
};

// 切换、选臂和同键锁定一律经全中立及独立有效按下沿。
void test_modes_and_selection()
{
  Pad pad;
  const auto base = pad.tick();
  pad.shoulder(kLb, true);
  pad.axes[1] = 1;
  pad.tap(kY, false);
  auto cmd = pad.tick();
  check(cmd.mode == TeleopMode::Base && near(cmd.body.linear_x, 0.35), "held Y ignored");
  pad.neutral();
  cmd = pad.tick();
  check(cmd.mode == TeleopMode::Base && no_motion(cmd), "no deferred transition");

  pad.tap(kY, false);
  check(pad.tick().mode == TeleopMode::Base, "event-time gate holds despite neutral snapshot");
  pad.axes[5] = -1;
  pad.tap(kY);
  check(pad.tick().mode == TeleopMode::Base, "trigger blocks mode");
  pad.neutral();
  pad.tap(kY);
  pad.tap(kX);
  check(pad.tick().mode == TeleopMode::Base, "ambiguous simultaneous toggles consumed");

  pad.tap(kY);
  cmd = pad.tick();
  check(cmd.epoch > base.epoch && cmd.mode == TeleopMode::Arm && cmd.arm == TeleopArm::None &&
    !cmd.enabled && !cmd.precision && no_motion(cmd), "ARM enters locked ordinary");
  pad.shoulder(kLb, true);
  pad.axes[1] = 1;
  check(no_motion(pad.tick()), "no arm selection cannot move");
  pad.neutral();
  pad.tick();
  pad.tap(kX);
  cmd = pad.tick();
  check(cmd.arm == TeleopArm::Left && no_motion(cmd), "X selects left with barrier");
  const auto left_epoch = cmd.epoch;
  pad.tap(kB);
  cmd = pad.tick();
  check(cmd.arm == TeleopArm::Right && cmd.epoch > left_epoch && no_motion(cmd),
    "B selects right with barrier");
  pad.tap(kB);
  check(pad.tick().arm == TeleopArm::None, "B repeated locks");
  pad.tap(kX);
  pad.tick();
  pad.tap(kX);
  check(pad.tick().arm == TeleopArm::None, "X repeated locks");
  pad.tap(kY);
  cmd = pad.tick();
  check(cmd.mode == TeleopMode::Base && !cmd.enabled && no_motion(cmd),
    "Y returns to base without previous arm");
}

// 旧的底盘比例、倒车转向、双肩独立速度及松键代次仍走原门禁。
void test_base_independence()
{
  Pad pad;
  pad.tick();
  pad.shoulder(kLb, true);
  pad.shoulder(kRb, true);
  pad.axes = {1, -1, 1, -1, 1, 1};
  auto cmd = pad.tick();
  check(cmd.enabled && near(cmd.body.linear_x, -0.35) && near(cmd.body.angular_z, 0.30) &&
    near(cmd.body.waist_rate, -0.10) && near(cmd.body.torso_rate, 0.01),
    "base motion and torso full scale");
  const auto epoch = cmd.epoch;
  ++pad.edges[kLb];
  cmd = pad.tick();
  check(cmd.epoch > epoch && cmd.body.linear_x == 0 && cmd.body.angular_z == 0 &&
    near(cmd.body.waist_rate, -0.10) && near(cmd.body.torso_rate, 0.01),
    "skipped LB release retains RB");
  pad.shoulder(kLb, false);
  pad.axes[0] = 0;
  pad.axes[1] = 0;
  pad.tick();
  pad.shoulder(kLb, true);
  pad.axes[1] = 1;
  ++pad.edges[kRb];
  cmd = pad.tick();
  check(near(cmd.body.linear_x, 0.35) && cmd.body.waist_rate == 0 && cmd.body.torso_rate == 0,
    "skipped RB release retains LB");
}

// 翻转正负方向、最终右臂路由、精细档与扳机同时按下的互斥。
void test_translation_and_gripper()
{
  Pad pad;
  pad.select(kB);
  pad.shoulder(kLb, true);
  pad.axes = {1, -1, -1, -1, 1, 1};
  auto cmd = pad.tick();
  check(cmd.enabled && cmd.arm == TeleopArm::Right && !cmd.rotation_mode &&
    cmd.linear[0] < 0 && cmd.linear[1] > 0 && cmd.linear[2] > 0 &&
    near(norm(cmd.linear), 0.02) && norm(cmd.angular) == 0 &&
    cmd.body.linear_x == 0 && near(cmd.gripper_rate, 0.01), "right arm xyz and LT open");
  pad.axes = {-1, 1, 1, 1, -1, -1};
  cmd = pad.tick();
  check(cmd.linear[0] > 0 && cmd.linear[1] < 0 && cmd.linear[2] < 0 &&
    near(cmd.gripper_rate, -0.01), "opposite xyz and RT close");
  pad.axes[2] = -0.8f;
  check(pad.tick().gripper_rate == 0, "both triggers stop gripper");
  pad.axes = {0, 0, 0, 1, 0, 1};
  cmd = pad.tick();
  check(norm(cmd.linear) == 0 && cmd.gripper_rate > 0 && cmd.gripper_rate < 0.01,
    "right stick LR unused and trigger proportional");
  pad.neutral();
  pad.tap(kA);
  cmd = pad.tick();
  check(cmd.precision && !cmd.enabled && no_motion(cmd), "A enters precision while neutral");
  pad.shoulder(kLb, true);
  pad.axes = {0, 1, 1, 0, 0, -1};
  cmd = pad.tick();
  check(near(cmd.linear[0], 0.005) && near(cmd.gripper_rate, -0.005), "fine translation and grip");
  pad.neutral();
  pad.tap(kA);
  check(!pad.tick().precision, "A returns to ordinary");
}

// 用更高精度重算 ROS 分量范数，覆盖 C++ 和 Python 舍入路径不一致。
void check_speed_ceiling(
  const std::array<double, 3> & axes, double ceiling, const char * scenario)
{
  const long double x = axes[0];
  const long double y = axes[1];
  const long double z = axes[2];
  const auto actual = std::sqrt(x * x + y * y + z * z);
  check(actual <= ceiling && near(static_cast<double>(actual), ceiling), scenario);
}

// 斜向满行程不得因舍入超硬上限，单根轴满推仍达到硬上限。
void test_vector_speed_limits()
{
  for (const bool fine : {false, true}) {
    Pad pad;
    pad.select();
    if (fine) {
      pad.tap(kA);
      pad.tick();
    }
    const double linear_limit = fine ? 0.005 : 0.02;
    const double angular_limit = (fine ? 1.0 : 5.0) * wheeltec_joy::kPi / 180.0;
    pad.shoulder(kLb, true);
    pad.axes = {0.96438682f, -0.91623932f, 1, 0, 0.92951554f, 1};
    check_speed_ceiling(pad.tick().linear, linear_limit, "diagonal translation hard ceiling");
    pad.axes = {0, 1, 1, 0, 0, 1};
    check(pad.tick().linear[0] == linear_limit, "single-axis full translation really full");

    pad.shoulder(kRb, true);
    pad.axes = {0, 0, 1, 0, 0, 1};
    pad.tick();
    pad.tick();
    pad.axes = {0.802093264f, -0.752735401f, 1, 0.898421895f, 0, 1};
    check_speed_ceiling(pad.tick().angular, angular_limit, "diagonal rotation hard ceiling");
    pad.axes = {0, 0, 1, 1, 0, 1};
    check(pad.tick().angular[0] == angular_limit, "single-axis full rotation really full");
  }
}

// 姿态层切换归零，既有摇杆必须实际经过回中边界。
void test_rotation_layer()
{
  Pad pad;
  pad.select();
  pad.shoulder(kLb, true);
  pad.axes[1] = 1;
  const auto moving = pad.tick();
  pad.shoulder(kRb, true);
  auto cmd = pad.tick();
  check(cmd.epoch > moving.epoch && cmd.rotation_mode && !cmd.enabled &&
    no_motion(cmd) && cmd.stops_part_of(moving), "layer switch stops translation immediately");
  check(no_motion(pad.tick()), "held translation does not become pitch");
  pad.axes[1] = 0;
  check(no_motion(pad.tick()), "recenter before pose");
  pad.axes = {1, -1, 1, -1, 1, 1};
  cmd = pad.tick();
  check(cmd.enabled && cmd.arm == TeleopArm::Left && norm(cmd.linear) == 0 &&
    cmd.angular[0] < 0 && cmd.angular[1] < 0 && cmd.angular[2] > 0 &&
    near(norm(cmd.angular), 5 * kDegrees), "roll pitch yaw and ordinary norm");
  pad.axes = {-1, 1, 1, 1, -1, 1};
  cmd = pad.tick();
  check(cmd.angular[0] > 0 && cmd.angular[1] > 0 && cmd.angular[2] < 0,
    "opposite pose directions");
  pad.shoulder(kRb, false);
  cmd = pad.tick();
  check(!cmd.rotation_mode && no_motion(cmd) && no_motion(pad.tick()),
    "RB release cannot become translation");
  pad.axes = {0, 0, 1, 0, 0, 1};
  pad.tick();
  pad.axes[1] = 1;
  cmd = pad.tick();
  check(cmd.enabled && norm(cmd.linear) > 0, "translation after recenter");
  ++pad.edges[kRb];
  const auto hidden_layer = pad.tick();
  check(hidden_layer.epoch > cmd.epoch && !hidden_layer.rotation_mode &&
    no_motion(hidden_layer) && no_motion(pad.tick()), "hidden RB pulse revokes old motion");
  pad.neutral();
  pad.tap(kA);
  check(pad.tick().precision, "select fine rotation from neutral");
  pad.shoulder(kLb, true);
  pad.shoulder(kRb, true);
  const auto edge = pad.tick();
  check(edge.rotation_mode && !edge.enabled && no_motion(edge), "fine rotation starts with zero");
  check(no_motion(pad.tick()), "post-switch neutral sample");
  pad.axes = {0, 0, -1, 1, -1, 1};
  cmd = pad.tick();
  check(near(cmd.angular[0], kDegrees) && near(cmd.gripper_rate, 0.005) &&
    norm(cmd.linear) == 0, "fine roll plus grip, no translation");
}

// 源有效期、松键及热插拔都撤销旧所有权，重新操作之前必须先实测中立。
void test_release_timeout_and_reconnect()
{
  Pad pad;
  pad.select();
  pad.shoulder(kLb, true);
  pad.axes[1] = 1;
  auto cmd = pad.tick(20ms);
  check(cmd.enabled && near(cmd.linear[0], 0.02), "fresh command before source deadline");
  const auto active_epoch = cmd.epoch;
  cmd = pad.safety.current(pad.now + 20ms);
  check(cmd.epoch > active_epoch && no_motion(cmd) &&
    pad.safety.input_state() == InputState::Expired, "deadline includes transport age");
  check(no_motion(pad.tick()), "held sample cannot rearm after timeout");
  const auto locked_epoch = pad.safety.current(pad.now).epoch;
  ++pad.edges[kLb];
  cmd = pad.tick();
  check(cmd.epoch > locked_epoch && no_motion(cmd), "new release generation while recovery locked");
  pad.neutral();
  pad.tick();
  pad.shoulder(kLb, true);
  pad.axes[2] = -1;
  cmd = pad.tick();
  check(cmd.enabled && near(cmd.gripper_rate, 0.01), "neutral rearms grip");
  ++pad.edges[kLb];
  const auto stopped = pad.tick();
  check(stopped.epoch > cmd.epoch && stopped.stops_part_of(cmd) && !stopped.enabled &&
    no_motion(stopped) && no_motion(pad.tick()), "same-batch LB release forces stop");

  ++pad.receiver;
  pad.edges.fill(0);
  pad.eligible = 0;
  cmd = pad.tick();
  check(cmd.epoch > stopped.epoch && cmd.arm == TeleopArm::None && no_motion(cmd),
    "new source drops prior arm selection");
  const auto reconnected_epoch = cmd.epoch;
  --pad.receiver;
  check(!pad.safety.receive(pad.axes, pad.buttons, pad.now, pad.frame()), "old receiver rejected");
  check(pad.safety.current(pad.now).epoch > reconnected_epoch, "old receiver revokes authority");
}

// 故障输出为合成撤销帧，不能借最近有效快照的 Header 获得新代次的授权。
void test_only_valid_source_has_header()
{
  struct Header
  {
    std::uint64_t stamp;
    std::string frame_id;
  };

  Pad pad;
  const Header previous{123456, pad.frame()};
  const auto idle_header = pad.safety.current(pad.now).source_header(Header());
  check(idle_header.stamp == 0 && idle_header.frame_id.empty(), "idle uses empty header");

  const auto neutral = pad.tick();
  const auto neutral_header = neutral.source_header(previous);
  check(no_motion(neutral) && neutral_header.stamp == previous.stamp &&
    neutral_header.frame_id == previous.frame_id, "real neutral keeps the original Joy header");
  pad.tap(kY);
  const Header mode_sample{123506, pad.frame()};
  const auto switched = pad.tick();
  const auto mode_header = switched.source_header(mode_sample);
  check(no_motion(switched) && switched.epoch > neutral.epoch &&
    mode_header.stamp == mode_sample.stamp && mode_header.frame_id == mode_sample.frame_id,
    "real mode boundary keeps Joy header");

  check(!pad.safety.receive(pad.axes, pad.buttons, pad.now, "malformed", 299ms),
    "bad source rejected within preceding sample's lifetime");
  const auto invalid = pad.safety.current(pad.now);
  const auto invalid_header = invalid.source_header(mode_sample);
  check(invalid.epoch > switched.epoch && !invalid.enabled && no_motion(invalid) &&
    invalid_header.stamp == 0 && invalid_header.frame_id.empty(),
    "synthetic zero at new epoch cannot borrow a fresh old header");

  const Header next{234567, pad.frame()};
  const auto recovered = pad.tick(20ms).source_header(next);
  check(recovered.stamp == next.stamp && recovered.frame_id == next.frame_id,
    "fresh physical sample restores its own header after invalid input");
  const auto expired = pad.safety.current(pad.now + 20ms);
  const auto expired_header = expired.source_header(next);
  check(no_motion(expired) && expired_header.stamp == 0 && expired_header.frame_id.empty(),
    "expired sample cancels authority without a header");
}

// 畸形事件防止解锁，跳号到高基准后的旧帧不能重放。
void test_bad_input_and_dry_run()
{
  Pad pad;
  pad.tick();
  pad.tap(kY);
  pad.tap(kY);
  check(!pad.safety.receive(pad.axes, pad.buttons, pad.now, pad.frame()), "generation jump rejected");
  check(pad.tick().mode == TeleopMode::Base, "generation jump never replays Y");
  --pad.edges[kY];
  check(!pad.safety.receive(pad.axes, pad.buttons, pad.now, pad.frame()), "count rollback rejected");
  ++pad.edges[kY];
  const auto suspect = {
    "galbot_joy_v2/0/0/0/0/0/0/0/0", "galbot_joy_v2/17/0/0/0/0/0/2/16",
    "galbot_joy_v2/17/0/0/0/0/0/2/8/", "galbot_joy_v2/17/0/0/0/0/0/2",
    "galbot_joy_v2/17/0/0/0/0/0/18446744073709551616/8",
    "galbot_joy_v2/17/0/0/0/0/0/0/8",
    "galbot_joy/17/0/0", "joy", ""};
  for (const auto * frame : suspect) {
    check(!pad.safety.receive(pad.axes, pad.buttons, pad.now, frame), "bad frame refused");
    check(no_motion(pad.safety.current(pad.now)), "bad frame outputs no motion");
  }
  pad.tick();
  pad.shoulder(kLb, true);
  pad.axes[1] = 1;
  check(pad.tick().enabled, "valid frame can resume after actual neutral");
  pad.axes[4] = std::numeric_limits<float>::quiet_NaN();
  check(!pad.safety.receive(pad.axes, pad.buttons, pad.now, pad.frame()) &&
    no_motion(pad.safety.current(pad.now)), "NaN stops both channels");
  check(!pad.safety.receive({}, pad.buttons, pad.now, pad.frame()) &&
    !pad.safety.receive(pad.axes, {}, pad.now, pad.frame()), "short arrays rejected");
  GalbotTeleopSafety dry(JoyConfig{}, true);
  pad.neutral();
  check(dry.receive(pad.axes, pad.buttons, pad.now, "joy"), "known SDL frame allowed in dry-run");
  pad.buttons[kY] = 1;
  check(dry.receive(pad.axes, pad.buttons, pad.now, "") &&
    dry.current(pad.now).mode == TeleopMode::Arm, "SDL uses visible face edge");
}

}  // namespace

int main()
{
  test_modes_and_selection();
  test_base_independence();
  test_translation_and_gripper();
  test_rotation_layer();
  test_vector_speed_limits();
  test_release_timeout_and_reconnect();
  test_bad_input_and_dry_run();
  test_only_valid_source_has_header();
  std::cout << "Galbot body and arm input safety checks passed\n";
  return 0;
}
