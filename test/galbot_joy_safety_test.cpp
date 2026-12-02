#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

#include "wheeltec_joy/galbot_joy_safety.hpp"

namespace
{

using namespace std::chrono_literals;
using wheeltec_joy::GalbotJoySafety;
using wheeltec_joy::JoyConfig;
using wheeltec_joy::MotionCommand;
using wheeltec_joy::SteadyClock;
const auto kStart = SteadyClock::time_point{};

// Release 编译也检查测试中的运动约束。
void check(bool passed, const char * scenario)
{
  if (!passed) {
    std::cerr << scenario << '\n';
    std::exit(1);
  }
}

// 校验四个运动分量，单位分别为 m/s、rad/s、m/s、rad/s。
void expected(
  const MotionCommand & cmd, double x, double y, double torso, double yaw, const char * scenario)
{
  check(std::abs(cmd.linear_x - x) < 1e-9 && std::abs(cmd.waist_rate - y) < 1e-9 &&
    std::abs(cmd.torso_rate - torso) < 1e-9 && std::abs(cmd.angular_z - yaw) < 1e-9,
    scenario);
}

// 模拟默认映射，两个静止扳机在数组中保留为 +1，不参与控制。
void sample(
  GalbotJoySafety & joy, int lb, int rb, float x, float y, float torso, float yaw,
  SteadyClock::time_point time = kStart, const std::string & frame = {})
{
  joy.receive({yaw, x, 1.0f, y, torso, 1.0f}, {0, 0, 0, 0, lb, rb}, time, frame);
}

// 启动时持有任一肩键都不能使能；既有前后/转向逻辑保持。
void test_startup_and_left()
{
  GalbotJoySafety joy(JoyConfig{});
  sample(joy, 1, 0, 1.0f, 0.0f, 0.0f, 0.0f);
  sample(joy, 0, 1, 0.0f, 1.0f, 1.0f, 0.0f);
  expected(joy.current(kStart), 0, 0, 0, 0, "startup needs both shoulders released");
  sample(joy, 0, 0, 0.1f, 0.0f, 0.0f, 0.1f);
  sample(joy, 1, 0, 1.0f, 0.0f, 0.0f, 0.0f);
  expected(joy.current(kStart), 0.35, 0, 0, 0, "forward");
  sample(joy, 1, 0, 0.0f, 0.0f, 0.0f, -1.0f);
  expected(joy.current(kStart), 0, 0, 0, -0.30, "right turn");
  sample(joy, 1, 0, -1.0f, 0.0f, 0.0f, 1.0f);
  expected(joy.current(kStart), -0.35, 0, 0, 0.30, "reverse preserves left yaw");
}

// RB 的左右和上下进入不同字段，单独松键均保持另一侧动作。
void test_right_and_independent_release()
{
  JoyConfig config;
  config.v_linear = 0.1;
  GalbotJoySafety joy(config);
  sample(joy, 0, 0, 0, 0, 0, 0);
  sample(joy, 1, 1, 1, 1, 1, -1);
  expected(joy.current(kStart), 0.1, 0.10, 0.01, -0.3, "both channels");
  sample(joy, 1, 0, 1, 1, 1, -1);
  expected(joy.current(kStart), 0.1, 0, 0, -0.3, "RB release only stops right");
  sample(joy, 1, 1, 1, -1, -1, -1);
  expected(joy.current(kStart), 0.1, 0, 0, -0.3, "right held before neutral stays locked");
  sample(joy, 1, 0, 1, 0, 0, -1);
  sample(joy, 0, 1, 1, -1, -1, -1);
  expected(joy.current(kStart), 0, -0.10, -0.01, 0, "LB release only stops left");
}

// 同批松键又重新按住不会通过，旧的接收器代次也不会重新使能。
void test_release_generation_and_reconnect()
{
  JoyConfig config;
  config.v_linear = 0.1;
  GalbotJoySafety joy(config);
  sample(joy, 0, 0, 0, 0, 0, 0, kStart, "galbot_joy/5/0/0");
  sample(joy, 1, 1, 1, 1, 1, -1, kStart, "galbot_joy/5/0/0");
  sample(joy, 1, 1, 1, 1, 1, -1, kStart, "galbot_joy/5/0/1");
  expected(joy.current(kStart), 0.1, 0, 0, -0.3, "skipped RB release clears only RB");
  sample(joy, 1, 0, 1, 0, 0, -1, kStart, "galbot_joy/5/0/1");
  sample(joy, 1, 1, 1, 1, 1, -1, kStart, "galbot_joy/5/1/1");
  expected(joy.current(kStart), 0, 0.10, 0.01, 0, "skipped LB release clears only LB");
  sample(joy, 1, 1, 1, 1, 1, -1, kStart, "galbot_joy/6/0/0");
  expected(joy.current(kStart), 0, 0, 0, 0, "new receiver starts locked");
  sample(joy, 0, 0, 0, 0, 0, 0, kStart, "galbot_joy/5/1/1");
  sample(joy, 1, 1, 1, 1, 1, -1, kStart, "galbot_joy/6/0/0");
  expected(joy.current(kStart), 0, 0, 0, 0, "old neutral cannot rearm");
}

// 满推前后可达硬上限，其余轴独立；半程、静止和死区均按模拟量工作。
void test_analog_limits()
{
  JoyConfig config;
  config.v_waist = 0.20;
  GalbotJoySafety joy(config);
  sample(joy, 0, 0, 0, 0, 0, 0);
  sample(joy, 1, 1, 0.0f, 0, 0, 0);
  expected(joy.current(kStart), 0, 0, 0, 0, "zero at rest with held shoulders");
  sample(joy, 1, 1, 0.12f, 0, 0, 0);
  expected(joy.current(kStart), 0, 0, 0, 0, "input at deadband");
  sample(joy, 1, 1, 0.56f, 0, 0, 0);
  check(std::abs(joy.current(kStart).linear_x - 0.175) < 1e-7, "forward halfway outside deadband");
  sample(joy, 1, 1, -0.56f, 0, 0, 0);
  check(std::abs(joy.current(kStart).linear_x + 0.175) < 1e-7, "reverse halfway outside deadband");
  sample(joy, 1, 1, 1, 1, 1, 1);
  expected(joy.current(kStart), 0.35, 0.20, 0.01, 0.30, "all axes retain independent caps");
  sample(joy, 1, 1, -1, -1, -1, -1);
  expected(joy.current(kStart), -0.35, -0.20, -0.01, -0.30, "symmetric full reverse");
}

// 300 ms 达到边界立即停车，重连须双肩松开和双杆归中。
void test_timeout()
{
  GalbotJoySafety joy(JoyConfig{});
  sample(joy, 0, 0, 0, 0, 0, 0);
  sample(joy, 1, 1, 1, 0, 1, 0, kStart + 10ms);
  expected(joy.current(kStart + 309ms), 0.35, 0, 0.01, 0, "fresh before limit");
  expected(joy.current(kStart + 310ms), 0, 0, 0, 0, "timeout stops both");
  sample(joy, 0, 1, 0, 0, 1, 0, kStart + 311ms);
  sample(joy, 1, 1, 1, 0, 1, 0, kStart + 312ms);
  expected(joy.current(kStart + 312ms), 0, 0, 0, 0, "one released is insufficient");
  sample(joy, 0, 0, 0, 0, 0, 0, kStart + 313ms);
  sample(joy, 1, 1, 1, 0, 1, 0, kStart + 314ms);
  expected(joy.current(kStart + 314ms), 0.35, 0, 0.01, 0, "fresh neutral re-arms");
  sample(joy, 1, 1, 1, 0, 1, 0, kStart + 614ms);
  expected(joy.current(kStart + 614ms), 0, 0, 0, 0, "receive also checks timeout");
}

// 任意畸形输入都关闭两组使能；后续持键不能直接恢复。
void reject_bad_sample(
  const std::vector<float> & axes, const std::vector<std::int32_t> & buttons)
{
  GalbotJoySafety joy(JoyConfig{});
  sample(joy, 0, 0, 0, 0, 0, 0);
  sample(joy, 1, 1, 1, 0, 1, 0);
  joy.receive(axes, buttons, kStart);
  expected(joy.current(kStart), 0, 0, 0, 0, "bad Joy stops both");
  sample(joy, 1, 1, 1, 0, 1, 0);
  expected(joy.current(kStart), 0, 0, 0, 0, "fault requires fresh common neutral");
}

// 错误参数必须在构造时拒绝，不启动控制节点。
void reject_bad_config(JoyConfig config)
{
  try {
    GalbotJoySafety joy(config);
    (void)joy;
  } catch (const std::invalid_argument &) {
    return;
  }
  check(false, "invalid startup config accepted");
}

}  // namespace

// 独立于 ROS 运行银河底盘及躯干速度意图的输入保护测试。
int main()
{
  test_startup_and_left();
  test_right_and_independent_release();
  test_release_generation_and_reconnect();
  test_analog_limits();
  test_timeout();
  reject_bad_sample({}, {0, 0, 0, 0, 1, 1});
  reject_bad_sample({0, 1, 1, 0, 1}, {0, 0, 0, 0, 1});
  reject_bad_sample({0, 1, 1, 0, std::numeric_limits<float>::quiet_NaN()}, {0, 0, 0, 0, 1, 1});
  reject_bad_sample({0, 1, 1, 0, 2}, {0, 0, 0, 0, 1, 1});
  reject_bad_sample({0, 1, 1, 0, 1}, {0, 0, 0, 0, 1, 2});
  JoyConfig config;
  config.axis_linear = -1;
  reject_bad_config(config);
  config = JoyConfig{};
  config.axis_torso = config.axis_waist;
  reject_bad_config(config);
  config = JoyConfig{};
  config.v_waist = 0.201;
  reject_bad_config(config);
  config = JoyConfig{};
  config.v_torso = 0.021;
  reject_bad_config(config);
  config = JoyConfig{};
  config.v_linear = 0.351;
  reject_bad_config(config);
  config = JoyConfig{};
  config.deadzone = std::numeric_limits<double>::infinity();
  reject_bad_config(config);
  std::cout << "Galbot dual-stick safety checks passed\n";
}
