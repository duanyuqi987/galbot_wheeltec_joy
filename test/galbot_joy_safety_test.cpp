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
using wheeltec_joy::BaseVelocity;
using wheeltec_joy::GalbotJoySafety;
using wheeltec_joy::JoyConfig;
using wheeltec_joy::SteadyClock;

// 在 Release 编译中也检查结果并保留失败场景。
void check(bool passed, const char * scenario)
{
  if (!passed) {
    std::cerr << scenario << '\n';
    std::exit(1);
  }
}

// 校验转向和前后轴的符号、限值以及停车状态。
void expected(BaseVelocity velocity, double linear, double angular, const char * scenario)
{
  check(std::abs(velocity.linear_x - linear) < 1e-9 &&
    std::abs(velocity.angular_z - angular) < 1e-9, scenario);
}

// 模拟真实手柄：左右为第一轴，前后是第二轴，LB 是第 5 项。
void sample(GalbotJoySafety & joy, SteadyClock::time_point time, int lb, float x, float z)
{
  joy.receive({z, x, 1.0f, 0.0f, 0.0f, 1.0f}, {0, 0, 0, 0, lb}, time);
}

// 验证先松键归中、比例速度、四个方向及倒车时的转向约定。
void test_motion()
{
  GalbotJoySafety joy(JoyConfig{});
  const auto now = SteadyClock::time_point{};
  sample(joy, now, 1, 1.0f, 1.0f);
  expected(joy.current(now), 0.0, 0.0, "startup requires released neutral");
  sample(joy, now, 0, 1.0f, 0.0f);
  sample(joy, now, 1, 1.0f, 0.0f);
  expected(joy.current(now), 0.0, 0.0, "released non-neutral may not unlock");
  sample(joy, now, 0, -0.1f, 0.1f);
  sample(joy, now, 1, 1.0f, 0.0f);
  expected(joy.current(now), 0.15, 0.0, "forward capped");
  sample(joy, now, 1, 0.0f, -1.0f);
  expected(joy.current(now), 0.0, -0.30, "right capped");
  sample(joy, now, 1, -1.0f, 1.0f);
  expected(joy.current(now), -0.15, 0.30, "reverse keeps left turn direction");
  sample(joy, now, 1, 0.0f, 0.5f);
  expected(joy.current(now), 0.0, 0.30 * (0.5 - 0.12) / 0.88, "proportional left");
  sample(joy, now, 0, 0.5f, 1.0f);
  expected(joy.current(now), 0.0, 0.0, "LB release stops immediately");
}

// 验证 300 ms 边界和回调早于定时器两种顺序都不会续用旧速度。
void test_timeout()
{
  GalbotJoySafety joy(JoyConfig{});
  const auto now = SteadyClock::time_point{};
  sample(joy, now, 0, 0.0f, 0.0f);
  sample(joy, now + 10ms, 1, 1.0f, 0.0f);
  expected(joy.current(now + 309ms), 0.15, 0.0, "valid before timeout");
  expected(joy.current(now + 310ms), 0.0, 0.0, "stop at timeout");
  sample(joy, now + 311ms, 1, 1.0f, 0.0f);
  expected(joy.current(now + 311ms), 0.0, 0.0, "held on reconnect cannot move");
  sample(joy, now + 312ms, 0, 0.0f, 0.0f);
  sample(joy, now + 313ms, 1, 1.0f, 0.0f);
  expected(joy.current(now + 313ms), 0.15, 0.0, "released neutral re-arms after loss");
  sample(joy, now + 613ms, 1, 1.0f, 0.0f);
  expected(joy.current(now + 613ms), 0.0, 0.0, "receive checks elapsed without timer");
}

// 每种畸形输入都必须清除使能状态，合规的持键帧也不能恢复。
void reject_bad_sample(
  const std::vector<float> & axes, const std::vector<std::int32_t> & buttons)
{
  GalbotJoySafety joy(JoyConfig{});
  const auto now = SteadyClock::time_point{};
  sample(joy, now, 0, 0.0f, 0.0f);
  sample(joy, now, 1, 1.0f, 0.0f);
  joy.receive(axes, buttons, now);
  expected(joy.current(now), 0.0, 0.0, "bad Joy stops motion");
  sample(joy, now, 1, 1.0f, 0.0f);
  expected(joy.current(now), 0.0, 0.0, "bad Joy requires new release and neutral");
}

// 错误参数必须在构造时拒绝。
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

// 独立于 ROS 运行底盘手柄保护测试。
int main()
{
  test_motion();
  test_timeout();
  reject_bad_sample({}, {0, 0, 0, 0, 1});
  reject_bad_sample({0, 1}, {1});
  reject_bad_sample({0, 1, std::numeric_limits<float>::quiet_NaN()}, {0, 0, 0, 0, 1});
  reject_bad_sample({0, 2}, {0, 0, 0, 0, 1});
  reject_bad_sample({0, 1}, {0, 0, 0, 0, 2});
  JoyConfig config;
  config.axis_linear = -1;
  reject_bad_config(config);
  config = JoyConfig{};
  config.deadzone = std::numeric_limits<double>::infinity();
  reject_bad_config(config);
  config = JoyConfig{};
  config.v_angular = 0.31;
  reject_bad_config(config);
  std::cout << "Galbot Joy safety checks passed\n";
}
