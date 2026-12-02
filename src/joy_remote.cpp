// joy_remote.cpp —— 轮足人型机器人 Xbox 手柄遥控节点
//
// 功能：订阅 joy_node 的 /joy 话题，将按键/摇杆映射为共享内存 rob_ref_data_shm
//       中的 Rob_Ref_Data（296 字节），供控制层读取执行。夹爪通过
//       control_msgs/action/GripperCommand 动作控制，语音提示通过
//       preset_voice/srv/PresetVoicePlay 服务播放。
//
// 按键映射见《README_手柄按键映射说明.md》。本节点与 information_center.py
// 中的 Rob_Ref_Data 结构体严格对齐（字段顺序/类型/字节数），用 static_assert
// 锁死 296 字节，避免跨语言协议漂移。共享内存只 close 不 unlink，与控制层共存。

#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <future>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"

#include "control_msgs/action/gripper_command.hpp"
#include "preset_voice/srv/preset_voice_play.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/parameter_client.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;

// ==================== 共享内存协议（与 information_center.py 对齐）====================

// 与 information_center.py 中 ROB_REF_DATA_SHM_NAME 一致。
static const char *kShmName = "/rob_ref_data_shm";
static constexpr size_t kShmSize = 296;

// 字段顺序/类型/字节数必须与 information_center.py::Rob_Ref_Data 完全一致。
#pragma pack(push, 1)
struct RobRefData {
  int32_t code;
  float s;
  float ds;
  float phi;
  float dphi;
  float h;
  float lefthand_fp[16];
  float righthand_fp[16];
  float lefthand_world[16];
  float righthand_world[16];
  float axis_l;
  float axis_r;
  float axis_force_l;
  float axis_force_r;
};
#pragma pack(pop)

static_assert(sizeof(RobRefData) == kShmSize,
              "RobRefData 大小与 information_center.py 不一致（期望 296 字节）");

// 共享内存句柄：连接或创建 /rob_ref_data_shm，退出时只 munmap/close，不 unlink。
class ShmWriter {
 public:
  ShmWriter() {
    int fd = shm_open(kShmName, O_RDWR, 0666);
    bool created = false;
    if (fd < 0 && errno == ENOENT) {
      fd = shm_open(kShmName, O_CREAT | O_EXCL | O_RDWR, 0666);
      if (fd >= 0) {
        created = true;
      } else if (errno == EEXIST) {
        fd = shm_open(kShmName, O_RDWR, 0666);  // 并发创建时退化为连接
      }
    }
    if (fd < 0) {
      throw std::runtime_error(std::string("打开共享内存失败: ") +
                               std::strerror(errno));
    }

    struct stat st;
    if (fstat(fd, &st) != 0) {
      close(fd);
      throw std::runtime_error("fstat 共享内存失败");
    }
    if (st.st_size != 0 && static_cast<size_t>(st.st_size) != kShmSize) {
      close(fd);
      throw std::runtime_error(
          "共享内存尺寸与协议不一致：期望 296 字节，实际 " +
          std::to_string(st.st_size) + " 字节");
    }
    if (st.st_size == 0 && ftruncate(fd, kShmSize) != 0) {
      close(fd);
      throw std::runtime_error("ftruncate 共享内存失败");
    }

    void *p = mmap(nullptr, kShmSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (p == MAP_FAILED) {
      throw std::runtime_error(std::string("mmap 共享内存失败: ") +
                               std::strerror(errno));
    }
    data_ = reinterpret_cast<RobRefData *>(p);
    if (created) {
      std::memset(data_, 0, kShmSize);
    }
  }

  ~ShmWriter() {
    if (data_ != nullptr) {
      munmap(data_, kShmSize);
      data_ = nullptr;
    }
    // 注意：不调用 shm_unlink，避免销毁控制层仍在使用的段。
  }

  ShmWriter(const ShmWriter &) = delete;
  ShmWriter &operator=(const ShmWriter &) = delete;

  void write(const RobRefData &d) { *data_ = d; }

 private:
  RobRefData *data_ = nullptr;
};

// ==================== 工具函数 ====================

static double clampd(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

// 以最大步长 step 线性逼近 target（用于"平滑回零"/平滑加减速）。
static double approach(double v, double target, double step) {
  double d = target - v;
  if (d > step) return v + step;
  if (d < -step) return v - step;
  return target;
}

// 模拟量死区：|v| 小于死区视为 0。
static double deadband_axis(double v, double db) {
  return std::fabs(v) < db ? 0.0 : v;
}

// 十字键离散方向：返回 -1/0/+1。
static int dpad_dir(double v, double db) {
  if (std::fabs(v) < db) return 0;
  return v > 0.0 ? 1 : -1;
}

// 将多行文本逐行补空格到宽度 w，用于覆盖旧面板内容（不擦除后续日志）。
static std::string pad_lines(const std::string &s, int w) {
  std::istringstream iss(s);
  std::string line, out;
  while (std::getline(iss, line)) {
    if (static_cast<int>(line.size()) < w) {
      line.append(static_cast<size_t>(w - line.size()), ' ');
    }
    out += line;
    out += '\n';
  }
  return out;
}

// ==================== 节点 ====================

enum class Mode : uint8_t { BOTH = 0, LEFT = 1, RIGHT = 2 };

class JoyRemote : public rclcpp::Node {
  using Gripper = control_msgs::action::GripperCommand;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Gripper>;
  using PresetVoicePlay = preset_voice::srv::PresetVoicePlay;
  using SetParamsFuture =
      std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>>;

  enum class GripperInit : uint8_t { WAIT_SERVICES, WAIT_SPEED, DONE, FAILED };

 public:
  JoyRemote() : Node("joy_remote") {
    load_params();
    init_hand_state();
    init_panel();

    // --- 共享内存 ---
    shm_ = std::make_unique<ShmWriter>();

    // --- 订阅 /joy ---
    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
        "/joy", 10,
        [this](const sensor_msgs::msg::Joy::SharedPtr msg) { joy_cb(msg); });

    // --- 夹爪 Action / 参数客户端（仅右夹爪，左夹爪预留）---
    gripper_client_ =
        rclcpp_action::create_client<Gripper>(this, gripper_action_name_);
    gripper_param_client_ =
        rclcpp::AsyncParametersClient::make_shared(this, gripper_param_node_);
    gripper_init_timer_ =
        create_wall_timer(500ms, [this] { gripper_init_tick(); });

    // --- 语音服务客户端 ---
    voice_client_ = create_client<PresetVoicePlay>("preset_voice_play");

    // --- 控制定时器（写共享内存）---
    control_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / control_hz_),
        [this] { control_tick(); });

    // --- 显示定时器 ---
    display_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / display_hz_), [this] { render(); });

    RCLCPP_INFO(get_logger(),
                "joy_remote ready. shm=%s(%zuB) gripper=%s param_node=%s",
                kShmName, kShmSize, gripper_action_name_.c_str(),
                gripper_param_node_.c_str());
    render_banner();
  }

  ~JoyRemote() override {
    // 退出前把底盘速度归零，写一帧安全值。
    if (shm_) {
      ds_ = 0.0;
      dphi_ = 0.0;
      z_vel_ = 0.0;
      shm_->write(build_ref());
    }
    // 取消未完成的夹爪 Goal（不停平台 Server）。
    if (gripper_client_ && gripper_goal_active_) {
      if (auto gh = gripper_goal_handle_.lock()) {
        gripper_client_->async_cancel_goal(gh);
      }
    }
    // 关闭面板流（若打开了 /dev/tty）。
    if (panel_fp_ != nullptr && panel_fp_ != stdout) {
      fclose(panel_fp_);
      panel_fp_ = nullptr;
    }
  }

 private:
  // ------------------------------------------------------------------
  // 参数
  // ------------------------------------------------------------------

  template <typename T>
  T param(const std::string &name, T default_val) {
    declare_parameter<T>(name, default_val);
    return get_parameter(name).get_parameter_value().get<T>();
  }

  void load_params() {
    // 轴/键索引
    axis_linear_ = param<int>("axis_linear", 1);
    axis_angular_ = param<int>("axis_angular", 0);
    axis_arm_x_ = param<int>("axis_arm_x", 3);
    axis_arm_y_ = param<int>("axis_arm_y", 4);
    axis_dpad_x_ = param<int>("axis_dpad_x", 6);
    axis_dpad_y_ = param<int>("axis_dpad_y", 7);
    axis_trigger_rt_ = param<int>("axis_trigger_rt", 5);
    // LT 预留（左夹爪未接入，仅保留索引参数）
    axis_trigger_lt_ = param<int>("axis_trigger_lt", 2);
    button_lb_ = param<int>("button_lb", 4);
    button_rb_ = param<int>("button_rb", 5);
    button_a_ = param<int>("button_a", 0);
    button_b_ = param<int>("button_b", 1);
    button_home_ = param<int>("button_home", 8);

    // 速度系数
    v_linear_ = param<double>("v_linear", 0.3);
    v_angular_ = param<double>("v_angular", 0.5);
    arm_x_rate_ = param<double>("arm_x_rate", 0.03);
    arm_y_rate_ = param<double>("arm_y_rate", 0.03);
    arm_z_max_ = param<double>("arm_z_max", 0.03);
    arm_z_ramp_ = param<double>("arm_z_ramp", 0.06);
    width_rate_ = param<double>("width_rate", 0.03);
    ds_accel_ = param<double>("ds_accel", 0.3);
    dphi_accel_ = param<double>("dphi_accel", 0.8);
    stick_deadband_ = param<double>("stick_deadband", 0.05);
    dpad_deadband_ = param<double>("dpad_deadband", 0.5);

    // 控制码
    code1_ = param<int>("code1", 1500);
    code2_ = param<int>("code2", 2500);
    code_ = code1_;

    // 手部虚拟箱体限幅
    box_x_min_ = param<double>("box_x_min", 0.4);
    box_x_max_ = param<double>("box_x_max", 1.0);
    box_y_min_ = param<double>("box_y_min", 0.7);
    box_y_max_ = param<double>("box_y_max", 1.3);
    box_z_min_ = param<double>("box_z_min", -0.3);
    box_z_max_ = param<double>("box_z_max", 0.3);
    width_min_ = param<double>("width_min", 0.1);
    width_max_ = param<double>("width_max", 1.0);
    hand_init_x_ = param<double>("hand_init_x", 0.5);
    hand_init_y_ = param<double>("hand_init_y", 0.9);
    hand_init_z_ = param<double>("hand_init_z", 0.0);
    width_init_ = param<double>("width_init", 0.2);

    // 夹爪
    gripper_action_name_ =
        param<std::string>("gripper_action_name", "/gripper/gripper_cmd");
    gripper_param_node_ =
        param<std::string>("gripper_param_node", "/gripper/z_efg_c65_gripper");
    gripper_speed_mmps_ = param<double>("gripper_speed_mmps", 5.0);
    gripper_open_ = param<double>("gripper_open", 0.065);
    gripper_close_ = param<double>("gripper_close", 0.0);
    gripper_effort_ = param<double>("gripper_effort", 60.0);
    gripper_deadband_ = param<double>("gripper_deadband", 0.001);

    // 时序
    control_hz_ = param<double>("control_hz", 100.0);
    display_hz_ = param<double>("display_hz", 10.0);

    // 面板显示
    use_ansi_panel_ = param<bool>("use_ansi_panel", true);

    // 使能
    enabled_ = param<bool>("enable_on_start", true);
  }

  void init_hand_state() {
    left_pos_[0] = hand_init_x_;
    left_pos_[1] = hand_init_y_;
    left_pos_[2] = hand_init_z_ - width_init_ / 2.0;
    right_pos_[0] = hand_init_x_;
    right_pos_[1] = hand_init_y_;
    right_pos_[2] = hand_init_z_ + width_init_ / 2.0;
    gripper_target_ = gripper_open_;
    gripper_last_sent_ = gripper_open_;
  }

  // ------------------------------------------------------------------
  // /joy 回调
  // ------------------------------------------------------------------

  float axis(int i) const {
    if (!latest_joy_ || i < 0 || i >= static_cast<int>(latest_joy_->axes.size()))
      return 0.0f;
    return latest_joy_->axes[i];
  }

  int button(int i) const {
    if (!latest_joy_ || i < 0 ||
        i >= static_cast<int>(latest_joy_->buttons.size()))
      return 0;
    return latest_joy_->buttons[i];
  }

  void joy_cb(const sensor_msgs::msg::Joy::SharedPtr msg) {
    latest_joy_ = msg;
    handle_home(button(button_home_));
    handle_mode(button(button_lb_), button(button_rb_));
    handle_code(button(button_a_), button(button_b_));
  }

  // ------------------------------------------------------------------
  // 按键边沿处理
  // ------------------------------------------------------------------

  void handle_home(int home) {
    bool p = (home == 1);
    if (p && !prev_home_) {  // 上升沿：翻转使能
      enabled_ = !enabled_;
      play_voice(enabled_ ? "remote_01" : "remote_02");
      RCLCPP_INFO(get_logger(), "遥控%s", enabled_ ? "开启" : "关闭");
      if (!enabled_) {
        // 立即把底盘速度/臂速度归零，冻结遥控。
        ds_ = 0.0;
        dphi_ = 0.0;
        z_vel_ = 0.0;
        shm_->write(build_ref());
      }
    }
    prev_home_ = p;
  }

  // LB/RB 模式切换：单臂用"松手"判定（带 solo 保护），双手用"同时按下"判定。
  void handle_mode(int lb, int rb) {
    bool p = (lb == 1);
    bool q = (rb == 1);

    // LB
    if (p && !prev_lb_) {          // 按下
      lb_solo_ = true;
      if (q) {
        if (enabled_) set_mode(Mode::BOTH);
        rb_solo_ = false;  // RB 不再算单独按下
      }
    } else if (!p && prev_lb_) {   // 松开
      if (!q && lb_solo_) {
        if (enabled_) set_mode(Mode::LEFT);
      }
      lb_solo_ = false;
    }

    // RB
    if (q && !prev_rb_) {          // 按下
      rb_solo_ = true;
      if (p) {
        if (enabled_) set_mode(Mode::BOTH);
        lb_solo_ = false;
      }
    } else if (!q && prev_rb_) {   // 松开
      if (!p && rb_solo_) {
        if (enabled_) set_mode(Mode::RIGHT);
      }
      rb_solo_ = false;
    }

    prev_lb_ = p;
    prev_rb_ = q;
  }

  void handle_code(int a, int b) {
    bool pa = (a == 1);
    bool pb = (b == 1);
    if (enabled_) {
      if (pa && !prev_a_) {
        code_ = code1_;
        RCLCPP_INFO(get_logger(), "code -> %d", code_);
      }
      if (pb && !prev_b_) {
        code_ = code2_;
        RCLCPP_INFO(get_logger(), "code -> %d", code_);
      }
    }
    prev_a_ = pa;
    prev_b_ = pb;
  }

  void set_mode(Mode m) {
    if (m == mode_) return;
    mode_ = m;
    const char *voice = (m == Mode::BOTH)   ? "remote_05"
                        : (m == Mode::LEFT) ? "remote_03"
                                            : "remote_04";
    play_voice(voice);
    RCLCPP_INFO(get_logger(), "模式切换 -> %s", mode_label(mode_));
  }

  // ------------------------------------------------------------------
  // 控制循环（写共享内存）
  // ------------------------------------------------------------------

  void control_tick() {
    const double dt = 1.0 / control_hz_;
    dt_ = dt;

    if (enabled_ && latest_joy_) {
      // 底盘：左摇杆 Y/X -> ds/dphi（模拟量，平滑）
      double ds_target =
          deadband_axis(axis(axis_linear_), stick_deadband_) * v_linear_;
      double dphi_target =
          deadband_axis(axis(axis_angular_), stick_deadband_) * v_angular_;
      ds_ = approach(ds_, ds_target, ds_accel_ * dt);
      dphi_ = approach(dphi_, dphi_target, dphi_accel_ * dt);

      // 臂：右摇杆 X/Y -> 手 x/y 速度
      double x_vel =
          deadband_axis(axis(axis_arm_x_), stick_deadband_) * arm_x_rate_;
      double y_vel =
          deadband_axis(axis(axis_arm_y_), stick_deadband_) * arm_y_rate_;

      // 臂：十字键上下 -> 手 z 速度（渐增/松开回零）
      int z_dir = dpad_dir(axis(axis_dpad_y_), dpad_deadband_);
      if (z_dir != 0) {
        z_vel_ = approach(z_vel_, z_dir * arm_z_max_, arm_z_ramp_ * dt);
      } else {
        z_vel_ = approach(z_vel_, 0.0, arm_z_ramp_ * dt);
      }

      // 臂：十字键左右 -> 双臂开合（宽度变化，仅双手模式）
      int w_dir = dpad_dir(axis(axis_dpad_x_), dpad_deadband_);
      double width_delta = -w_dir * width_rate_ * dt;

      update_hands(x_vel, y_vel, z_vel_, width_delta);

      // 夹爪（仅右夹爪，LT 预留）
      update_gripper();
    } else {
      // 禁用态：速度平滑归零，臂/夹爪冻结。
      ds_ = approach(ds_, 0.0, ds_accel_ * dt);
      dphi_ = approach(dphi_, 0.0, dphi_accel_ * dt);
      z_vel_ = approach(z_vel_, 0.0, arm_z_ramp_ * dt);
    }

    // 积分（沿用 keyboard_remote：ds/dphi 与 s/phi 都写）
    s_ += ds_ * dt;
    phi_ += dphi_ * dt;

    shm_->write(build_ref());
  }

  void update_hands(double x_vel, double y_vel, double z_vel,
                    double width_delta) {
    bool move_left = (mode_ == Mode::BOTH || mode_ == Mode::LEFT);
    bool move_right = (mode_ == Mode::BOTH || mode_ == Mode::RIGHT);

    if (move_left) {
      left_pos_[0] = clampd(left_pos_[0] + x_vel * dt_, box_x_min_, box_x_max_);
      left_pos_[1] = clampd(left_pos_[1] + y_vel * dt_, box_y_min_, box_y_max_);
      left_pos_[2] = clampd(left_pos_[2] + z_vel * dt_, box_z_min_, box_z_max_);
    }
    if (move_right) {
      right_pos_[0] =
          clampd(right_pos_[0] + x_vel * dt_, box_x_min_, box_x_max_);
      right_pos_[1] =
          clampd(right_pos_[1] + y_vel * dt_, box_y_min_, box_y_max_);
      right_pos_[2] =
          clampd(right_pos_[2] + z_vel * dt_, box_z_min_, box_z_max_);
    }

    // 双臂开合只在双手模式下生效，左右对称变化（沿用 keyboard_remote）。
    if (mode_ == Mode::BOTH && width_delta != 0.0) {
      double cw = right_pos_[2] - left_pos_[2];
      double tw = clampd(cw + width_delta, width_min_, width_max_);
      double applied = tw - cw;
      left_pos_[2] =
          clampd(left_pos_[2] - applied / 2.0, box_z_min_, box_z_max_);
      right_pos_[2] =
          clampd(right_pos_[2] + applied / 2.0, box_z_min_, box_z_max_);
    }
  }

  // ------------------------------------------------------------------
  // 夹爪
  // ------------------------------------------------------------------

  void gripper_init_tick() {
    if (gripper_init_state_ == GripperInit::DONE ||
        gripper_init_state_ == GripperInit::FAILED)
      return;

    if (gripper_init_state_ == GripperInit::WAIT_SERVICES) {
      if (gripper_client_->action_server_is_ready() &&
          gripper_param_client_->service_is_ready()) {
        speed_future_ = gripper_param_client_->set_parameters(
            {rclcpp::Parameter("default_speed_mmps", gripper_speed_mmps_)});
        speed_deadline_ = now() + rclcpp::Duration::from_seconds(5.0);
        gripper_init_state_ = GripperInit::WAIT_SPEED;
        RCLCPP_INFO(get_logger(), "夹爪服务可用，设置速度 %.1f mm/s",
                    gripper_speed_mmps_);
      } else {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                             "等待夹爪 Action/参数服务 ...");
      }
      return;
    }

    // WAIT_SPEED
    if (speed_future_.wait_for(std::chrono::seconds(0)) ==
        std::future_status::ready) {
      bool ok = true;
      for (const auto &r : speed_future_.get()) {
        if (!r.successful) ok = false;
      }
      if (ok) {
        gripper_ready_ = true;
        gripper_init_state_ = GripperInit::DONE;
        gripper_init_timer_->cancel();
        RCLCPP_INFO(get_logger(), "夹爪速度设置成功，夹爪控制可用");
      } else {
        gripper_init_state_ = GripperInit::FAILED;
        RCLCPP_WARN(get_logger(), "夹爪速度设置被拒绝，不发送夹爪 Goal");
      }
    } else if (now() > speed_deadline_) {
      gripper_init_state_ = GripperInit::FAILED;
      RCLCPP_WARN(get_logger(), "夹爪速度设置超时，不发送夹爪 Goal");
    }
  }

  void update_gripper() {
    // 右夹爪：RT 扳机（静止 +1.0，按到底 -1.0）映射到开口。
    double rt = axis(axis_trigger_rt_);
    double t = clampd((1.0 - rt) / 2.0, 0.0, 1.0);  // 0=张开 1=闭合
    gripper_target_ = gripper_open_ - t * (gripper_open_ - gripper_close_);
    maybe_send_gripper_goal();
  }

  void maybe_send_gripper_goal() {
    if (!gripper_ready_) return;
    if (gripper_goal_active_) return;  // 同一时刻最多一个未完成 Goal
    if (std::fabs(gripper_target_ - gripper_last_sent_) < gripper_deadband_)
      return;  // 死区，避免周期重发相同目标

    Gripper::Goal goal;
    goal.command.position = gripper_target_;
    goal.command.max_effort = gripper_effort_;

    auto opts = rclcpp_action::Client<Gripper>::SendGoalOptions();
    opts.goal_response_callback = [this](GoalHandle::SharedPtr gh) {
      if (!gh) {
        RCLCPP_WARN(get_logger(), "夹爪 Goal 被拒绝");
        gripper_goal_active_ = false;
        return;
      }
      gripper_goal_handle_ = gh;
      gripper_goal_active_ = true;
    };
    opts.result_callback = [this](const GoalHandle::WrappedResult &r) {
      gripper_goal_active_ = false;
      const char *code_str = "UNKNOWN";
      switch (r.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
          code_str = "SUCCEEDED";
          break;
        case rclcpp_action::ResultCode::ABORTED:
          code_str = "ABORTED";
          break;
        case rclcpp_action::ResultCode::CANCELED:
          code_str = "CANCELED";
          break;
        default:
          break;
      }
      RCLCPP_INFO(get_logger(), "夹爪 Goal 结束: %s", code_str);
    };

    gripper_last_sent_ = gripper_target_;
    gripper_client_->async_send_goal(goal, opts);
  }

  // ------------------------------------------------------------------
  // 语音
  // ------------------------------------------------------------------

  void play_voice(const std::string &name) {
    if (!voice_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "语音服务 /preset_voice_play 不可用");
      return;
    }
    auto req = std::make_shared<PresetVoicePlay::Request>();
    req->voice_name = name;
    req->interrupt = true;
    voice_client_->async_send_request(
        req, [this](rclcpp::Client<PresetVoicePlay>::SharedFuture fut) {
          auto resp = fut.get();
          if (!resp->success) {
            RCLCPP_WARN(get_logger(), "语音播放失败: %s", resp->message.c_str());
          }
        });
  }

  // ------------------------------------------------------------------
  // 共享内存组帧
  // ------------------------------------------------------------------

  static void fill_hand_matrix(float m[16], const double pos[3], bool left) {
    std::memset(m, 0, sizeof(float) * 16);
    m[0] = left ? 1.0f : -1.0f;
    m[5] = 1.0f;
    m[10] = left ? 1.0f : -1.0f;
    m[15] = 1.0f;
    m[3] = static_cast<float>(pos[0]);
    m[7] = static_cast<float>(pos[1]);
    m[11] = static_cast<float>(pos[2]);
  }

  RobRefData build_ref() const {
    RobRefData d{};
    d.code = code_;
    d.s = static_cast<float>(s_);
    d.ds = static_cast<float>(ds_);
    d.phi = static_cast<float>(phi_);
    d.dphi = static_cast<float>(dphi_);
    d.h = 0.0f;
    fill_hand_matrix(d.lefthand_fp, left_pos_, true);
    fill_hand_matrix(d.righthand_fp, right_pos_, false);
    std::memcpy(d.lefthand_world, d.lefthand_fp, sizeof(d.lefthand_fp));
    std::memcpy(d.righthand_world, d.righthand_fp, sizeof(d.righthand_fp));
    d.axis_l = 0.0f;
    d.axis_r = 0.0f;
    d.axis_force_l = 0.0f;
    d.axis_force_r = 0.0f;
    return d;
  }

  // ------------------------------------------------------------------
  // 终端显示
  // ------------------------------------------------------------------

  static const char *mode_label(Mode m) {
    switch (m) {
      case Mode::LEFT:
        return "LEFT / 仅左手";
      case Mode::RIGHT:
        return "RIGHT / 仅右手";
      case Mode::BOTH:
      default:
        return "BOTH / 双手同步";
    }
  }

  void render_banner() {
    RCLCPP_INFO(get_logger(), "enable=%s mode=%s code=%d", enabled_ ? "ON" : "OFF",
                mode_label(mode_), code_);
  }

  void render() {
    if (panel_fp_ != nullptr) {
      render_panel_ansi();
    } else {
      // 无可用终端：降级为低频日志，避免控制字符污染日志。
      RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "enable=%s mode=%s code=%d s=%.3f ds=%.3f phi=%.3f dphi=%.3f "
          "L(%.3f,%.3f,%.3f) R(%.3f,%.3f,%.3f) gripper=%.3f",
          enabled_ ? "ON" : "OFF", mode_label(mode_), code_, s_, ds_, phi_,
          dphi_, left_pos_[0], left_pos_[1], left_pos_[2], right_pos_[0],
          right_pos_[1], right_pos_[2], gripper_target_);
    }
  }

  void init_panel() {
    panel_fp_ = nullptr;
    if (!use_ansi_panel_) return;
    if (isatty(STDOUT_FILENO)) {
      panel_fp_ = stdout;  // 直接 ros2 run：stdout 就是终端
    } else {
      // ros2 launch 会用管道重定向 stdout；改往控制终端 /dev/tty 写面板。
      FILE *tty = fopen("/dev/tty", "w");
      if (tty != nullptr) {
        panel_fp_ = tty;
      } else {
        RCLCPP_WARN(get_logger(), "无可用终端，面板降级为日志输出");
      }
    }
  }

  void render_panel_ansi() {
    struct winsize ws;
    int w = 80;
    if (ioctl(fileno(panel_fp_), TIOCGWINSZ, &ws) == 0 && ws.ws_col > 0) {
      w = ws.ws_col;
    }
    std::string sep(static_cast<size_t>(std::max(60, std::min(120, w - 2))),
                    '=');

    std::ostringstream os;
    os << sep << "\n";
    os << " Wheel-Leg Humanoid Xbox Remote\n";
    os << sep << "\n";
    os << " Enable : " << (enabled_ ? "ON " : "OFF")
       << "    Mode : " << mode_label(mode_) << "\n";
    os << " code   : " << code_ << "\n";
    os << std::fixed << std::setprecision(4);
    os << " s / ds : " << std::setw(10) << s_ << " / " << std::setw(10) << ds_
       << "\n";
    os << " phi/dphi: " << std::setw(9) << phi_ << " / " << std::setw(9) << dphi_
       << "\n";
    os << " Left  hand : x=" << std::setw(8) << left_pos_[0]
       << " y=" << std::setw(8) << left_pos_[1] << " z=" << std::setw(8)
       << left_pos_[2] << "\n";
    os << " Right hand : x=" << std::setw(8) << right_pos_[0]
       << " y=" << std::setw(8) << right_pos_[1] << " z=" << std::setw(8)
       << right_pos_[2] << "\n";
    double mid = (gripper_open_ + gripper_close_) / 2.0;
    os << " Right gripper : target=" << gripper_target_ << " m ("
       << (gripper_target_ < mid ? "闭合" : "张开")
       << (gripper_goal_active_ ? ", 运动中" : "") << ")\n";
    os << sep;

    // 逐行补空格覆盖旧内容，不用 \x1b[0J（那会擦掉 ros2 launch 的日志）。
    std::string out = "\x1b[H";  // 光标归位，原地覆盖
    out += pad_lines(os.str(), w);
    fputs(out.c_str(), panel_fp_);
    fflush(panel_fp_);
  }

  // ------------------------------------------------------------------
  // 状态
  // ------------------------------------------------------------------

  std::unique_ptr<ShmWriter> shm_;
  FILE *panel_fp_ = nullptr;  // 面板输出流（stdout 或 /dev/tty）
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr display_timer_;
  rclcpp::TimerBase::SharedPtr gripper_init_timer_;
  sensor_msgs::msg::Joy::SharedPtr latest_joy_;

  rclcpp_action::Client<Gripper>::SharedPtr gripper_client_;
  rclcpp::AsyncParametersClient::SharedPtr gripper_param_client_;
  rclcpp::Client<PresetVoicePlay>::SharedPtr voice_client_;

  // 遥控状态
  bool enabled_ = true;
  Mode mode_ = Mode::BOTH;
  int code_ = 1500;
  double s_ = 0.0, ds_ = 0.0, phi_ = 0.0, dphi_ = 0.0, z_vel_ = 0.0;
  double left_pos_[3] = {0, 0, 0};
  double right_pos_[3] = {0, 0, 0};
  double dt_ = 0.01;

  // 按键边沿状态
  bool prev_home_ = false, prev_lb_ = false, prev_rb_ = false;
  bool prev_a_ = false, prev_b_ = false;
  bool lb_solo_ = false, rb_solo_ = false;

  // 夹爪状态
  double gripper_target_ = 0.065;
  double gripper_last_sent_ = 0.065;
  bool gripper_ready_ = false;
  bool gripper_goal_active_ = false;
  std::weak_ptr<GoalHandle> gripper_goal_handle_;
  GripperInit gripper_init_state_ = GripperInit::WAIT_SERVICES;
  SetParamsFuture speed_future_;
  rclcpp::Time speed_deadline_;

  // 参数（载入后只读）
  int axis_linear_, axis_angular_, axis_arm_x_, axis_arm_y_;
  int axis_dpad_x_, axis_dpad_y_, axis_trigger_rt_, axis_trigger_lt_;
  int button_lb_, button_rb_, button_a_, button_b_, button_home_;
  double v_linear_, v_angular_, arm_x_rate_, arm_y_rate_;
  double arm_z_max_, arm_z_ramp_, width_rate_, ds_accel_, dphi_accel_;
  double stick_deadband_, dpad_deadband_;
  int code1_, code2_;
  double box_x_min_, box_x_max_, box_y_min_, box_y_max_;
  double box_z_min_, box_z_max_, width_min_, width_max_;
  double hand_init_x_, hand_init_y_, hand_init_z_, width_init_;
  std::string gripper_action_name_, gripper_param_node_;
  double gripper_speed_mmps_, gripper_open_, gripper_close_;
  double gripper_effort_, gripper_deadband_;
  double control_hz_, display_hz_;
  bool use_ansi_panel_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<JoyRemote>();
    rclcpp::spin(node);
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("joy_remote"), "启动失败: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
