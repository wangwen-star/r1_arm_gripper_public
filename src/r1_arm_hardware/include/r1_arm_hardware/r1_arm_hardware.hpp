#pragma once
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/service.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/jntarray.hpp>
#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include "arm_motor_bus.h"

namespace r1_arm_hardware
{

// 内走线版本:7 个臂关节 + 1 个夹爪电机(SDK joint 7,单位 m)
constexpr int kArmJointCount = 8;
constexpr int kArmGravityJointCount = 7;   // KDL 重力链只含 7 个臂关节
constexpr int kGripperJointIndex = 7;      // info_.joints 的最后一个关节

/**
 * R1-7a 机械臂 ros2_control 硬件插件(SystemInterface)。
 *
 * 总线(ArmMotorBus)内部已完成标定,所有 q/dq/tau 均为 URDF 坐标系,
 * 插件不再做任何 dir/scale 换算。
 *
 * 状态机(在 write() 内异步推进,on_activate 只置位不阻塞):
 *   IDLE → PROBE(零力矩 FOC 探测反馈 + 捕获位姿合理性校验,越界/NaN 拒绝使能)
 *        → ENABLE(FOC 保持,增益渐进爬升 + 目标步进限幅 + 漂移保护,防猛拉)
 *        → READY(转发 joint_trajectory_controller 指令,带四重保护)
 *   任一相位超时/故障 → FAULT(持续发 mode=0 停止包,等待清障或人工干预)
 *
 * 串口独占防护:打开前扫 /proc 检测其他进程占用(拒绝打开),打开后持守卫 fd
 * 设 TIOCEXCL(其他进程无法再打开本端口)——杜绝双程序争抢串口的事故场景。
 */
class R1ArmHardware : public hardware_interface::SystemInterface
{
public:
  R1ArmHardware();
  ~R1ArmHardware() override;

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  enum class ArmPhase { IDLE, PROBE, ENABLE, READY, FAULT };

  // 发包辅助(与 SDK test_arm_lowlevel 的 sendStop/sendZeroTorque/sendFocPosition 一致)
  void sendStopCmds();
  void sendZeroTorqueCmds();
  // q 为总线系(模板标定后、补偿前)目标位姿;kp/kd 为本次发包用的增益;
  // tau 为关节力矩前馈(URDF 系,Nm),step() 内部按标定 dir*scale 换算回电机系
  void sendFocHold(const std::array<float, kArmJointCount> & q, float kp, float kd,
                   float gripper_kp, float gripper_kd,
                   const std::array<float, kArmJointCount> & tau);
  void enterFault(const std::string & reason);

  // ---- 重力补偿(URDF + KDL 逆动力学) ----
  // SDK/电机固件只执行 tau + kp*(q_des-q) + kd*(dq_des-dq) 的 FOC 控制,
  // 没有任何重力模型;重力前馈必须由上位机用 URDF 动力学模型算出 G(q) 下发。
  // 模型从 info_.original_xml(controller_manager 传入的完整 URDF)建立,
  // 链为 gravity_base_link -> gravity_tip_link,关节按 info_.joints 名称映射。
  bool setupGravityModel();
  // q 为 URDF 系实测关节角(补偿后);tau 输出 URDF 系前馈力矩(已按
  // gravity_comp_scale 缩放、按 gravity_tau_limit 限幅)。模型不可用时返回 false。
  bool computeGravityTau(const std::array<double, kArmJointCount> & q,
                         std::array<float, kArmJointCount> & tau);
  // 前馈力矩斜率限幅(每 tick 最多变化 gravity_tau_slew_ Nm),防止读数
  // 跳变被确认后 G(q) 阶跃下发;ENABLE/READY 下发的 tau 都要过这一层。
  void limitGravityTauSlew(std::array<float, kArmJointCount> & tau);

  // ---- 串口独占防护(2026-10-28 撞限位事故的直接教训:两个程序争用同一串口,
  //      数据打架 → PROBE 读到脏位姿 → ENABLE 按错误目标猛拉) ----
  // 扫描 /proc 找当前正打开本端口的其他进程(按设备号匹配,兼容符号链接别名);
  // 返回占用者 pid,未占用返回 -1,端口设备文件不存在返回 0
  pid_t findPortOwner() const;
  std::string readProcComm(pid_t pid) const;
  // 总线打开成功后调用:开守卫 fd 并设 TIOCEXCL,此后其他进程 open() 本端口一律 EBUSY
  bool lockPortExclusive();
  void unlockPortExclusive();

  // 参数读取(带默认值回退)
  std::string getParamStr(const std::string & name, const std::string & def) const;
  double getParamDouble(const std::string & name, double def) const;
  int getParamInt(const std::string & name, int def) const;
  bool getParamBool(const std::string & name, bool def) const;

  hardware_interface::HardwareInfo info_;
  std::vector<double> hw_joint_commands_;
  std::vector<double> hw_joint_states_;
  std::vector<double> hw_joint_states_vel_;

  std::unique_ptr<ArmMotorBus> motor_bus_;
  std::array<ArmJointCmd, kArmJointCount> cached_cmds_;

  // ---- 参数 ----
  std::string port_ = "/dev/ttyUSB0";
  int baud_ = 6000000;
  std::string calib_path_;
  double kp_ = 60.0;
  double kd_ = 0.5;
  double max_lead_ = 0.15;   // 每 tick 命令超前上限 (rad)
  // ---- 夹爪(SDK joint 7,单位 m,M4010)独立参数 ----
  double gripper_kp_ = 5.0;
  double gripper_kd_ = 0.05;
  double gripper_max_lead_ = 0.002;        // m/tick
  double gripper_enable_max_step_ = 0.001; // m/tick
  double gripper_drift_max_ = 0.01;        // m
  double gripper_sanity_margin_ = 0.002;   // m
  double gripper_jump_max_ = 0.005;        // m/tick
  int probe_timeout_ms_ = 3000;
  int enable_timeout_ms_ = 1000;   // 增益爬升完成后的附加宽限时长
  int stop_stream_ms_ = 500; // 停机前 mode-0 连续发包时长
  int auto_clear_attempts_ = 0;  // 0 = 不自动清障(安全优先)
  // ---- ENABLE 温和化参数(事故后新增:防脏数据/错误位姿猛拉) ----
  int enable_ramp_ms_ = 2000;            // 增益从起点爬升到设定值的时长
  double enable_ramp_start_frac_ = 0.3;  // 爬升起点占 kp/kd 的比例(0.3:kp=60 时起步 18,重力下垂 <0.15 rad)
  double enable_max_step_ = 0.01;        // 保持目标每 tick 向实测逼近的最大步长 (rad)
  double enable_drift_max_ = 0.5;        // ENABLE 期间实测偏离捕获位姿的上限 (rad,kp>0 生效;容忍爬升期重力下垂)
  double pose_sanity_margin_ = 0.05;     // PROBE 捕获位姿允许超出 URDF 限位的余量 (rad)
  int port_guard_fd_ = -1;               // 串口独占守卫 fd(TIOCEXCL)
  // ---- 读数跳变过滤(2026-11-26 J1 多圈编码器偶发复位事件后新增) ----
  double read_jump_max_ = 1.0;   // 单 tick 读数跳变上限 (rad;100Hz 下 1.0≈100 rad/s,远超物理极限)
  double read_dq_max_ = 100.0;   // dq 绝对值上限 (rad/s;臂最大 37.7)
  int jump_confirm_ticks_ = 3;   // 连续 N 次一致才接受跳变读数(多圈复位后恢复的真实位置)
  std::array<double, kArmJointCount> jump_candidate_{};  // 跳变候选值(NaN=无候选)
  std::array<int, kArmJointCount> jump_streak_{};        // 候选连续一致计数
  std::array<double, kArmJointCount> limit_lower_;
  std::array<double, kArmJointCount> limit_upper_;
  // 读数补偿:q_out = comp_dir * q_bus + comp_offset(本台臂编码器零点与
  // 出厂模板标定不一致时的补偿;官方给出对接方式后可归零,不动官方标定文件)
  std::array<double, kArmJointCount> comp_dir_;
  std::array<double, kArmJointCount> comp_offset_;

  // ---- 重力补偿参数与模型 ----
  bool gravity_comp_enable_ = false;   // false = 只监视(G(q) 与 tau_est 对比日志)
  double gravity_comp_scale_ = 1.0;    // 前馈缩放(1.0 = 全补偿;调试可 0.5~1.0)
  double gravity_tau_limit_ = 15.0;    // 每关节前馈力矩限幅 (Nm;本臂实测 G 最大约 8.3)
  double gravity_tau_slew_ = 1.0;      // 前馈每 tick 最大变化量 (Nm @100Hz = 100 Nm/s)
  std::array<float, kArmJointCount> gravity_tau_prev_{};  // 上一 tick 实际下发的 tau
  std::string gravity_base_link_ = "base_link";
  std::string gravity_tip_link_ = "Link7";
  bool gravity_model_ready_ = false;
  KDL::Chain gravity_chain_;
  std::unique_ptr<KDL::ChainDynParam> gravity_dyn_;
  KDL::JntArray gravity_q_;
  KDL::JntArray gravity_tau_;
  // info_.joints 下标 -> KDL 链内关节序号(链关节顺序与 info_.joints 不一定相同)
  std::array<int, kArmJointCount> kdl_index_of_joint_{};

  // ---- 状态机 ----
  std::atomic<ArmPhase> phase_{ArmPhase::IDLE};
  std::atomic<bool> clear_requested_{false};
  std::chrono::steady_clock::time_point phase_start_;
  std::chrono::steady_clock::time_point last_open_attempt_{};  // 串口重试节流
  std::array<float, kArmJointCount> q0_{};                 // ENABLE 起始位姿(实测,补偿后 URDF 系)
  std::array<double, kArmJointCount> last_sent_cmd_;       // 超前限幅基准
  std::array<double, kArmJointCount> last_seen_cmd_;       // 陈旧命令判据
  std::array<uint32_t, kArmJointCount> last_error_code_{}; // 错误码去重
  bool commands_validated_ = false;
  std::chrono::steady_clock::time_point last_fault_log_tp_{};  // FAULT 日志节流
  int auto_clear_count_ = 0;

  // ---- clear_faults 服务(独立线程,只写原子标志) ----
  rclcpp::Node::SharedPtr service_node_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_service_;
  rclcpp::executors::SingleThreadedExecutor service_executor_;
  std::thread service_thread_;
  std::atomic<bool> service_running_{false};
};
} // namespace r1_arm_hardware
