// ros2_control のハードウェアプラグイン（ROS 2 Humble）。
// 関節 3 本（j_x, j_y, j_z）に、指令インタフェース position と effort を出す。
//   position … 出力ボウルの姿勢。R = Rx(j_x)·Ry(j_y)·Rz(j_z) の角度 [rad]。内部の PD 制御でトルクにする
//   effort   … 出力トルクのベース座標 x・y・z 成分 [N·m]。そのまま電流配分へ
// 3 本の関節は同じ種類のインタフェースでそろえて使う（コントローラの切り替えで選ぶ）。
#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "p190h1_hardware/core/driver.hpp"
#include "p190h1_hardware/core/linux_io.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace p190h1_hardware
{

class P190H1System : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(P190H1System)

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  enum class Mode { kNone, kPosition, kEffort };

  std::string param(const std::string & key, const std::string & def = "") const;
  double paramD(const std::string & key, double def) const;
  p190h1::Vec3 paramV3(const std::string & key, const p190h1::Vec3 & def) const;
  void holdCurrentPose();
  // 切り替え後の各関節のモードを求める。3 本がそろっていれば true
  bool computeNewMode(
    const std::vector<std::string> & start, const std::vector<std::string> & stop,
    std::array<Mode, 3> & claimed) const;

  std::unique_ptr<p190h1::Driver> driver_;
  std::shared_ptr<p190h1::Bus> bus_;
  p190h1::PdGains gains_;
  bool mock_{false};

  p190h1::GpioLine gpio_heartbeat_, gpio_sync_, gpio_drv_en_, gpio_nfault_;
  bool heartbeat_level_{false};

  Mode mode_{Mode::kNone};
  std::array<Mode, 3> claimed_{{Mode::kNone, Mode::kNone, Mode::kNone}};
  std::array<double, 3> pos_{}, vel_{}, eff_{};
  std::array<double, 3> cmd_pos_{}, cmd_eff_{};
  std::array<double, 3> pos_min_{}, pos_max_{};

  rclcpp::Clock steady_{RCL_STEADY_TIME};
};

}  // namespace p190h1_hardware
