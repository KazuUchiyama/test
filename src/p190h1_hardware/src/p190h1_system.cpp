#include "p190h1_hardware/p190h1_system.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "p190h1_hardware/core/mock.hpp"
#include "rclcpp/logging.hpp"

namespace p190h1_hardware
{
namespace
{
const rclcpp::Logger kLog = rclcpp::get_logger("P190H1System");
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using p190h1::Mat3;
using p190h1::Vec3;

std::vector<std::string> split(const std::string & s)
{
  std::istringstream ss(s);
  std::vector<std::string> out;
  std::string t;
  while (ss >> t) {
    out.push_back(t);
  }
  return out;
}
}  // namespace

std::string P190H1System::param(const std::string & key, const std::string & def) const
{
  const auto it = info_.hardware_parameters.find(key);
  return it == info_.hardware_parameters.end() ? def : it->second;
}

double P190H1System::paramD(const std::string & key, double def) const
{
  const auto s = param(key);
  return s.empty() ? def : std::stod(s);
}

Vec3 P190H1System::paramV3(const std::string & key, const Vec3 & def) const
{
  const auto v = split(param(key));
  if (v.empty()) {
    return def;
  }
  if (v.size() == 1) {
    return Vec3::Constant(std::stod(v[0]));
  }
  if (v.size() != 3) {
    throw std::invalid_argument(key + " は数値 1 つか 3 つ");
  }
  return Vec3(std::stod(v[0]), std::stod(v[1]), std::stod(v[2]));
}

CallbackReturn P190H1System::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  if (info_.joints.size() != 3) {
    RCLCPP_FATAL(kLog, "関節は 3 本（x, y, z の順）で定義すること。現在 %zu 本", info_.joints.size());
    return CallbackReturn::ERROR;
  }
  for (std::size_t j = 0; j < 3; ++j) {
    const auto & joint = info_.joints[j];
    pos_min_[j] = -M_PI;
    pos_max_[j] = M_PI;
    bool has_pos = false, has_eff = false;
    for (const auto & ci : joint.command_interfaces) {
      if (ci.name == hardware_interface::HW_IF_POSITION) {
        has_pos = true;
        if (!ci.min.empty()) {pos_min_[j] = std::stod(ci.min);}
        if (!ci.max.empty()) {pos_max_[j] = std::stod(ci.max);}
      } else if (ci.name == hardware_interface::HW_IF_EFFORT) {
        has_eff = true;
      } else {
        RCLCPP_FATAL(kLog, "関節 %s の指令インタフェース %s には対応していない", joint.name.c_str(), ci.name.c_str());
        return CallbackReturn::ERROR;
      }
    }
    if (!has_pos || !has_eff) {
      RCLCPP_FATAL(kLog, "関節 %s には position と effort の両方の指令インタフェースが必要", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn P190H1System::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    mock_ = param("mock", "false") == "true";
    p190h1::DriverConfig cfg;
    cfg.i_max = paramD("i_max", cfg.i_max);
    cfg.tau_max = paramD("tau_max", cfg.tau_max);
    cfg.velocity_cutoff_hz = paramD("velocity_cutoff_hz", cfg.velocity_cutoff_hz);
    cfg.max_comm_errors = static_cast<int>(paramD("max_comm_errors", cfg.max_comm_errors));
    cfg.max_pose_rms = paramD("max_pose_rms", cfg.max_pose_rms);
    const auto hin = param("hall_in_map", "placeholder");
    if (!hin.empty() && hin != "placeholder") {
      cfg.map.hall_in = p190h1::ChannelMap::parseHallList(hin);
      cfg.map.hall_out = p190h1::ChannelMap::parseHallList(param("hall_out_map"));
      cfg.map.hall_map_is_placeholder = false;
    }
    gains_.kp = paramV3("kp", gains_.kp);
    gains_.kd = paramV3("kd", gains_.kd);
    const int gn_iters = static_cast<int>(paramD("gn_iterations", 3));

    p190h1::TorqueModel torque;
    p190h1::PoseEstimator est_in, est_out;
    if (mock_) {
      const auto sm = p190h1::makeSyntheticModels(static_cast<unsigned>(paramD("mock_seed", 11)));
      torque = sm.torque;
      est_in = p190h1::PoseEstimator(sm.hall_in, gn_iters, 1e-9);
      est_out = p190h1::PoseEstimator(sm.hall_out, gn_iters, 1e-9);
      p190h1::PlantParams pp;
      pp.inertia = paramD("mock_inertia", pp.inertia);
      pp.damping = paramD("mock_damping", pp.damping);
      bus_ = std::make_shared<p190h1::MockPlant>(sm, cfg.map, pp, cfg.hall_lsb);
      RCLCPP_WARN(kLog, "模擬モード（mock=true）：実機には接続しない。モデルは合成した仮のもの");
    } else {
      if (param("torque_model", "flux") == "constant") {
        torque = p190h1::TorqueModel::fromConstant(p190h1::TorqueModel::loadMatrix(param("k_matrix_file")));
      } else {
        const auto g = split(param("gear_matrix", "3 0 0 0 3 0 0 0 3"));
        if (g.size() != 9) {
          throw std::invalid_argument("gear_matrix は 9 個の数値（行優先）");
        }
        Mat3 G;
        for (int i = 0; i < 9; ++i) {
          G(i / 3, i % 3) = std::stod(g[static_cast<std::size_t>(i)]);
        }
        const auto dir = param("flux_direct_model");
        torque = p190h1::TorqueModel::fromFlux(
          p190h1::SO3PolyModel::load(param("flux_in_model")),
          (dir.empty() || dir == "none") ? p190h1::SO3PolyModel() : p190h1::SO3PolyModel::load(dir), G);
      }
      est_in = p190h1::PoseEstimator(p190h1::SO3PolyModel::load(param("hall_in_model")), gn_iters, 1e-9);
      est_out = p190h1::PoseEstimator(p190h1::SO3PolyModel::load(param("hall_out_model")), gn_iters, 1e-9);
      const auto devs = split(param("spi_devices", "/dev/spidev0.0 /dev/spidev0.1 /dev/spidev1.0 /dev/spidev1.1"));
      bus_ = std::make_shared<p190h1::SpidevBus>(devs, static_cast<unsigned>(paramD("spi_speed_hz", 10e6)));

      const auto chip = param("gpio_chip", "/dev/gpiochip0");
      gpio_heartbeat_ = p190h1::GpioLine(chip, static_cast<int>(paramD("gpio_heartbeat", -1)), true, false, "p190h1_hb");
      gpio_sync_ = p190h1::GpioLine(chip, static_cast<int>(paramD("gpio_sync", -1)), true, false, "p190h1_sync");
      gpio_drv_en_ = p190h1::GpioLine(chip, static_cast<int>(paramD("gpio_drv_en", -1)), true, false, "p190h1_en");
      gpio_nfault_ = p190h1::GpioLine(chip, static_cast<int>(paramD("gpio_nfault", -1)), false, false, "p190h1_nf");
      if (!gpio_heartbeat_.valid()) {
        RCLCPP_WARN(kLog, "gpio_heartbeat が未設定。IFB のウォッチドッグが切れるので、K2 が入らず運転できない");
      }
    }
    if (cfg.map.hall_map_is_placeholder) {
      RCLCPP_WARN(kLog, "ホール素子の割付が仮のまま（hall_in_map / hall_out_map を設定すること）");
    }

    driver_ = std::make_unique<p190h1::Driver>(cfg, torque, est_in, est_out, bus_);
    driver_->reset(Mat3::Identity(), Mat3::Identity());
    if (!driver_->initializePose()) {
      RCLCPP_ERROR(kLog, "基板と通信できないので、初期姿勢を求められない");
      return CallbackReturn::ERROR;
    }
    const auto & st = driver_->state();
    RCLCPP_INFO(kLog, "初期姿勢を推定した（残差 出力 %.2e V、入力 %.2e V）", st.rms_out, st.rms_in);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(kLog, "設定に失敗: %s", e.what());
    return CallbackReturn::ERROR;
  }
  holdCurrentPose();
  return CallbackReturn::SUCCESS;
}

CallbackReturn P190H1System::on_cleanup(const rclcpp_lifecycle::State &)
{
  driver_.reset();
  bus_.reset();
  gpio_heartbeat_ = p190h1::GpioLine();
  gpio_sync_ = p190h1::GpioLine();
  gpio_drv_en_ = p190h1::GpioLine();
  gpio_nfault_ = p190h1::GpioLine();
  return CallbackReturn::SUCCESS;
}

void P190H1System::holdCurrentPose()
{
  const Vec3 q = p190h1::rToEulerXYZ(driver_->state().R_out);
  for (int j = 0; j < 3; ++j) {
    pos_[static_cast<std::size_t>(j)] = q[j];
    cmd_pos_[static_cast<std::size_t>(j)] = q[j];
    cmd_eff_[static_cast<std::size_t>(j)] = 0.0;
  }
}

CallbackReturn P190H1System::on_activate(const rclcpp_lifecycle::State &)
{
  holdCurrentPose();
  driver_->requestClearFault();
  driver_->setEnable(true);
  gpio_drv_en_.set(true);
  RCLCPP_INFO(kLog, "駆動を有効にした（コントローラを選ぶまでは電流 0）");
  return CallbackReturn::SUCCESS;
}

CallbackReturn P190H1System::on_deactivate(const rclcpp_lifecycle::State &)
{
  mode_ = Mode::kNone;
  driver_->commandZero();
  driver_->setEnable(false);
  driver_->exchange(0.0);  // 電流 0・PWM 停止の指令を送る
  gpio_drv_en_.set(false);
  RCLCPP_INFO(kLog, "駆動を止めた");
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> P190H1System::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> s;
  for (std::size_t j = 0; j < 3; ++j) {
    const auto & n = info_.joints[j].name;
    s.emplace_back(n, hardware_interface::HW_IF_POSITION, &pos_[j]);
    s.emplace_back(n, hardware_interface::HW_IF_VELOCITY, &vel_[j]);
    s.emplace_back(n, hardware_interface::HW_IF_EFFORT, &eff_[j]);
  }
  return s;
}

std::vector<hardware_interface::CommandInterface> P190H1System::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> c;
  for (std::size_t j = 0; j < 3; ++j) {
    const auto & n = info_.joints[j].name;
    c.emplace_back(n, hardware_interface::HW_IF_POSITION, &cmd_pos_[j]);
    c.emplace_back(n, hardware_interface::HW_IF_EFFORT, &cmd_eff_[j]);
  }
  return c;
}

bool P190H1System::computeNewMode(
  const std::vector<std::string> & start, const std::vector<std::string> & stop,
  std::array<Mode, 3> & claimed) const
{
  claimed = claimed_;
  auto apply = [&](const std::string & key, bool starting) {
      for (std::size_t j = 0; j < 3; ++j) {
        const auto & n = info_.joints[j].name;
        if (key == n + "/" + hardware_interface::HW_IF_POSITION) {
          claimed[j] = starting ? Mode::kPosition : Mode::kNone;
        } else if (key == n + "/" + hardware_interface::HW_IF_EFFORT) {
          claimed[j] = starting ? Mode::kEffort : Mode::kNone;
        }
      }
    };
  for (const auto & k : stop) {
    apply(k, false);
  }
  for (const auto & k : start) {
    apply(k, true);
  }
  return claimed[0] == claimed[1] && claimed[1] == claimed[2];
}

return_type P190H1System::prepare_command_mode_switch(
  const std::vector<std::string> & start, const std::vector<std::string> & stop)
{
  std::array<Mode, 3> claimed;
  if (!computeNewMode(start, stop, claimed)) {
    RCLCPP_ERROR(kLog, "3 本の関節は同じ種類（position か effort）で同時に切り替えること");
    return return_type::ERROR;
  }
  return return_type::OK;
}

return_type P190H1System::perform_command_mode_switch(
  const std::vector<std::string> & start, const std::vector<std::string> & stop)
{
  std::array<Mode, 3> claimed;
  if (!computeNewMode(start, stop, claimed)) {
    return return_type::ERROR;
  }
  claimed_ = claimed;
  holdCurrentPose();  // 切り替えの瞬間に飛ばないよう、今の姿勢を保持してから始める
  mode_ = claimed[0];
  RCLCPP_INFO(kLog, "指令モード: %s",
    mode_ == Mode::kPosition ? "角度（position）" : mode_ == Mode::kEffort ? "トルク（effort）" : "なし");
  return return_type::OK;
}

return_type P190H1System::read(const rclcpp::Time &, const rclcpp::Duration & period)
{
  heartbeat_level_ = !heartbeat_level_;
  gpio_heartbeat_.set(heartbeat_level_);
  gpio_sync_.set(true);
  const bool ok = driver_->exchange(period.seconds());
  gpio_sync_.set(false);

  if (driver_->faulted()) {
    RCLCPP_ERROR(kLog, "異常停止: %s", driver_->fault().c_str());
    driver_->commandZero();
    return return_type::ERROR;
  }
  if (gpio_nfault_.valid() && !gpio_nfault_.get()) {
    RCLCPP_ERROR(kLog, "IFB の nFAULT が出ている");
    driver_->commandZero();
    return return_type::ERROR;
  }
  if (!ok) {
    RCLCPP_WARN_THROTTLE(kLog, steady_, 1000, "SPI 通信の取りこぼし（前回値で継続）");
  }
  if (driver_->stoOff()) {
    RCLCPP_WARN_THROTTLE(kLog, steady_, 2000, "STO が切れている（非常停止・冷却・ウォッチドッグを確認）");
  }

  const auto & st = driver_->state();
  const Vec3 q = p190h1::rToEulerXYZ(st.R_out);
  const Vec3 qd = p190h1::eulerXYZRateMatrix(q).fullPivLu().solve(st.omega);
  for (int j = 0; j < 3; ++j) {
    const auto u = static_cast<std::size_t>(j);
    pos_[u] = q[j];
    vel_[u] = qd[j];
    eff_[u] = st.torque[j];
  }
  return return_type::OK;
}

return_type P190H1System::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  const auto & st = driver_->state();
  switch (mode_) {
    case Mode::kPosition: {
        Vec3 q;
        for (int j = 0; j < 3; ++j) {
          const auto u = static_cast<std::size_t>(j);
          const double c = std::isfinite(cmd_pos_[u]) ? cmd_pos_[u] : pos_[u];
          q[j] = std::clamp(c, pos_min_[u], pos_max_[u]);
        }
        const Mat3 R_cmd = p190h1::eulerXYZToR(q);
        driver_->commandTorque(p190h1::orientationPd(st.R_out, st.omega, R_cmd, Vec3::Zero(), gains_));
        break;
      }
    case Mode::kEffort: {
        Vec3 tau;
        for (int j = 0; j < 3; ++j) {
          const double c = cmd_eff_[static_cast<std::size_t>(j)];
          tau[j] = std::isfinite(c) ? c : 0.0;
        }
        driver_->commandTorque(tau);
        break;
      }
    case Mode::kNone:
    default:
      driver_->commandZero();
      break;
  }
  if (st.saturated) {
    RCLCPP_WARN_THROTTLE(kLog, steady_, 1000, "電流が上限に達し、指令トルクを出し切れていない");
  }
  return return_type::OK;
}

}  // namespace p190h1_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(p190h1_hardware::P190H1System, hardware_interface::SystemInterface)
