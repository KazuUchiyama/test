// ROS に依存しない駆動の中核。1 周期（1 ms）ごとに
//   exchange()      … 4 枚の基板と SPI 通信し、ホール素子から入力・出力の姿勢を推定
//   commandTorque() … 出力トルク指令から 96 本のコイル電流を決める（次の exchange で送る）
// を呼ぶ。角度指令のときは orientationPd() でトルク指令を作ってから commandTorque() に渡す。
#pragma once

#include <array>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "p190h1_hardware/core/models.hpp"
#include "p190h1_hardware/core/protocol.hpp"

namespace p190h1
{

// 基板のチャンネル・ホール枠と、コイル番号・ホール素子番号の対応
struct ChannelMap
{
  // coil[b][k] = 基板 b（0=A … 3=D）のチャンネル k（J4/J5 のピン対 k）につながるコイル番号 0〜95
  std::array<std::array<int, kChannelsPerBoard>, kBoards> coil{};
  // HALL_IN_0〜8、HALL_OUT_0〜20 が、どの基板のどの枠（J6 の H1〜H8 → 0〜7）につながるか
  std::vector<std::pair<int, int>> hall_in;
  std::vector<std::pair<int, int>> hall_out;
  bool hall_map_is_placeholder{true};

  // 配線図 P190H1-E-05（rev d4 のコネクタ割付）どおりのコイル対応。
  // ホールの対応はまだ決まっていないので、仮に順番どおり詰めてある（placeholder = true）
  static ChannelMap revD4();
  // "A0 A1 B3 …" の形式（基板記号＋枠 0〜7）をパースする。失敗すると例外
  static std::vector<std::pair<int, int>> parseHallList(const std::string & s);
  bool validate(std::string & err) const;
};

// SPI の物理層。基板 b と kFrameBytes の全二重転送をする
class Bus
{
public:
  virtual ~Bus() = default;
  virtual bool transfer(int board, const std::uint8_t * tx, std::uint8_t * rx) = 0;
};

struct DriverConfig
{
  ChannelMap map{ChannelMap::revD4()};
  double i_max{1.96};               // A。コイル 1 本の電流上限（50 Nm 時のピーク）
  double tau_max{50.0};             // N·m。トルク指令ベクトルの大きさの上限
  double hall_lsb{1.2 / 8388608.0};  // V/LSB（ADS131M08、ゲイン 1）
  double velocity_cutoff_hz{150.0};
  int max_comm_errors{3};           // 連続でこれを超える通信異常で停止
  double max_pose_rms{0.0};         // > 0 なら、姿勢推定の残差がこれを超えたら停止（V）
};

struct DriverState
{
  Mat3 R_out{Mat3::Identity()};
  Mat3 R_in{Mat3::Identity()};
  Vec3 omega{Vec3::Zero()};       // 出力の角速度（ベース座標）rad/s
  Vec3 torque{Vec3::Zero()};      // 実電流から求めた出力トルク N·m
  Vec3 torque_cmd{Vec3::Zero()};  // 配分後に出るはずのトルク
  double rms_in{0.0}, rms_out{0.0};
  bool saturated{false};
  std::array<std::uint16_t, kBoards> status{};
  std::array<double, kBoards> board_temp_C{};
  Eigen::VectorXd current_meas{Eigen::VectorXd::Zero(kCoils)};  // A、コイル番号順
};

class Driver
{
public:
  Driver(
    DriverConfig cfg, TorqueModel torque, PoseEstimator est_in, PoseEstimator est_out,
    std::shared_ptr<Bus> bus);

  void reset(const Mat3 & R_out, const Mat3 & R_in);
  // 電流を流さずに通信し、ホール素子の読みから入力・出力の姿勢を全域探索で求める（起動時に 1 回）
  bool initializePose();
  bool exchange(double dt);
  void commandTorque(const Vec3 & tau);
  void commandZero();
  void setEnable(bool en) {enable_ = en;}
  void requestClearFault() {clear_fault_ = true;}

  const DriverState & state() const {return st_;}
  bool faulted() const {return !fault_.empty();}
  const std::string & fault() const {return fault_;}
  bool stoOff() const;
  const Eigen::VectorXd & currentCommand() const {return i_cmd_;}

private:
  DriverConfig cfg_;
  TorqueModel model_;
  PoseEstimator est_in_, est_out_;
  CurrentAllocator alloc_;
  std::shared_ptr<Bus> bus_;
  DriverState st_;
  Eigen::VectorXd i_cmd_{Eigen::VectorXd::Zero(kCoils)};
  Eigen::VectorXd hall_in_, hall_out_;
  Mat3X K_;
  bool k_valid_{false};
  std::array<std::uint16_t, kBoards> seq_{};
  bool first_{true};
  bool enable_{false};
  bool clear_fault_{false};
  int comm_err_{0};
  std::string fault_;
};

struct PdGains
{
  Vec3 kp{Vec3::Constant(200.0)};  // N·m/rad
  Vec3 kd{Vec3::Constant(4.0)};    // N·m·s/rad
};

// 姿勢の PD 制御（SO(3) 上の誤差）。返り値は出力トルク指令（ベース座標）
inline Vec3 orientationPd(
  const Mat3 & R, const Vec3 & omega, const Mat3 & R_cmd, const Vec3 & omega_cmd,
  const PdGains & g)
{
  const Vec3 e = logSO3(R_cmd * R.transpose());
  return g.kp.cwiseProduct(e) + g.kd.cwiseProduct(omega_cmd - omega);
}

}  // namespace p190h1
