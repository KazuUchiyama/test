// 実機なしで動かすための模擬（シミュレーション）。
// MockPlant は Bus を実装し、FPGA の代わりに指令フレームを受けて、関節の運動とホール素子の出力を計算して返す。
// モデルは FEA の結果がまだ無いので、乱数で作った合成モデル（makeSyntheticModels）を使う。
#pragma once

#include <memory>

#include "p190h1_hardware/core/driver.hpp"

namespace p190h1
{

struct SyntheticModels
{
  TorqueModel torque;
  SO3PolyModel flux_in;
  SO3PolyModel hall_in;
  SO3PolyModel hall_out;
  Mat3 gear{Mat3::Identity()};
};

// K の列（1 A あたりのトルク）の大きさの平均が k_per_amp [N·m/A] になるように合成する
SyntheticModels makeSyntheticModels(unsigned seed, double k_per_amp = 0.3, int hall_in = 9, int hall_out = 21);

struct PlantParams
{
  double inertia{0.02};      // kg·m²（出力ボウル側に換算）
  double damping{0.05};      // N·m·s/rad
  double gear_ratio{3.0};    // 入力ロータは出力の何倍の角度で回るか（模擬用の近似）
  double dt{0.001};          // 1 周期の時間
  double hall_noise{0.0};    // V（標準偏差）
  Mat3 R_out0{Mat3::Identity()};
};

class MockPlant : public Bus
{
public:
  MockPlant(const SyntheticModels & m, const ChannelMap & map, const PlantParams & p, double hall_lsb);
  bool transfer(int board, const std::uint8_t * tx, std::uint8_t * rx) override;

  const Mat3 & rOut() const {return R_out_;}
  Mat3 rIn() const;
  const Vec3 & omega() const {return omega_;}
  void setStoOff(bool off) {sto_off_ = off;}

private:
  void step();
  void buildFeedback();

  SyntheticModels m_;
  ChannelMap map_;
  PlantParams p_;
  double lsb_;
  Mat3 R_out_;
  Vec3 omega_{Vec3::Zero()};
  Eigen::VectorXd i_{Eigen::VectorXd::Zero(kCoils)};
  std::array<CommandFrame, kBoards> last_cmd_{};
  std::array<FeedbackFrame, kBoards> fb_{};
  std::array<bool, kBoards> enabled_{};
  bool sto_off_{false};
  unsigned rng_{12345u};
};

}  // namespace p190h1
