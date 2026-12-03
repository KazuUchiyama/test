// トルクモデル（コイル電流 → 出力トルク）と、ホール素子からの姿勢推定。
#pragma once

#include <Eigen/Dense>

#include "p190h1_hardware/core/so3_poly_model.hpp"

namespace p190h1
{

using Mat3X = Eigen::Matrix<double, 3, Eigen::Dynamic>;

// 出力トルク τ_out = K(R_in, R_out) i
//   flux モード：K = G · (∂Ψ_in/∂δ)ᵀ + (∂Ψ_dir/∂δ)ᵀ
//     Ψ_in(R_in)  … 各コイルの鎖交磁束（入力ロータの姿勢の関数）。FEA の結果を当てはめたもの
//     Ψ_dir(R_out)… 出力ボウルへの直接項（無ければ空）
//     G           … 入力ロータのトルクを出力トルクへ移す 3×3 行列（磁気ギア比）
//   constant モード：姿勢によらず一定の K（立ち上げ・試験用）
class TorqueModel
{
public:
  static TorqueModel fromFlux(SO3PolyModel flux_in, SO3PolyModel flux_direct, const Mat3 & gear);
  static TorqueModel fromConstant(const Mat3X & K);
  // 3 行 × コイル数の数値テキスト（空白区切り）を読む
  static Mat3X loadMatrix(const std::string & path);

  int coils() const;
  void compute(const Mat3 & R_in, const Mat3 & R_out, Mat3X & K) const;

private:
  bool constant_{true};
  Mat3X K_const_;
  SO3PolyModel flux_in_;
  SO3PolyModel flux_dir_;
  Mat3 gear_{Mat3::Identity()};
  mutable Eigen::VectorXd y_;
  mutable Eigen::MatrixXd J_;
};

struct PoseEstimate
{
  Mat3 R{Mat3::Identity()};
  double rms{0.0};  // 残差の RMS（モデルと同じ単位）
  int iterations{0};
};

// ホール素子の読み m と、場のモデル h(R) から、ガウス・ニュートン法で R を求める。
// 前回の推定値を初期値にするので、1 kHz なら 2〜3 回の反復で収束する。
class PoseEstimator
{
public:
  PoseEstimator() = default;
  PoseEstimator(SO3PolyModel field, int max_iter, double damping);

  bool ready() const {return !field_.empty();}
  int sensors() const {return field_.outputs();}
  PoseEstimate estimate(const Eigen::VectorXd & meas, const Mat3 & R0) const;
  // 起動時など初期値が無いとき：SO(3) 全体の候補から残差の小さいものを選び、反復で詰める
  PoseEstimate globalInit(const Eigen::VectorXd & meas, int samples = 4000, int refine = 4) const;
  const SO3PolyModel & field() const {return field_;}

private:
  SO3PolyModel field_;
  int max_iter_{3};
  double damping_{1e-9};
  mutable Eigen::VectorXd y_;
  mutable Eigen::MatrixXd J_;
};

// 電流配分：K i = τ を満たし、Σ i² が最小（銅損最小）で、|i_j| ≤ i_max の解。
// 飽和したコイルを上限に固定して残りで解き直す（アクティブセット法）。
struct AllocResult
{
  Eigen::VectorXd current;
  Vec3 torque{Vec3::Zero()};  // 実際に出るトルク
  bool saturated{false};
};

class CurrentAllocator
{
public:
  CurrentAllocator(int coils, double i_max, double regularization = 1e-9);
  AllocResult solve(const Mat3X & K, const Vec3 & tau) const;
  double iMax() const {return i_max_;}

private:
  int n_;
  double i_max_;
  double reg_;
};

}  // namespace p190h1
