// SO(3) 上の関数モデル y(R) = C φ(R)。
// φ(R) は回転行列 R の 9 成分の L 次以下の単項式（定数項を含む）。
// L 次以下の多項式の空間は、Wigner D 関数 D^l（l ≤ L）の張る空間と一致するので、
// 決定事項の「球面調和関数（Wigner D）で近似」と同じ表現力を持つ。
// 解析的に微分でき、K = ∂Ψ/∂θ やガウス・ニュートン法のヤコビアンに使う。
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "p190h1_hardware/core/so3.hpp"

namespace p190h1
{

class SO3PolyModel
{
public:
  SO3PolyModel() = default;
  // coeffs: 出力数 × 特徴数
  SO3PolyModel(int degree, const Eigen::MatrixXd & coeffs);

  static int featureCount(int degree);
  // テキスト形式（tools/fit_so3_model.py が書き出す形式）を読む。失敗すると例外
  static SO3PolyModel load(const std::string & path);
  void save(const std::string & path) const;

  bool empty() const {return C_.size() == 0;}
  int degree() const {return degree_;}
  int outputs() const {return static_cast<int>(C_.rows());}
  int features() const {return static_cast<int>(C_.cols());}
  const Eigen::MatrixXd & coeffs() const {return C_;}

  void features(const Mat3 & R, Eigen::VectorXd & phi) const;
  // dphi: 特徴数 × 3（左摂動 δ に対する微分）
  void featuresWithJacobian(const Mat3 & R, Eigen::VectorXd & phi, Eigen::MatrixXd & dphi) const;

  void eval(const Mat3 & R, Eigen::VectorXd & y) const;
  // J: 出力数 × 3
  void evalWithJacobian(const Mat3 & R, Eigen::VectorXd & y, Eigen::MatrixXd & J) const;

private:
  void buildMonomials();

  int degree_{0};
  Eigen::MatrixXd C_;
  // 各単項式の変数番号（R の行優先 0..8、非減少列）。Python の
  // itertools.combinations_with_replacement と同じ順序
  std::vector<std::vector<std::uint8_t>> mono_;
  // 漸化式用：単項式 m = 単項式 parent_[m] × x[last_[m]]（m = 0 は定数項）
  std::vector<int> parent_;
  std::vector<std::uint8_t> last_;
  mutable Eigen::VectorXd phi_buf_;
  mutable Eigen::MatrixXd dphi_buf_;
  // 実時間計算用に単精度で持つ係数（相対誤差 1e-7 程度で、ホール素子・FEA の誤差より十分小さい）
  Eigen::MatrixXf Cf_;
  mutable Eigen::Matrix<float, Eigen::Dynamic, 4> stacked_;
  mutable Eigen::Matrix<float, Eigen::Dynamic, 4> out_;
  mutable Eigen::VectorXf phif_, yf_;
};

}  // namespace p190h1
