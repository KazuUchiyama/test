#include "p190h1_hardware/core/so3_poly_model.hpp"

#include <fstream>
#include <map>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace p190h1
{
namespace
{
void appendCombos(
  int start, int remaining, std::vector<std::uint8_t> & cur,
  std::vector<std::vector<std::uint8_t>> & out)
{
  if (remaining == 0) {
    out.push_back(cur);
    return;
  }
  for (int v = start; v < 9; ++v) {
    cur.push_back(static_cast<std::uint8_t>(v));
    appendCombos(v, remaining - 1, cur, out);
    cur.pop_back();
  }
}

int binom(int n, int k)
{
  long r = 1;
  for (int i = 1; i <= k; ++i) {
    r = r * (n - k + i) / i;
  }
  return static_cast<int>(r);
}
}  // namespace

int SO3PolyModel::featureCount(int degree)
{
  return binom(9 + degree, degree);
}

SO3PolyModel::SO3PolyModel(int degree, const Eigen::MatrixXd & coeffs)
: degree_(degree), C_(coeffs), Cf_(coeffs.cast<float>())
{
  if (degree < 0 || degree > 6) {
    throw std::invalid_argument("SO3PolyModel: degree は 0〜6");
  }
  if (C_.cols() != featureCount(degree)) {
    throw std::invalid_argument("SO3PolyModel: 係数の列数が特徴数と一致しない");
  }
  buildMonomials();
}

void SO3PolyModel::buildMonomials()
{
  mono_.clear();
  std::vector<std::uint8_t> cur;
  for (int d = 0; d <= degree_; ++d) {
    appendCombos(0, d, cur, mono_);
  }
  std::map<std::vector<std::uint8_t>, int> index;
  for (std::size_t m = 0; m < mono_.size(); ++m) {
    index[mono_[m]] = static_cast<int>(m);
  }
  parent_.assign(mono_.size(), -1);
  last_.assign(mono_.size(), 0);
  for (std::size_t m = 1; m < mono_.size(); ++m) {
    std::vector<std::uint8_t> pre(mono_[m].begin(), mono_[m].end() - 1);
    parent_[m] = index.at(pre);
    last_[m] = mono_[m].back();
  }
  phi_buf_.resize(static_cast<Eigen::Index>(mono_.size()));
  dphi_buf_.resize(static_cast<Eigen::Index>(mono_.size()), 3);
}

void SO3PolyModel::features(const Mat3 & R, Eigen::VectorXd & phi) const
{
  double x[9];
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      x[3 * i + j] = R(i, j);
    }
  }
  const auto n = static_cast<Eigen::Index>(mono_.size());
  phi.resize(n);
  phi[0] = 1.0;
  for (Eigen::Index m = 1; m < n; ++m) {
    phi[m] = phi[parent_[static_cast<std::size_t>(m)]] * x[last_[static_cast<std::size_t>(m)]];
  }
}

void SO3PolyModel::featuresWithJacobian(
  const Mat3 & R, Eigen::VectorXd & phi, Eigen::MatrixXd & dphi) const
{
  double x[9];
  double dx[9][3];  // ∂vec(R)/∂δ_k = vec(hat(e_k) R)
  for (int k = 0; k < 3; ++k) {
    const Mat3 dR = hat(Vec3::Unit(k)) * R;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        dx[3 * i + j][k] = dR(i, j);
      }
    }
  }
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      x[3 * i + j] = R(i, j);
    }
  }
  const auto n = static_cast<Eigen::Index>(mono_.size());
  phi.resize(n);
  dphi.resize(n, 3);
  phi[0] = 1.0;
  dphi.row(0).setZero();
  // 積の微分：φ_m = φ_p x_v → dφ_m = dφ_p x_v + φ_p dx_v
  for (Eigen::Index m = 1; m < n; ++m) {
    const auto p = parent_[static_cast<std::size_t>(m)];
    const auto v = last_[static_cast<std::size_t>(m)];
    phi[m] = phi[p] * x[v];
    for (int k = 0; k < 3; ++k) {
      dphi(m, k) = dphi(p, k) * x[v] + phi[p] * dx[v][k];
    }
  }
}

void SO3PolyModel::eval(const Mat3 & R, Eigen::VectorXd & y) const
{
  features(R, phi_buf_);
  phif_ = phi_buf_.cast<float>();
  yf_.noalias() = Cf_ * phif_;
  y = yf_.cast<double>();
}

void SO3PolyModel::evalWithJacobian(const Mat3 & R, Eigen::VectorXd & y, Eigen::MatrixXd & J) const
{
  // φ と ∂φ を 1 つの行列（特徴数 × 4）にまとめ、係数行列を 1 回だけ読む（メモリ帯域が律速なので）
  featuresWithJacobian(R, phi_buf_, dphi_buf_);
  stacked_.resize(phi_buf_.size(), 4);
  stacked_.col(0) = phi_buf_.cast<float>();
  stacked_.rightCols<3>() = dphi_buf_.cast<float>();
  out_.noalias() = Cf_ * stacked_;
  y = out_.col(0).cast<double>();
  J = out_.rightCols<3>().cast<double>();
}

SO3PolyModel SO3PolyModel::load(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {
    throw std::runtime_error("モデルファイルを開けない: " + path);
  }
  int degree = -1, outputs = -1, feats = -1;
  std::string line;
  std::vector<double> vals;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream ss(line);
    std::string key;
    ss >> key;
    if (key == "degree") {
      ss >> degree;
    } else if (key == "outputs") {
      ss >> outputs;
    } else if (key == "features") {
      ss >> feats;
    } else {
      std::istringstream row(line);
      double v;
      while (row >> v) {
        vals.push_back(v);
      }
    }
  }
  if (degree < 0 || outputs <= 0 || feats != featureCount(degree)) {
    throw std::runtime_error("モデルファイルのヘッダが不正: " + path);
  }
  if (vals.size() != static_cast<std::size_t>(outputs) * static_cast<std::size_t>(feats)) {
    throw std::runtime_error("モデルファイルの係数の数が合わない: " + path);
  }
  Eigen::MatrixXd C(outputs, feats);
  for (int r = 0; r < outputs; ++r) {
    for (int c = 0; c < feats; ++c) {
      C(r, c) = vals[static_cast<std::size_t>(r) * feats + c];
    }
  }
  return SO3PolyModel(degree, C);
}

void SO3PolyModel::save(const std::string & path) const
{
  std::ofstream f(path);
  if (!f) {
    throw std::runtime_error("書き込めない: " + path);
  }
  f << "# p190h1 SO3PolyModel\n";
  f << "degree " << degree_ << "\noutputs " << outputs() << "\nfeatures " << features() << "\n";
  f << std::setprecision(17);
  for (int r = 0; r < C_.rows(); ++r) {
    for (int c = 0; c < C_.cols(); ++c) {
      f << (c ? " " : "") << C_(r, c);
    }
    f << "\n";
  }
}

}  // namespace p190h1
