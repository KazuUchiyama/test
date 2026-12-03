#include "p190h1_hardware/core/models.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <limits>
#include <vector>

namespace p190h1
{

TorqueModel TorqueModel::fromFlux(SO3PolyModel flux_in, SO3PolyModel flux_direct, const Mat3 & gear)
{
  if (flux_in.empty()) {
    throw std::invalid_argument("TorqueModel: flux_in が空");
  }
  if (!flux_direct.empty() && flux_direct.outputs() != flux_in.outputs()) {
    throw std::invalid_argument("TorqueModel: flux_in と flux_direct のコイル数が違う");
  }
  TorqueModel m;
  m.constant_ = false;
  m.flux_in_ = std::move(flux_in);
  m.flux_dir_ = std::move(flux_direct);
  m.gear_ = gear;
  return m;
}

TorqueModel TorqueModel::fromConstant(const Mat3X & K)
{
  TorqueModel m;
  m.constant_ = true;
  m.K_const_ = K;
  return m;
}

Mat3X TorqueModel::loadMatrix(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {
    throw std::runtime_error("K 行列ファイルを開けない: " + path);
  }
  std::vector<std::vector<double>> rows;
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream ss(line);
    std::vector<double> r;
    double v;
    while (ss >> v) {
      r.push_back(v);
    }
    if (!r.empty()) {
      rows.push_back(r);
    }
  }
  if (rows.size() != 3 || rows[0].size() != rows[1].size() || rows[0].size() != rows[2].size()) {
    throw std::runtime_error("K 行列ファイルは 3 行・同じ列数であること: " + path);
  }
  Mat3X K(3, static_cast<Eigen::Index>(rows[0].size()));
  for (int r = 0; r < 3; ++r) {
    for (std::size_t c = 0; c < rows[0].size(); ++c) {
      K(r, static_cast<Eigen::Index>(c)) = rows[static_cast<std::size_t>(r)][c];
    }
  }
  return K;
}

int TorqueModel::coils() const
{
  return constant_ ? static_cast<int>(K_const_.cols()) : flux_in_.outputs();
}

void TorqueModel::compute(const Mat3 & R_in, const Mat3 & R_out, Mat3X & K) const
{
  if (constant_) {
    K = K_const_;
    return;
  }
  flux_in_.evalWithJacobian(R_in, y_, J_);  // J_: コイル数 × 3
  K.noalias() = gear_ * J_.transpose();
  if (!flux_dir_.empty()) {
    flux_dir_.evalWithJacobian(R_out, y_, J_);
    K.noalias() += J_.transpose();
  }
}

PoseEstimator::PoseEstimator(SO3PolyModel field, int max_iter, double damping)
: field_(std::move(field)), max_iter_(max_iter), damping_(damping) {}

PoseEstimate PoseEstimator::estimate(const Eigen::VectorXd & meas, const Mat3 & R0) const
{
  PoseEstimate out;
  out.R = R0;
  double rss = 0.0;
  for (int it = 0; it < max_iter_; ++it) {
    field_.evalWithJacobian(out.R, y_, J_);
    const Eigen::VectorXd r = y_ - meas;
    // 線形化した残差（この反復で動かしたあとの見込み）を残差として返す。評価をもう 1 回するより安い
    Mat3 H = J_.transpose() * J_;
    const Vec3 g = J_.transpose() * r;
    H.diagonal().array() += damping_ * (1.0 + H.trace());
    const Vec3 step = -H.ldlt().solve(g);
    rss = (r + J_ * step).squaredNorm();
    out.R = orthonormalize(expSO3(step) * out.R);
    out.iterations = it + 1;
    if (step.norm() < 1e-10) {
      break;
    }
  }
  out.rms = std::sqrt(rss / static_cast<double>(meas.size()));
  return out;
}

PoseEstimate PoseEstimator::globalInit(const Eigen::VectorXd & meas, int samples, int refine) const
{
  // 一様な乱数四元数（シード固定で毎回同じ候補）
  std::mt19937 gen(20261204u);
  std::normal_distribution<double> nd(0.0, 1.0);
  std::vector<std::pair<double, Mat3>> cand;
  cand.reserve(static_cast<std::size_t>(samples));
  for (int i = 0; i < samples; ++i) {
    Eigen::Quaterniond q(nd(gen), nd(gen), nd(gen), nd(gen));
    q.normalize();
    const Mat3 R = q.toRotationMatrix();
    field_.eval(R, y_);
    cand.emplace_back((y_ - meas).squaredNorm(), R);
  }
  const auto k = std::min<std::size_t>(static_cast<std::size_t>(refine), cand.size());
  std::partial_sort(cand.begin(), cand.begin() + static_cast<long>(k), cand.end(),
    [](const auto & a, const auto & b) {return a.first < b.first;});
  PoseEstimate best;
  best.rms = std::numeric_limits<double>::infinity();
  PoseEstimator fine(field_, 30, damping_);
  for (std::size_t i = 0; i < k; ++i) {
    const PoseEstimate e = fine.estimate(meas, cand[i].second);
    if (e.rms < best.rms) {
      best = e;
    }
  }
  return best;
}

CurrentAllocator::CurrentAllocator(int coils, double i_max, double regularization)
: n_(coils), i_max_(i_max), reg_(regularization) {}

AllocResult CurrentAllocator::solve(const Mat3X & K, const Vec3 & tau) const
{
  AllocResult res;
  res.current = Eigen::VectorXd::Zero(n_);
  std::vector<int> fixed_sign(static_cast<std::size_t>(n_), 0);  // 0: 自由, ±1: 上限に固定
  const double scale = (K * K.transpose()).trace() / 3.0 + 1e-30;

  for (int pass = 0; pass < n_; ++pass) {
    Vec3 tau_rem = tau;
    std::vector<int> free;
    free.reserve(static_cast<std::size_t>(n_));
    for (int j = 0; j < n_; ++j) {
      if (fixed_sign[static_cast<std::size_t>(j)] != 0) {
        res.current[j] = fixed_sign[static_cast<std::size_t>(j)] * i_max_;
        tau_rem -= K.col(j) * res.current[j];
      } else {
        free.push_back(j);
      }
    }
    if (free.empty()) {
      break;
    }
    Mat3 A = Mat3::Zero();
    for (int j : free) {
      A.noalias() += K.col(j) * K.col(j).transpose();
    }
    A.diagonal().array() += reg_ * scale;
    const Vec3 lambda = A.ldlt().solve(tau_rem);
    double worst = 0.0;
    for (int j : free) {
      res.current[j] = K.col(j).dot(lambda);
      worst = std::max(worst, std::abs(res.current[j]));
    }
    if (worst <= i_max_ * (1.0 + 1e-12)) {
      break;
    }
    res.saturated = true;
    for (int j : free) {
      if (std::abs(res.current[j]) > i_max_) {
        fixed_sign[static_cast<std::size_t>(j)] = res.current[j] > 0 ? 1 : -1;
      }
    }
  }
  for (int j = 0; j < n_; ++j) {
    res.current[j] = std::clamp(res.current[j], -i_max_, i_max_);
  }
  res.torque = K * res.current;
  return res;
}

}  // namespace p190h1
