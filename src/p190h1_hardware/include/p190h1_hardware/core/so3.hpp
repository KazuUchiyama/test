// SO(3) の基本演算。回転の微小変化は「左から掛ける」形 R' = exp(δ^) R で扱う。
#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

namespace p190h1
{
using Mat3 = Eigen::Matrix3d;
using Vec3 = Eigen::Vector3d;

inline Mat3 hat(const Vec3 & w)
{
  Mat3 m;
  m << 0.0, -w.z(), w.y(),
    w.z(), 0.0, -w.x(),
    -w.y(), w.x(), 0.0;
  return m;
}

inline Mat3 expSO3(const Vec3 & w)
{
  const double th = w.norm();
  if (th < 1e-12) {
    return Mat3::Identity() + hat(w);
  }
  return Eigen::AngleAxisd(th, w / th).toRotationMatrix();
}

inline Vec3 logSO3(const Mat3 & R)
{
  const Eigen::AngleAxisd aa(R);
  return aa.axis() * aa.angle();
}

// 直交化（数値誤差の蓄積を防ぐ）
inline Mat3 orthonormalize(const Mat3 & R)
{
  Eigen::JacobiSVD<Mat3> svd(R, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Mat3 out = svd.matrixU() * svd.matrixV().transpose();
  if (out.determinant() < 0.0) {
    Mat3 u = svd.matrixU();
    u.col(2) *= -1.0;
    out = u * svd.matrixV().transpose();
  }
  return out;
}

// 関節角の定義：R = Rx(a) * Ry(b) * Rz(c)（URDF の x→y→z 回転関節の連鎖と同じ）
inline Mat3 eulerXYZToR(const Vec3 & q)
{
  return (Eigen::AngleAxisd(q.x(), Vec3::UnitX()) *
         Eigen::AngleAxisd(q.y(), Vec3::UnitY()) *
         Eigen::AngleAxisd(q.z(), Vec3::UnitZ())).toRotationMatrix();
}

inline Vec3 rToEulerXYZ(const Mat3 & R)
{
  const double sb = std::clamp(R(0, 2), -1.0, 1.0);
  return Vec3(std::atan2(-R(1, 2), R(2, 2)), std::asin(sb), std::atan2(-R(0, 1), R(0, 0)));
}

// ベース座標系の角速度 ω = E(q) q̇ の E(q)
inline Mat3 eulerXYZRateMatrix(const Vec3 & q)
{
  const Mat3 Rx = Eigen::AngleAxisd(q.x(), Vec3::UnitX()).toRotationMatrix();
  const Mat3 Ry = Eigen::AngleAxisd(q.y(), Vec3::UnitY()).toRotationMatrix();
  Mat3 E;
  E.col(0) = Vec3::UnitX();
  E.col(1) = Rx * Vec3::UnitY();
  E.col(2) = Rx * Ry * Vec3::UnitZ();
  return E;
}

}  // namespace p190h1
