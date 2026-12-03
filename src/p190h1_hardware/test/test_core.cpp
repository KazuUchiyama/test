#include <gtest/gtest.h>

#include <cstdio>
#include <cstring>
#include <memory>
#include <random>

#include "p190h1_hardware/core/driver.hpp"
#include "p190h1_hardware/core/mock.hpp"

using namespace p190h1;

TEST(Protocol, CrcKnownVector)
{
  const char * s = "123456789";
  EXPECT_EQ(crc16CcittFalse(reinterpret_cast<const std::uint8_t *>(s), 9), 0x29B1);
}

TEST(Protocol, RoundTripAndCorruption)
{
  FeedbackFrame f;
  f.seq_echo = 4321;
  f.status = kStEnabled | kStStoOff;
  for (int k = 0; k < kChannelsPerBoard; ++k) {
    f.current_mA[static_cast<std::size_t>(k)] = static_cast<std::int16_t>(k * 77 - 900);
  }
  for (int h = 0; h < kHallSlotsPerBoard; ++h) {
    f.hall_raw[static_cast<std::size_t>(h)] = (h % 2 ? -1 : 1) * (8388607 - h * 1000);
  }
  f.board_temp_cC = -1234;
  std::uint8_t buf[kFrameBytes];
  encodeFeedback(f, buf);
  FeedbackFrame g;
  ASSERT_TRUE(decodeFeedback(buf, g));
  EXPECT_EQ(g.seq_echo, f.seq_echo);
  EXPECT_EQ(g.status, f.status);
  EXPECT_EQ(g.current_mA, f.current_mA);
  EXPECT_EQ(g.hall_raw, f.hall_raw);
  EXPECT_EQ(g.board_temp_cC, f.board_temp_cC);
  buf[40] ^= 0x01;
  EXPECT_FALSE(decodeFeedback(buf, g));

  CommandFrame c;
  c.seq = 7;
  c.flags = kCmdEnable;
  c.current_mA[3] = -1960;
  encodeCommand(c, buf);
  CommandFrame d;
  ASSERT_TRUE(decodeCommand(buf, d));
  EXPECT_EQ(d.current_mA[3], -1960);
  EXPECT_FALSE(decodeFeedback(buf, g));  // 指令フレームを応答として読まない
}

TEST(SO3, EulerRoundTripAndRates)
{
  const Vec3 q(0.3, -0.4, 1.1);
  EXPECT_LT((rToEulerXYZ(eulerXYZToR(q)) - q).norm(), 1e-12);
  const Vec3 qd(0.7, -0.2, 0.5);
  const double h = 1e-6;
  const Mat3 R0 = eulerXYZToR(q);
  const Mat3 R1 = eulerXYZToR(q + h * qd);
  const Vec3 w_num = logSO3(R1 * R0.transpose()) / h;
  EXPECT_LT((w_num - eulerXYZRateMatrix(q) * qd).norm(), 1e-5);
}

TEST(SO3PolyModel, FeatureOrderAndJacobian)
{
  EXPECT_EQ(SO3PolyModel::featureCount(4), 715);
  std::mt19937 gen(1);
  std::normal_distribution<double> nd;
  Eigen::MatrixXd C(5, SO3PolyModel::featureCount(3));
  for (int i = 0; i < C.size(); ++i) {
    C.data()[i] = nd(gen);
  }
  SO3PolyModel m(3, C);
  const Mat3 R = eulerXYZToR(Vec3(0.2, 0.5, -0.9));
  Eigen::VectorXd phi;
  m.features(R, phi);
  // 並びは 1, r00, r01, …, r22, r00², r00 r01, …（Python の combinations_with_replacement と同じ）
  EXPECT_DOUBLE_EQ(phi[0], 1.0);
  EXPECT_DOUBLE_EQ(phi[1], R(0, 0));
  EXPECT_DOUBLE_EQ(phi[9], R(2, 2));
  EXPECT_DOUBLE_EQ(phi[10], R(0, 0) * R(0, 0));
  EXPECT_DOUBLE_EQ(phi[11], R(0, 0) * R(0, 1));

  Eigen::VectorXd y;
  Eigen::MatrixXd J;
  m.evalWithJacobian(R, y, J);
  // 倍精度の特徴量で解析微分を数値微分と比べる
  Eigen::MatrixXd dphi;
  m.featuresWithJacobian(R, phi, dphi);
  const Eigen::MatrixXd J_ref = m.coeffs() * dphi;
  const double h = 1e-6;
  Eigen::VectorXd pp, pm;
  for (int k = 0; k < 3; ++k) {
    m.features(expSO3(h * Vec3::Unit(k)) * R, pp);
    m.features(expSO3(-h * Vec3::Unit(k)) * R, pm);
    EXPECT_LT((m.coeffs() * (pp - pm) / (2 * h) - J_ref.col(k)).norm(), 1e-6);
  }
  // 実時間用（単精度）の評価が倍精度の値と一致する
  EXPECT_LT((J - J_ref).norm(), 1e-5 * J_ref.norm());
  EXPECT_LT((y - m.coeffs() * phi).norm(), 1e-5 * y.norm());

  const std::string path = ::testing::TempDir() + "p190h1_model.txt";
  m.save(path);
  const SO3PolyModel n = SO3PolyModel::load(path);
  EXPECT_LT((n.coeffs() - m.coeffs()).norm(), 1e-12);
  std::remove(path.c_str());
}

TEST(Allocator, MinimumNormAndLimits)
{
  const auto sm = makeSyntheticModels(3);
  Mat3X K;
  sm.torque.compute(Mat3::Identity(), Mat3::Identity(), K);
  CurrentAllocator a(kCoils, 1.96);

  const Vec3 small(1.0, -2.0, 0.5);
  const auto r = a.solve(K, small);
  EXPECT_FALSE(r.saturated);
  EXPECT_LT((r.torque - small).norm(), 1e-6);
  const Eigen::VectorXd pinv = K.transpose() * (K * K.transpose()).ldlt().solve(small);
  EXPECT_LT((r.current - pinv).norm(), 1e-6);

  const Vec3 big(25.0, 0.0, 0.0);
  const auto s = a.solve(K, big);
  EXPECT_LE(s.current.cwiseAbs().maxCoeff(), 1.96 + 1e-12);
  if (!s.saturated) {
    EXPECT_LT((s.torque - big).norm(), 1e-6);
  } else {
    // 飽和しても、向きはおおむね指令どおり
    EXPECT_GT(s.torque.normalized().dot(big.normalized()), 0.95);
  }
}

TEST(PoseEstimator, ConvergesFromNearbyGuess)
{
  const auto sm = makeSyntheticModels(5);
  PoseEstimator est(sm.hall_out, 5, 1e-9);
  const Mat3 R_true = eulerXYZToR(Vec3(0.25, -0.1, 0.4));
  Eigen::VectorXd m;
  sm.hall_out.eval(R_true, m);
  const auto e = est.estimate(m, expSO3(Vec3(0.04, -0.03, 0.05)) * R_true);
  EXPECT_LT(logSO3(e.R * R_true.transpose()).norm(), 1e-6);  // 単精度の限界（1e-7 rad 程度）
  EXPECT_LT(e.rms, 1e-6);
}

TEST(PoseEstimator, GlobalInitFindsPoseWithoutGuess)
{
  const auto sm = makeSyntheticModels(5);
  PoseEstimator est(sm.hall_out, 3, 1e-9);
  int found = 0;
  for (const Vec3 & q : {Vec3(0.25, -0.1, 0.4), Vec3(1.2, 0.7, -2.0), Vec3(-0.5, 0.3, 2.9)}) {
    const Mat3 R_true = eulerXYZToR(q);
    Eigen::VectorXd m;
    sm.hall_out.eval(R_true, m);
    const auto e = est.globalInit(m);
    found += logSO3(e.R * R_true.transpose()).norm() < 1e-6 ? 1 : 0;
  }
  EXPECT_EQ(found, 3);
}

namespace
{
struct Rig
{
  SyntheticModels sm;
  DriverConfig cfg;
  std::shared_ptr<MockPlant> plant;
  std::unique_ptr<Driver> drv;

  explicit Rig(double hall_noise = 0.0)
  : sm(makeSyntheticModels(11))
  {
    PlantParams pp;
    pp.hall_noise = hall_noise;
    pp.R_out0 = eulerXYZToR(Vec3(-0.1, 0.05, 0.2));
    plant = std::make_shared<MockPlant>(sm, cfg.map, pp, cfg.hall_lsb);
    drv = std::make_unique<Driver>(
      cfg, sm.torque, PoseEstimator(sm.hall_in, 3, 1e-9), PoseEstimator(sm.hall_out, 3, 1e-9), plant);
    drv->reset(Mat3::Identity(), Mat3::Identity());
    drv->initializePose();  // 初期姿勢は教えず、ホール素子から求めさせる
    drv->setEnable(true);
  }
};
}  // namespace

TEST(ClosedLoop, PositionStep)
{
  Rig rig(2e-5);
  EXPECT_LT(logSO3(rig.drv->state().R_in * rig.plant->rIn().transpose()).norm(), 1e-3);
  const Mat3 R_cmd = eulerXYZToR(Vec3(0.2, -0.15, 0.3));
  PdGains g;
  for (int i = 0; i < 1500; ++i) {
    ASSERT_TRUE(rig.drv->exchange(0.001));
    const auto & st = rig.drv->state();
    rig.drv->commandTorque(orientationPd(st.R_out, st.omega, R_cmd, Vec3::Zero(), g));
  }
  ASSERT_FALSE(rig.drv->faulted()) << rig.drv->fault();
  const double err_true = logSO3(R_cmd * rig.plant->rOut().transpose()).norm();
  const double err_est = logSO3(rig.drv->state().R_out * rig.plant->rOut().transpose()).norm();
  EXPECT_LT(err_true, 2e-3);  // 2 mrad 以内に収束
  EXPECT_LT(err_est, 1e-3);   // 推定値も真値に一致
  EXPECT_LE(rig.drv->currentCommand().cwiseAbs().maxCoeff(), 1.96 + 1e-9);
}

TEST(ClosedLoop, TorqueModeMatchesCommand)
{
  Rig rig;
  const Vec3 tau(2.0, -1.0, 3.0);
  for (int i = 0; i < 5; ++i) {
    ASSERT_TRUE(rig.drv->exchange(0.001));
    rig.drv->commandTorque(tau);
  }
  ASSERT_TRUE(rig.drv->exchange(0.001));
  // 実電流（mA に丸め）から求めたトルクが指令に一致する
  EXPECT_LT((rig.drv->state().torque - tau).norm(), 0.05);
}

TEST(Safety, StoAndCommLoss)
{
  Rig rig;
  rig.plant->setStoOff(true);
  ASSERT_TRUE(rig.drv->exchange(0.001));
  ASSERT_TRUE(rig.drv->exchange(0.001));
  EXPECT_TRUE(rig.drv->stoOff());

  struct DeadBus : Bus
  {
    bool transfer(int, const std::uint8_t *, std::uint8_t * rx) override
    {
      std::memset(rx, 0xFF, kFrameBytes);
      return true;
    }
  };
  Driver d(rig.cfg, rig.sm.torque, PoseEstimator(), PoseEstimator(), std::make_shared<DeadBus>());
  for (int i = 0; i < 3; ++i) {
    EXPECT_FALSE(d.exchange(0.001));
    EXPECT_FALSE(d.faulted());
  }
  EXPECT_FALSE(d.exchange(0.001));
  EXPECT_TRUE(d.faulted());
}

TEST(ChannelMap, RevD4IsComplete)
{
  const auto m = ChannelMap::revD4();
  std::string err;
  EXPECT_TRUE(m.validate(err)) << err;
  EXPECT_EQ(m.coil[0][4], 48);
  EXPECT_EQ(m.coil[3][23], 83);
  EXPECT_EQ(ChannelMap::parseHallList("A0 D7").back(), std::make_pair(3, 7));
  EXPECT_THROW(ChannelMap::parseHallList("E1"), std::invalid_argument);
}
