#include "p190h1_hardware/core/mock.hpp"

#include <cmath>
#include <random>

namespace p190h1
{

SyntheticModels makeSyntheticModels(unsigned seed, double k_per_amp, int hall_in, int hall_out)
{
  std::mt19937 gen(seed);
  std::normal_distribution<double> nd(0.0, 1.0);
  const int deg = 2;
  const int nf = SO3PolyModel::featureCount(deg);
  auto rnd = [&](int rows, double s) {
      Eigen::MatrixXd C(rows, nf);
      for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < nf; ++c) {
          C(r, c) = s * nd(gen);
        }
      }
      return C;
    };
  SyntheticModels m;
  m.gear = Mat3::Identity() * 3.0;
  SO3PolyModel flux(deg, rnd(kCoils, 1.0));
  // 恒等姿勢での K の列の大きさを揃える
  Eigen::VectorXd y;
  Eigen::MatrixXd J;
  flux.evalWithJacobian(Mat3::Identity(), y, J);
  const double mean_col = (m.gear * J.transpose()).colwise().norm().mean();
  m.flux_in = SO3PolyModel(deg, flux.coeffs() * (k_per_amp / mean_col));
  m.torque = TorqueModel::fromFlux(m.flux_in, SO3PolyModel(), m.gear);
  m.hall_in = SO3PolyModel(deg, rnd(hall_in, 0.08));
  m.hall_out = SO3PolyModel(deg, rnd(hall_out, 0.08));
  return m;
}

MockPlant::MockPlant(const SyntheticModels & m, const ChannelMap & map, const PlantParams & p, double hall_lsb)
: m_(m), map_(map), p_(p), lsb_(hall_lsb), R_out_(p.R_out0)
{
  buildFeedback();
}

Mat3 MockPlant::rIn() const
{
  return expSO3(p_.gear_ratio * logSO3(R_out_));
}

bool MockPlant::transfer(int board, const std::uint8_t * tx, std::uint8_t * rx)
{
  const auto b = static_cast<std::size_t>(board);
  encodeFeedback(fb_[b], rx);  // 全二重：返すのは前の周期に用意した応答
  CommandFrame cmd;
  if (decodeCommand(tx, cmd)) {
    last_cmd_[b] = cmd;
    enabled_[b] = (cmd.flags & kCmdEnable) && !sto_off_;
    for (int k = 0; k < kChannelsPerBoard; ++k) {
      i_[map_.coil[b][static_cast<std::size_t>(k)]] =
        enabled_[b] ? cmd.current_mA[static_cast<std::size_t>(k)] * 1e-3 : 0.0;
    }
  }
  if (board == kBoards - 1) {
    step();
    buildFeedback();
  }
  return true;
}

void MockPlant::step()
{
  Mat3X K;
  m_.torque.compute(rIn(), R_out_, K);
  const Vec3 tau = K * i_;
  const Vec3 acc = (tau - p_.damping * omega_) / p_.inertia;
  omega_ += acc * p_.dt;
  R_out_ = orthonormalize(expSO3(omega_ * p_.dt) * R_out_);
}

void MockPlant::buildFeedback()
{
  std::normal_distribution<double> nd(0.0, 1.0);
  std::mt19937 gen(rng_++);
  Eigen::VectorXd hin, hout;
  m_.hall_in.eval(rIn(), hin);
  m_.hall_out.eval(R_out_, hout);
  for (int b = 0; b < kBoards; ++b) {
    auto & f = fb_[static_cast<std::size_t>(b)];
    f.seq_echo = last_cmd_[static_cast<std::size_t>(b)].seq;
    f.status = static_cast<std::uint16_t>((enabled_[static_cast<std::size_t>(b)] ? kStEnabled : 0) |
      (sto_off_ ? kStStoOff : 0));
    for (int k = 0; k < kChannelsPerBoard; ++k) {
      f.current_mA[static_cast<std::size_t>(k)] = static_cast<std::int16_t>(
        std::lround(i_[map_.coil[static_cast<std::size_t>(b)][static_cast<std::size_t>(k)]] * 1000.0));
    }
    f.hall_raw.fill(0);
    f.board_temp_cC = 3000;
  }
  auto put = [&](const std::vector<std::pair<int, int>> & map, const Eigen::VectorXd & v) {
      for (std::size_t i = 0; i < map.size(); ++i) {
        const double volts = v[static_cast<Eigen::Index>(i)] + p_.hall_noise * nd(gen);
        fb_[static_cast<std::size_t>(map[i].first)].hall_raw[static_cast<std::size_t>(map[i].second)] =
          static_cast<std::int32_t>(std::lround(volts / lsb_));
      }
    };
  put(map_.hall_in, hin);
  put(map_.hall_out, hout);
}

}  // namespace p190h1
