#include "p190h1_hardware/core/driver.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>

namespace p190h1
{

ChannelMap ChannelMap::revD4()
{
  // 配線図 E-05：基板 A↔CONN_1（270°）、B↔CONN_2（0°）、C↔CONN_3（180°）、D↔CONN_4（90°）
  static const int kTable[kBoards][kChannelsPerBoard] = {
    {0, 1, 4, 5, 48, 49, 50, 51, 52, 53, 54, 55, 58, 59, 60, 61, 62, 63, 64, 68, 69, 72, 73, 76},
    {2, 3, 6, 7, 10, 11, 14, 15, 77, 78, 80, 81, 84, 85, 86, 87, 88, 89, 90, 91, 92, 93, 94, 95},
    {16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 36, 37, 56, 57, 65,
      66},
    {8, 9, 12, 13, 34, 35, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 67, 70, 71, 74, 75, 79, 82,
      83}};
  ChannelMap m;
  for (int b = 0; b < kBoards; ++b) {
    for (int k = 0; k < kChannelsPerBoard; ++k) {
      m.coil[static_cast<std::size_t>(b)][static_cast<std::size_t>(k)] = kTable[b][k];
    }
  }
  // 仮割付：OUT 0〜20 を A0…C4、IN 0〜8 を C5…D7 に順に詰める（rev d5 で確定させること）
  int slot = 0;
  for (int i = 0; i < 21; ++i, ++slot) {
    m.hall_out.emplace_back(slot / kHallSlotsPerBoard, slot % kHallSlotsPerBoard);
  }
  for (int i = 0; i < 9; ++i, ++slot) {
    m.hall_in.emplace_back(slot / kHallSlotsPerBoard, slot % kHallSlotsPerBoard);
  }
  m.hall_map_is_placeholder = true;
  return m;
}

std::vector<std::pair<int, int>> ChannelMap::parseHallList(const std::string & s)
{
  std::vector<std::pair<int, int>> out;
  std::istringstream ss(s);
  std::string tok;
  while (ss >> tok) {
    if (tok.size() != 2 || tok[0] < 'A' || tok[0] > 'D' || tok[1] < '0' || tok[1] > '7') {
      throw std::invalid_argument("ホール割付の書式が不正（例: A0 B7）: " + tok);
    }
    out.emplace_back(tok[0] - 'A', tok[1] - '0');
  }
  return out;
}

bool ChannelMap::validate(std::string & err) const
{
  std::set<int> coils;
  for (const auto & row : coil) {
    for (int c : row) {
      if (c < 0 || c >= kCoils || !coils.insert(c).second) {
        err = "コイル割付が 0〜95 の重複なしになっていない";
        return false;
      }
    }
  }
  std::set<std::pair<int, int>> slots;
  for (const auto * v : {&hall_in, &hall_out}) {
    for (const auto & p : *v) {
      if (!slots.insert(p).second) {
        err = "同じホール枠が 2 回使われている";
        return false;
      }
    }
  }
  return true;
}

Driver::Driver(
  DriverConfig cfg, TorqueModel torque, PoseEstimator est_in, PoseEstimator est_out,
  std::shared_ptr<Bus> bus)
: cfg_(std::move(cfg)), model_(std::move(torque)), est_in_(std::move(est_in)),
  est_out_(std::move(est_out)), alloc_(kCoils, cfg_.i_max), bus_(std::move(bus))
{
  std::string err;
  if (!cfg_.map.validate(err)) {
    throw std::invalid_argument(err);
  }
  if (model_.coils() != kCoils) {
    throw std::invalid_argument("トルクモデルのコイル数が 96 でない");
  }
  if (est_in_.ready() && est_in_.sensors() != static_cast<int>(cfg_.map.hall_in.size())) {
    throw std::invalid_argument("入力側ホールモデルの出力数が hall_in の数と違う");
  }
  if (est_out_.ready() && est_out_.sensors() != static_cast<int>(cfg_.map.hall_out.size())) {
    throw std::invalid_argument("出力側ホールモデルの出力数が hall_out の数と違う");
  }
  hall_in_.resize(static_cast<Eigen::Index>(cfg_.map.hall_in.size()));
  hall_out_.resize(static_cast<Eigen::Index>(cfg_.map.hall_out.size()));
}

void Driver::reset(const Mat3 & R_out, const Mat3 & R_in)
{
  st_.R_out = R_out;
  st_.R_in = R_in;
  st_.omega.setZero();
  i_cmd_.setZero();
  k_valid_ = false;
  comm_err_ = 0;
  first_ = true;
  fault_.clear();
}

bool Driver::initializePose()
{
  const bool en = enable_;
  enable_ = false;
  bool ok = exchange(0.0) && exchange(0.0);
  enable_ = en;
  if (!ok) {
    return false;
  }
  if (est_out_.ready()) {
    const auto e = est_out_.globalInit(hall_out_);
    st_.R_out = e.R;
    st_.rms_out = e.rms;
  }
  if (est_in_.ready()) {
    const auto e = est_in_.globalInit(hall_in_);
    st_.R_in = e.R;
    st_.rms_in = e.rms;
  }
  st_.omega.setZero();
  k_valid_ = false;
  return true;
}

bool Driver::stoOff() const
{
  return std::any_of(st_.status.begin(), st_.status.end(), [](std::uint16_t s) {
             return (s & kStStoOff) != 0;
           });
}

bool Driver::exchange(double dt)
{
  std::uint8_t tx[kFrameBytes];
  std::uint8_t rx[kFrameBytes];
  std::array<FeedbackFrame, kBoards> fb{};
  bool all_ok = true;
  const bool drive = enable_ && fault_.empty();

  for (int b = 0; b < kBoards; ++b) {
    CommandFrame cmd;
    cmd.seq = ++seq_[static_cast<std::size_t>(b)];
    cmd.flags = static_cast<std::uint8_t>((drive ? kCmdEnable : 0) | (clear_fault_ ? kCmdClearFault : 0));
    for (int k = 0; k < kChannelsPerBoard; ++k) {
      const int coil = cfg_.map.coil[static_cast<std::size_t>(b)][static_cast<std::size_t>(k)];
      const double mA = drive ? std::round(i_cmd_[coil] * 1000.0) : 0.0;
      cmd.current_mA[static_cast<std::size_t>(k)] =
        static_cast<std::int16_t>(std::clamp(mA, -32000.0, 32000.0));
    }
    encodeCommand(cmd, tx);
    bool ok = bus_->transfer(b, tx, rx) && decodeFeedback(rx, fb[static_cast<std::size_t>(b)]);
    if (ok && !first_) {
      // 基板が返す seq_echo は、前の周期に送った指令の seq
      ok = fb[static_cast<std::size_t>(b)].seq_echo ==
        static_cast<std::uint16_t>(cmd.seq - 1);
    }
    all_ok = all_ok && ok;
  }
  clear_fault_ = false;
  first_ = false;

  if (!all_ok) {
    if (++comm_err_ > cfg_.max_comm_errors && fault_.empty()) {
      fault_ = "SPI 通信異常が連続した";
    }
    return false;  // 計測値は前回のまま
  }
  comm_err_ = 0;

  for (int b = 0; b < kBoards; ++b) {
    const auto & f = fb[static_cast<std::size_t>(b)];
    st_.status[static_cast<std::size_t>(b)] = f.status;
    st_.board_temp_C[static_cast<std::size_t>(b)] = f.board_temp_cC * 0.01;
    if ((f.status & (kStDrvFault | kStOverCurrent)) && fault_.empty()) {
      fault_ = std::string("基板 ") + static_cast<char>('A' + b) +
        ((f.status & kStOverCurrent) ? " 過電流" : " DRV8962 異常");
    }
    for (int k = 0; k < kChannelsPerBoard; ++k) {
      st_.current_meas[cfg_.map.coil[static_cast<std::size_t>(b)][static_cast<std::size_t>(k)]] =
        f.current_mA[static_cast<std::size_t>(k)] * 1e-3;
    }
  }
  for (std::size_t i = 0; i < cfg_.map.hall_in.size(); ++i) {
    const auto [b, s] = cfg_.map.hall_in[i];
    hall_in_[static_cast<Eigen::Index>(i)] =
      fb[static_cast<std::size_t>(b)].hall_raw[static_cast<std::size_t>(s)] * cfg_.hall_lsb;
  }
  for (std::size_t i = 0; i < cfg_.map.hall_out.size(); ++i) {
    const auto [b, s] = cfg_.map.hall_out[i];
    hall_out_[static_cast<Eigen::Index>(i)] =
      fb[static_cast<std::size_t>(b)].hall_raw[static_cast<std::size_t>(s)] * cfg_.hall_lsb;
  }

  const Mat3 R_prev = st_.R_out;
  if (est_out_.ready()) {
    const auto e = est_out_.estimate(hall_out_, st_.R_out);
    st_.R_out = e.R;
    st_.rms_out = e.rms;
  }
  if (est_in_.ready()) {
    const auto e = est_in_.estimate(hall_in_, st_.R_in);
    st_.R_in = e.R;
    st_.rms_in = e.rms;
  }
  if (cfg_.max_pose_rms > 0.0 && std::max(st_.rms_in, st_.rms_out) > cfg_.max_pose_rms &&
    fault_.empty())
  {
    fault_ = "ホール素子からの姿勢推定の残差が大きい";
  }

  if (dt > 0.0) {
    const Vec3 w_raw = logSO3(st_.R_out * R_prev.transpose()) / dt;
    const double a = dt / (dt + 1.0 / (2.0 * M_PI * cfg_.velocity_cutoff_hz));
    st_.omega += a * (w_raw - st_.omega);
  }
  model_.compute(st_.R_in, st_.R_out, K_);  // 同じ周期の commandTorque() でも使う
  k_valid_ = true;
  st_.torque = K_ * st_.current_meas;
  return true;
}

void Driver::commandTorque(const Vec3 & tau_in)
{
  Vec3 tau = tau_in;
  const double n = tau.norm();
  if (n > cfg_.tau_max) {
    tau *= cfg_.tau_max / n;
  }
  if (!k_valid_) {
    model_.compute(st_.R_in, st_.R_out, K_);
    k_valid_ = true;
  }
  const AllocResult r = alloc_.solve(K_, tau);
  i_cmd_ = r.current;
  st_.torque_cmd = r.torque;
  st_.saturated = r.saturated;
}

void Driver::commandZero()
{
  i_cmd_.setZero();
  st_.torque_cmd.setZero();
}

}  // namespace p190h1
