# P190H1 球面 3 自由度関節 — ROS 2 制御ソフト

Jetson Orin Nano Super 上の ROS 2（Humble）から、関節に **角度** または **トルク** の指令を出して動かすためのソフトです。
ros2_control のハードウェアプラグインとして作っているので、標準のコントローラ（ForwardCommandController、JointTrajectoryController）がそのまま使えます。

## しくみ

```
ROS 2 のトピック・アクション
   │  角度 [rad] または トルク [N·m]
   ▼
controller_manager（1 kHz）
   ├ position_controller    … 角度をそのまま目標にする
   ├ trajectory_controller  … 角度を軌道で補間して動かす
   └ effort_controller      … トルク指令
   ▼
P190H1System（このリポジトリの p190h1_hardware）
   read():  SPI で 4 枚の基板と通信 → ホール素子 30 個から入力ロータ・出力ボウルの姿勢を推定
   write(): 角度モードなら姿勢 PD でトルクを計算 → K(姿勢) からコイル 96 本の電流を配分（銅損最小、1 本 1.96 A 以下）
   ▼
SPI 10 MHz × 4 枚（docs/spi_protocol.md） → 各基板の FPGA が 20 kHz で電流制御
```

- **関節の角度**：3 本の関節 `j_x, j_y, j_z` は、出力ボウルの姿勢 R = Rx(j_x)·Ry(j_y)·Rz(j_z) のオイラー角です（URDF の x→y→z 回転関節の連鎖と同じ定義）。
- **トルク**：effort は出力トルクのベース座標 x・y・z 成分 [N·m] です。
- **トルク → 電流**：K = G·(∂Ψ_in/∂θ)ᵀ + (∂Ψ_dir/∂θ)ᵀ を、決定事項どおりオンラインで計算します。Ψ はコイルごとの鎖交磁束で、FEA の結果から当てはめた SO(3) 上の関数（Wigner D と同じ表現力の多項式）です。
- **姿勢推定**：ホール素子の読みと場のモデルから、ガウス・ニュートン法で推定します。起動時は SO(3) 全体を探索して初期姿勢を求めるので、原点出しは要りません。

## 使い方

### ビルド（Jetson、JetPack 6 / Ubuntu 22.04 / ROS 2 Humble）

```bash
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-xacro libeigen3-dev
mkdir -p ~/p190h1_ws && cd ~/p190h1_ws
git clone <このリポジトリ> src/p190h1
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DP190H1_NATIVE=ON
source install/setup.bash
```

### 起動

```bash
# 模擬（実機なし）。合成したモデルで関節の動きを計算する
ros2 launch p190h1_bringup p190h1.launch.py

# 実機
ros2 launch p190h1_bringup p190h1.launch.py mock:=false model_dir:=/opt/p190h1/models \
  hall_in_map:="C5 C6 C7 D0 D1 D2 D3 D4 D5" hall_out_map:="A0 A1 ... C4" \
  gpio_heartbeat:=<線番号> gpio_sync:=<線番号> gpio_drv_en:=<線番号> gpio_nfault:=<線番号>
```

起動直後は `position_controller` が有効で、今の姿勢を保持します。

### 角度で指令する

```bash
# その角度へ直接（PD 制御）
ros2 topic pub --once /position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.2, -0.1, 0.3]}"

# 軌道で補間して動かす（2 秒で目標へ）
ros2 control switch_controllers --deactivate position_controller --activate trajectory_controller
ros2 action send_goal /trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [j_x, j_y, j_z], points: [{positions: [0.2, -0.1, 0.3], time_from_start: {sec: 2}}]}}"
```

### トルクで指令する

```bash
ros2 control switch_controllers --deactivate position_controller --activate effort_controller
ros2 topic pub --once /effort_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 5.0]}"   # z 軸まわり 5 N·m
```

角度・角速度・推定トルクは `/joint_states` に 1 kHz で出ます。
3 本の関節は、同じ種類の指令（全部 position か、全部 effort）でそろえて切り替えてください。

## 実機で動かす前に必要なもの

1. **FEA モデル**（`model_dir` に置く）

   | ファイル | 中身 | 出力数 |
   |---|---|---|
   | `flux_in.txt` | 各コイルの鎖交磁束 Ψ_in(入力ロータの姿勢) | 96 |
   | `hall_in.txt` | HALL_IN の電圧（入力ロータの姿勢の関数） | 9 |
   | `hall_out.txt` | HALL_OUT の電圧（出力ボウルの姿勢の関数） | 21 |
   | `flux_direct.txt`（任意） | 出力への直接項 Ψ_dir(出力の姿勢)。作ったら URDF の `flux_direct_model` に指定 | 96 |

   FEA の結果を `qw,qx,qy,qz,v0,v1,...` の CSV にして、次のコマンドで作ります。

   ```bash
   python3 tools/fit_so3_model.py flux_in.csv --degree 4 --out /opt/p190h1/models/flux_in.txt
   ```

   決定事項どおり 30〜60 姿勢を解き、立方体対称で 24 倍にすると 720〜1440 点になり、4 次（715 特徴）で当てはめられます。
   磁気ギア比の行列 `gear_matrix`（既定値 3·I）も FEA で確認してください。
2. **ホール素子の割付**：HALL_IN_0〜8・HALL_OUT_0〜20 が、どの基板の J6 の何番目（H1〜H8 → 0〜7）につながるか。rev d5 の配線で決めます。未設定のときは仮の割付のまま警告を出します。
3. **GPIO の線番号**：J12 の 29（DRV_EN）、31（SYNC）、32（HEARTBEAT）、33（nFAULT）番ピンの GPIO 線番号を `gpioinfo` で調べて指定します。HEARTBEAT が出ないと IFB のウォッチドッグが切れて K2 が入らないので、運転できません。
4. **SPI の有効化**：`sudo /opt/nvidia/jetson-io/jetson-io.py` で SPI1・SPI3 を有効にし、`/dev/spidev0.*`・`/dev/spidev1.*` が出ることを確認します。
5. **リアルタイム化**：PREEMPT_RT カーネルを推奨します。`ros2_control_node` を SCHED_FIFO で動かし、CPU を 1 つ割り当ててください。

## 主なパラメータ（URDF の `<hardware>` 内）

| 名前 | 既定値 | 意味 |
|---|---|---|
| `mock` | true | true なら模擬（実機に接続しない） |
| `i_max` | 1.96 | コイル 1 本の電流上限 [A] |
| `tau_max` | 50 | トルク指令の大きさの上限 [N·m] |
| `kp` / `kd` | 200 / 4 | 角度モードの PD ゲイン [N·m/rad]・[N·m·s/rad]（x y z 別に 3 つ書いてもよい） |
| `gn_iterations` | 3 | 姿勢推定の 1 周期あたりの反復回数 |
| `max_comm_errors` | 3 | 通信異常が連続してこの回数を超えたら停止 |
| `max_pose_rms` | 0（無効） | 姿勢推定の残差 [V] がこれを超えたら停止 |
| 可動範囲 | ±0.5 rad（仮） | URDF の `lim`。角度指令はこの範囲に制限される |

## 安全

- ソフトが止まる・異常になると、電流を 0 にして ros2_control へ ERROR を返します（コントローラが止まる）。
- Jetson が止まると HEARTBEAT が途絶え、IFB のウォッチドッグ → K2 → 安全リレー K1 → STO と KM1 で、ハードウェア側でも止まります（配線図 E-03）。
- FPGA は 5 ms 指令が来なければ自分で電流を 0 にします（docs/spi_protocol.md）。

## 検証の状況

| 項目 | 状況 |
|---|---|
| 中核部（姿勢推定・電流配分・SPI フレーム・閉ループ） | 単体試験 11 件が通過。合成モデルの模擬プラントで、初期姿勢を教えずに起動し、角度指令 (0.2, −0.15, 0.3) rad に 1.5 秒で 2 mrad 以内に収束 |
| FEA 当てはめツール | Python で当てはめたモデルを C++ で評価し、値が一致することを確認 |
| 計算時間 | 実モデル規模（4 次・715 特徴）で制御側 約 150 µs/周期（開発 PC の Xeon 2.3 GHz）。Jetson では実測が必要。SPI 通信 4 枚分は計算上約 0.31 ms |
| ROS 2 プラグイン・起動ファイル | ROS 2 を入れられない環境で作ったため、**colcon でのビルドは未実施**。Humble の API を模したスタブで構文と起動・モード切替の流れだけ確認した。Jetson で最初にビルドして確認すること |
| 実機 | 未実施（基板・FPGA・FEA モデルが未完成） |

## フォルダ

```
src/p190h1_hardware/     ros2_control プラグイン
  include/.../core/      ROS に依存しない中核部（姿勢推定・電流配分・通信・模擬）
  test/test_core.cpp     単体試験（ROS なしでも cmake だけで回る）
src/p190h1_description/  URDF（ros2_control の設定を含む）
src/p190h1_bringup/      起動ファイル・コントローラ設定
tools/fit_so3_model.py   FEA の結果 → モデルファイル
docs/spi_protocol.md     SPI 通信仕様（FPGA 担当向け）
```

ROS なしで単体試験だけを回すとき：

```bash
cmake -S src/p190h1_hardware -B build && cmake --build build -j && ./build/test_core
```
