# Jetson ↔ ドライバ基板 SPI 通信仕様（rev 1）

FPGA（iCE40HX4K）側の実装は、この仕様に合わせてください。Jetson 側の実装は
`src/p190h1_hardware/src/core/protocol.cpp` です。FPGA の試験には、同じファイルの `encodeFeedback()` と `decodeCommand()` が使えます。

## 物理層

| 項目 | 値 |
|---|---|
| モード | SPI モード 0（CPOL=0, CPHA=0）、MSB ファースト、8 bit |
| クロック | 10 MHz（`spi_speed_hz` で変更可） |
| 1 回の転送 | 96 バイトの全二重。CS は 1 フレームの間ずっと Low |
| 周期 | 1 ms ごとに、基板 A → B → C → D の順に 1 回ずつ |
| 割付 | 基板 A = `/dev/spidev0.0`（J12 24 番）、B = `spidev0.1`（26 番）、C = `spidev1.0`（18 番）、D = `spidev1.1`（16 番） |

全二重なので、基板が返す応答は「1 つ前の転送のあとに用意した最新の計測値」です。Jetson は 1 周期遅れの値を使う前提で制御しています。

## 指令フレーム（Jetson → 基板）

多バイトの値はすべてリトルエンディアンです。

| バイト | 内容 |
|---|---|
| 0–1 | マジック `0xA55A` |
| 2–3 | seq（基板ごとに 1 ずつ増える。0xFFFF の次は 0） |
| 4 | flags：bit0 = ENABLE（0 なら全 ch の PWM 停止）、bit1 = CLEAR_FAULT |
| 5 | 予約（0） |
| 6–53 | 電流指令 int16 × 24 [mA]。チャンネル k = J4/J5 のピン対 k（配線図 E-05 の並び） |
| 54–93 | 予約（0） |
| 94–95 | CRC-16/CCITT-FALSE（多項式 0x1021、初期値 0xFFFF、反転なし）。対象はバイト 0–93 |

## 応答フレーム（基板 → Jetson）

| バイト | 内容 |
|---|---|
| 0–1 | マジック `0x5AA5` |
| 2–3 | seq_echo：最後に CRC が正しく受け取れた指令の seq |
| 4–5 | status（下表） |
| 6–53 | 実電流 int16 × 24 [mA]（PWM 中央でサンプルした IPROPI の値） |
| 54–85 | ホール ADC int32 × 8（ADS131M08 の 24 bit を符号拡張した値。枠 0〜7 = J6 の H1〜H8） |
| 86–87 | 基板温度 int16 [0.01 °C] |
| 88–93 | 予約（0） |
| 94–95 | CRC（指令フレームと同じ方式。対象はバイト 0–93） |

### status のビット

| bit | 名前 | 意味 | Jetson の動作 |
|---|---|---|---|
| 0 | DRV_FAULT | DRV8962 の nFAULT が出ている | 異常停止 |
| 1 | OVER_CURRENT | FPGA の過電流遮断（ラッチ。CLEAR_FAULT で解除） | 異常停止 |
| 2 | STO_OFF | STO が切れている | 警告のみ（電流は流れない） |
| 3 | CRC_ERROR | 前に受けた指令の CRC が不一致だった | 通信異常として数える |
| 4 | ENABLED | PWM 出力中 | — |
| 5 | CMD_TIMEOUT | 指令が 5 ms 以上届かず、FPGA が自分で止めた | — |

## FPGA が守ること

- CRC が合わない指令は捨て、前の指令を保持する。ただし 5 ms 指令が来なければ全 ch の電流を 0 にし、CMD_TIMEOUT を立てる。
- 電流指令は ±5000 mA で制限する（DRV8962 の定格）。
- STO が切れたら、指令によらず PWM を止める（ハードウェアでも nSLEEP が落ちる）。

## Jetson が異常と判断する条件

- マジック・CRC の不一致、または seq_echo が前の周期に送った seq と違う。
  これが 4 周期続いたら停止します（`max_comm_errors` = 3 を超えたとき）。
- 応答の status に DRV_FAULT または OVER_CURRENT がある。
