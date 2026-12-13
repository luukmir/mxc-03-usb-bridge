# MXC-03 USB-I2S Bridge (`mxc-03-usb-bridge`) — STM32F411CE 非同期 USB Audio → I2S Slave ブリッジ

**USB-I2S_Bridge** は、メインのデジタルオーディオミキサー **`MXC-03`（STM32H723ZG）** に対して複数の USB ホスト機器（iPhone / iPad / PC / コンソール機など）を同時接続するための **専用 USB Audio → I2S 変換ブリッジ** です。

STM32F411CEU6（Cortex-M4F @ 96 MHz）上で **UAC 1.0 Asynchronous（非同期）USB スピーカー** として動作し、メイン機（H723）から供給される I2S マスタークロックに完全同期して PCM 音声を転送します。

---

## なぜ独立したサブマイコン（F411）を用意したのか？

1 つのマイコンでは USB デバイスポートが 1 系統に限られるため、本システムでは「1 ホスト＝1 つの軽量な USB-I2S ブリッジ」をモジュール化し、メイン機（H723）の SAI スレーブ入力（`SAI1_A` / `SAI1_B`）へデジタル直結する構成を採っています。

この構成で問題になる **3 つのハードウェア・プロトコル課題** を本ファームウェアで解決しています。

1. **H723 マスタークロックへの非同期 USB 追従（Feedback 制御）**
   - ホスト PC / スマホの USB クロック（1 ms SOF）と H723 のオーディオクロック（48 kHz）には必ず微小な周波数差（数十〜数百 ppm）があり、放置すると数分ごとにバッファのオーバーラン／アンダーラン（プチノイズ）が発生します。
   - 本機は H723 から供給される I2S の WS（LRCLK, 48 kHz）を **`TIM3`（External Clock Mode 1）** で直接カウントし、USB RX 32 フレーム（32 ms）ごとに正確な実測レートを算出＋リングバッファ残量トリムを加算して、USB Feedback Endpoint (`0x81`, 10.14 固定小数点) 経由でホストへ送信レートを動的制御させます。
   - USB スタックには **TinyUSB（v0.21.0, DWC2）** を採用し、`SET_INTERFACE(1, 1)` での即時 Feedback プライミングと `bRefresh = 0`（1 ms 周期）によるフレーム同期により、厳格な **Apple（macOS / iOS）** および **Windows** の両方で初回再生から安定動作します。また `tud_suspend_cb` / `tud_umount_cb` でストリームとバッファをクリーンにリセットします。
2. **Feedback 非対応ホスト向けソフトウェア ASRC ＋ 2 段階ハイブリッド自動判別（Nintendo Switch / PS4 対応）**
   - Nintendo Switch や PS4 などのコンソール機は UAC 1.0 の Explicit Feedback EP (`0x81`) を一切ポーリングしないか、返した値を無視して固定 48 kHz（192 B/ms）で送り続けます。
   - 本機は **`AudioResampler`**（`audio_resampler.hpp/.cpp`）を搭載し、ホストの Feedback 挙動を 2 段階で自動判別します：
     - **PC / Apple（Feedback 対応）**: `EP 0x81 DataIn` が 4 回以上成立したら `FeedbackLocked` にロックし、**リサンプリングを通さないビットパーフェクト・バイパス** を維持します。
     - **コンソール機（Feedback 非対応）**: 200 パケット受信しても `fbAckCnt == 0` なら `AsrcNoFbPoll`（Stage 1 検知）、あるいはポーリングしつつもバッファ偏差 `|err| > 224 frames` かつ 100 ms 毎の収束判定で戻ってこない状態が 400 ms 継続したら `AsrcFbIgnored`（Stage 2 フォールバック、OS バースト誤爆防止付き）へ自動移行し、**臨界減衰 PI 制御 ＋ 16-tap ポリフェーズ Windowed-Sinc FIR（Kaiser 窓 β=8.5, 64 相＋相間線形補間）によるソフトウェア ASRC** でクロック差（±1.5% / ±15,000 ppm 対応）をリアルタイム吸収します。
   - Bypass 中も履歴リングを更新して中心タップを揃える設計により、モード切替時も 1 サンプルの重複・欠落がない **クリックレス遷移** を実現しています。さらに `AsrcNoFbPoll` 確定後は `EP 0x81` の再投入を停止し、無用な `IsoINIncomplete` アボートを根絶しています。
   - 通電したままコンソール機 ↔ iPhone / PC へケーブルを繋ぎ替えても、`SET_INTERFACE` / USB リセット時に即座に `Detecting` へ戻るため自動で適切な同期方式へ切り替わります。
3. **I2S Slave TX 起動時のフレーム・ビットずれ防止（LinkSync ハンドシェイク）**
   - I2S Slave モードはマスター側クロック稼働中に DMA を開始すると、チャンネル反転やビットシフトによる爆音ノイズが起きることがあります。
   - 本機はロック確立まで L/R 独立の同期用ダミーパターン（L: **`0x96A5`** / R: **`0x5A69`**）を送出し、H723 側でビットずれ・L/R 反転がないことを確認して `H723_READY_IN` (`PA1`) が High になるまで待機します。一定回数（32 ブロック）ロックしない場合は READY を 2 ms Low 保持しつつ自動で I2S DMA をリスタートして位相を再整列し、ロック確立後にのみ USB 音声を送出します。

---

## システム内での位置づけ・信号フロー

```mermaid
flowchart LR
    Host["USB ホスト<br/>(iPhone / iPad / Mac / Windows / Console)"]

    subgraph F411["USB-I2S_Bridge (STM32F411CE @ 96 MHz)"]
        USB["USB_OTG_FS (TinyUSB / UAC 1.0 Async)<br/>EP 0x01 OUT: 48kHz 16bit Stereo<br/>EP 0x81 IN: 10.14 Feedback (1ms)<br/>Feature Unit: Mute / Volume (Master)"]
        TIM3["TIM3 (Ext Clock 1)<br/>LRCLK 48kHz エッジ計測<br/>32 フレームごとに IIR 算出"]
        RB["AudioRingBuffer<br/>(Lock-Free, 2048 samples = 1024 frames)<br/>半分(512 frames)で読み出し開始"]
        ASRC["AudioResampler (自動判別 + ASRC)<br/>FB対応: ビットパーフェクト・バイパス<br/>FB非対応: 16-tap ポリフェーズ FIR + PI制御 (±1.5%)"]
        VOL["音量カーブ & 飽和処理<br/>-80..+6 dB / gamma 0.65 / Q15"]
        SYNC["LinkSync ステート制御<br/>未ロック時: 0x96A5/0x5A69 送出 & DMA 自動リトライ"]
        I2S["I2S1 (SPI1, Slave TX)<br/>16-bit extended / DMA2 Stream2 Circular"]
    end

    H723["メイン機: MXC-03 (STM32H723ZG)<br/>SAI4 Master Clock / SAI1_A Slave RX"]

    Host <-->|"USB Audio OUT + Feedback IN"| USB
    USB -->|"rxBufferWrite (ロック後)"| RB --> ASRC --> VOL --> SYNC --> I2S
    I2S -->|"I2S1_SD (PB5) + F411_READY_OUT (PA2)"| H723
    H723 -->|"WS(LRCLK) / CK(BCLK) + H723_READY_IN (PA1)"| I2S
    H723 -.->|"WS(LRCLK) 分岐入力"| TIM3 -.->|"実測クロックレート"| USB
```

---

## ハードウェア・ファームウェア仕様

| 項目 | 仕様（実コード準拠） |
|---|---|
| **MCU** | STM32F411CEU6（Cortex-M4F、Flash 512 KB / SRAM 128 KB） |
| **システムクロック** | **96 MHz**（HSE 25 MHz → PLL: M=25, N=192, P=2, Q=4 → USB 48 MHz） |
| **USB スタック / 規格** | **TinyUSB v0.21.0（DWC2）** / UAC 1.0 Asynchronous（48 kHz / 16-bit / Stereo、Full-Speed、`Product: "MXC-03 Sub"`、STM32 96-bit 固有 UID シリアル） |
| **USB Feedback 仕様** | EP `0x81` ISO IN（3 byte, 10.14 固定小数点, `bInterval = 1`, `bRefresh = 0` = 1 ms）<br/>- 計測窓: 32 RX フレーム (32 ms) ごとに `TIM3->CNT` 差分から IIR 算出（異常値ガード `1408..1664`、出力 `[47kHz, 49kHz]` クランプ）<br/>- バッファ残量トリム: 目標 `512 frames` からの偏差補正（リングバッファ `isReady` 時のみ有効） |
| **USB 音量・ミュート** | Feature Unit によるホスト音量・ミュート制御に対応（Master 制御 + `0xFF` 一括指定互換）<br/>- 範囲: `-80 dB .. +6 dB`（`0.5 dB` ステップ、1/256 dB 表現）<br/>- ガンマ `0.65` のカーブ補正で聴感上の操作性を改善し、Q15 固定小数点乗算＋int16 飽和演算で適用 |
| **I2S 出力** | `SPI1 / I2S1`: **Slave TX**, Philips Standard, **16-bit Extended**（32-bit フレーム中 16-bit データ）, 48 kHz<br/>- `DMA2_Stream2` Circular モード（ダブルバッファ: 48 frames × 2 = 1 ms 周期割込） |
| **リングバッファ** | `AudioRingBuffer<int16_t, 2048>`（`std::atomic` ロックフリー、1024 ステレオフレーム ≒ 21.3 ms）<br/>- 半分（512 フレーム ≒ 10.7 ms）到達で `isReady_ = true`、アンダーラン時は無音補完＆再プリバッファ |
| **ソフトウェア ASRC & 自動判別** | `AudioResampler::Controller`（`audio_resampler.hpp/.cpp`、HAL/USB スタック非依存）<br/>- 2 段階自動判別: `Detecting (0)` → `FeedbackLocked (1)`（`fbAck >= 4`、バイパス）／`AsrcNoFbPoll (2)`（200 pkt 無応答）／`AsrcFbIgnored (3)`（`|err| > 224` かつ 100 ms 窓で非収束が 400 ms 継続）<br/>- 補間カーネル: `AudioResampler::Kernel` 分離設計（**Stage 2: 16-tap ポリフェーズ Windowed-Sinc FIR [Kaiser 窓 β=8.5, 64 相＋線形補間, 4,160 B Flash]**、phase 0 クロネッカーデルタでクリックレス遷移）<br/>- PI 制御: 臨界減衰（`Kp = 1.3e-4`, `Ki = 2.0e-7 / ms`）、追従範囲 `±1.5%`（`[0.985, 1.015]`） |
| **割り込み優先度** | NVIC PriorityGroup 4: `OTG_FS_IRQn (1)` > `DMA2_Stream2_IRQn (2)` > `SysTick (15)`（I2S DMA 内 ASRC 処理が USB ISO OUT 受信を遅延させない階層） |
| **開発言語・環境** | C++14（アプリ・USB Audio・リングバッファ・ASRC・音量計算）+ C11（HAL / TinyUSB）、STM32CubeIDE 1.17.0 |

---

## ピン割り当て（CubeMX / `stm32f4xx_hal_msp.c` 準拠）

| 機能 | ペリフェラル | ピン | 接続先（`MXC-03` 側など） |
|---|---|---|---|
| **USB Audio** | `USB_OTG_FS` | `PA11` (`DM`), `PA12` (`DP`), `PA8` (`SOF`) | USB ホスト（スマホ / PC / コンソール） |
| **I2S Slave TX** | `SPI1 / I2S1` | `PA15` (`WS` / LRCLK), `PB3` (`CK` / BCLK), `PB5` (`SD` / Data Out) | H723 `SAI4_FS_A` (`PE4`), `SAI4_SCK_A` (`PE5`), `SAI1_SD_A` (`PD6`) |
| **LRCLK 周波数計測** | `TIM3` (Ext Clock 1) | `PB4` (`TIM3_CH1`) | H723 `SAI4_FS_A`（`PA15` と並列接続） |
| **LinkSync 入力** | `GPIO Input (Pull-Down)` | `PA1` (`H723_READY_IN`) | H723 `PF7` (`H723_READY_OUT`) |
| **LinkSync 出力** | `GPIO Output (Push-Pull)` | `PA2` (`F411_READY_OUT`) | H723 `PF8` (`F411_READY_IN`) |

---

## LinkSync 同期シーケンス（F411 ↔ H723）

```mermaid
sequenceDiagram
    participant F411 as USB-I2S_Bridge (F411)
    participant H723 as MXC-03 (H723)

    Note over F411,H723: 起動・再同期時 (gStreamLockAcquired = 0)
    F411->>H723: F411_READY_OUT (PA2) = High
    F411->>H723: I2S1 でダミーパターン (L: 0x96A5 / R: 0x5A69) を連続送出

    alt 32 ブロック以内にロックできない場合 (ビットずれ / L・R反転)
        F411-->>F411: F411_READY_OUT = Low (2ms保持) → HAL_I2S_DMAStop → バッファ再充填 → Transmit_DMA 再開 → High
    end

    H723-->>H723: SAI1_A 受信データで (0x96A5, 0x5A69) が 8 ブロック連続一致を確認
    H723->>F411: H723_READY_OUT (PF7 → PA1) = High
    F411->>H723: ダミー送出を停止し USB 音声ストリームへ切替
    H723-->>H723: 受信ブロックからダミーパターンが完全に抜けたことを確認 → ロック確立 & 20ms フェードイン開始
```

---

## ディレクトリ構成

```text
USB-I2S_Bridge/
├── Core/
│   ├── Inc/
│   │   ├── audio_ring_buffer.hpp   # std::atomic ロックフリー・リングバッファ (2048 samples)
│   │   ├── audio_resampler.hpp     # ソフトウェア ASRC (分離カーネル) + 2段階 Feedback 自動判別 + PI制御
│   │   ├── link_sync.hpp           # I2S LinkSync ハンドシェイク状態管理
│   │   ├── volume_curve.hpp        # UAC 1.0 dB → Q15 ガンマカーブ変換 & 飽和乗算
│   │   ├── tusb_config.h           # TinyUSB 設定 (STM32F4 OTG_FS, UAC 1.0 Speaker + Feedback)
│   │   ├── usb_descriptors.h       # UAC 1.0 インターフェース / EP / Entity ID 定義
│   │   ├── usb_audio_app.hpp       # TinyUSB UAC 1.0 アプリ API & Live Expressions 診断構造体
│   │   ├── usb_hw.h                # STM32F411 OTG_FS ハードウェア初期化
│   │   └── main.h                  # LinkSync GPIO ピン定義等
│   └── Src/
│       ├── main.cpp                # I2S1 DMA 処理、LinkSync、音量適用、TIM3/TinyUSB 初期化、tud_task()
│       ├── usb_audio_app.cpp       # TinyUSB コールバック、TIM3 Explicit Feedback、ASRC・Feature Unit 連携
│       ├── usb_descriptors.c       # UAC 1.0 Speaker + Feedback 記述子 & STM32 UID シリアル生成
│       ├── usb_hw.c                # OTG_FS GPIO (PA8/PA11/PA12)、VBUS 無効設定、NVIC 優先度設定
│       ├── audio_resampler.cpp     # 16-tap ポリフェーズ Windowed-Sinc FIR カーネル、PI ループ、自動判別
│       ├── link_sync.cpp           # LinkSync ロック・再起動ロジック
│       ├── volume_curve.cpp        # 音量カーブ変換実装
│       ├── stm32f4xx_hal_msp.c     # I2S1 / DMA2 / TIM3 の GPIO・クロック設定
│       └── stm32f4xx_it.c          # OTG_FS (tud_int_handler) / DMA2_Stream2 割り込みハンドラ
├── Middlewares/Third_Party/tinyusb/ # TinyUSB v0.21.0 最小セット (DWC2 + UAC 1.0 Audio Device)
├── tests/                           # ホスト C++14 単体テスト (ASan + UBSan)
├── Makefile                         # 独立 ARM ビルド & ホストテスト Makefile
└── USB-I2S_Bridge.ioc               # STM32CubeMX 構成ファイル
```

---

## ビルド・書き込み方法

1. **STM32CubeIDE 1.17.0** で本プロジェクト（`USB-I2S_Bridge`）を開く。
2. `Project → Build All` でビルド。
3. ST-Link で STM32F411CE ボードへ書き込み・実行（`MXC-03` から I2S クロックが供給されると自動で LinkSync が確立し、USB オーディオ再生が可能になります）。

---

## 動作確認済み環境・今後の予定

- **動作確認済みホスト**：
  - **Windows 11 / Apple デバイス（iOS / macOS）**：`FeedbackLocked (mode = 1)` にて初回再生から 4 ms 周期の Explicit Feedback 同期＋ビットパーフェクト・バイパス動作を確認済み。
  - **Nintendo Switch**：`AsrcNoFbPoll (mode = 2)` へ自動移行し、EP `0x81` 再投入停止＋ASRC（Stage 2: 16-tap ポリフェーズ Windowed-Sinc FIR）により 0% パケット欠落・オーバーラン/アンダーラン 0 でノイズなし高音質連続再生。
  - **通電ホットスワップ**：Switch 再生 → 通電したまま iPhone へ切替時に `AsrcNoFbPoll (mode = 2)` → `FeedbackLocked (mode = 1)` へ自動復帰することを確認済み。
- **GitHub Actions CI**: 独立 `Makefile` による ARM クロスビルド・`audio_resampler.o` シンボル検証（`__aeabi_d*` / `libm` ゼロ）・ASan/UBSan ホスト C++ ユニットテスト（1–15 kHz SINAD > 80 dB 含む）を自動実行。

---

## ライセンス

- ユーザー実装コード（LinkSync・リングバッファ・音量カーブ・USB Audio Feedback 制御）: BSD 3-Clause（詳細は [LICENSE.md](LICENSE.md) 参照）
- TinyUSB: MIT License（[Middlewares/Third_Party/tinyusb/LICENSE](Middlewares/Third_Party/tinyusb/LICENSE)）
- STM32F4 HAL / CMSIS: STMicroelectronics / ARM の各ライセンスに従います。
