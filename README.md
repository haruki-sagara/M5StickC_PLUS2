# M5StickC PLUS2 調査メモ

> このフォルダのオリジナルファームウェア（StickBase）については [FIRMWARE.md](FIRMWARE.md) を参照してください。

調査日: 2026-12-15  
主な出典: M5Stack 公式ドキュメント、GitHub（m5stack/M5StickCPlus2、m5stack/M5Unified）、スイッチサイエンスの商品ページ。各URLは末尾の「出典」にまとめています。

> 注意: 本メモはWebページを読んでまとめたもので、実機での動作確認はしていません。「要確認」と書いた項目は、出典どうしで内容が食い違っているか、一次情報で確かめられなかったものです。

---

## 1. 概要

| 項目 | 内容 |
|---|---|
| 正式名 / SKU | StickC-Plus2 / **K016-P2** |
| 発売 | 2023年12月（v2。M5StickC PLUS の後継） |
| 国内価格 | スイッチサイエンスで税込 4,180円（調査時点の表示） |
| 販売状況 | スイッチサイエンスでは**最終生産終了・在庫限り**。後継機は **M5StickS3**（第7章） |
| 開発環境 | UiFlow1 / UiFlow2 / Arduino IDE / ESP-IDF / PlatformIO |

## 2. ハードウェア仕様

| 項目 | 仕様 |
|---|---|
| SoC | ESP32-PICO-V3-02（デュアルコア、最大240MHz） |
| Flash / PSRAM | 8MB / 2MB（Quad） |
| 無線 | Wi-Fi 2.4GHz（3Dアンテナ）、Bluetooth（ESP32の機能） |
| ディスプレイ | 1.14インチ カラーTFT 135×240、ドライバ ST7789V2 |
| IMU | MPU6886（6軸: 3軸加速度＋3軸ジャイロ）I2C 0x68 |
| RTC | BM8563　I2C 0x51 |
| マイク | SPM1423（PDM） |
| ブザー | パッシブブザー |
| 赤外線 | IR送信LED（受信はなし） |
| LED | 赤LED（IRと同じ G19 を共有）、緑LED（スリープ表示用・プログラムからは制御不可） |
| ボタン | A / B / C（Cは電源・WAKE兼用） |
| バッテリ | 200mAh @3.7V リチウムポリマー |
| 電源管理IC | **なし**（PLUSのAXP192は廃止）。電源の保持は GPIO4（HOLD）で行う |
| USB | Type-C、USB-UARTブリッジは **CH9102** |
| 入力 | 5V @500mA |
| 拡張 | HY2.0-4P（Grove互換。I2C/I/O/UART）×1、上部ピンヘッダ（G0, G25/G26, G36, G32, G33 など）。HAT・Unitシリーズに対応 |
| 外形 / 重量 | 48.0 × 24.0 × 13.5mm / 16.7g |
| ケース | プラスチック（PC） |
| 動作温度 | 公式ページに記載なし（要確認） |

## 3. ピンアサイン

| 機能 | GPIO |
|---|---|
| ボタンA | G37 |
| ボタンB | G39 |
| ボタンC（電源/WAKE） | G35 |
| 電源保持 HOLD | **G4** |
| バッテリ電圧（ADC） | G38 |
| ブザー | G2 |
| IR送信 / 赤LED | G19（共有） |
| LCD MOSI / CLK / DC / RST / CS / BL | G15 / G13 / G14 / G12 / G5 / G27 |
| マイク CLK / DATA | G0 / G34 |
| 内部I2C（IMU・RTC） SDA / SCL | G21 / G22 |
| HY2.0-4P（Grove）ポート | 黒=GND、赤=5V、黄=G32、白=G33 |

注意:
- マイクの CLK（G0）は、上部ヘッダに出ている G0 と同じピンです。マイクを使うとき、G0 は別の用途に使えません。
- IRを送信すると赤LEDも同時に光ります（同じピンのため）。
- 上部ヘッダの G25/G26 と G36 の関係（同じピンを共有しているか）は、今回読んだページでは確かめられませんでした。使う前に回路図で確認してください（要確認）。

## 4. 電源の入れ方・切り方（PLUSから大きく変わった点）

PMIC（AXP192）が無くなったので、電源は「GPIO4（HOLD）をHIGHにして保持する」方式になりました。

- **電源ON**: ボタンCを2秒以上長押し、またはRTCのタイマー割り込みで起動。
  - **起動したら、プログラムの最初で HOLD（G4）を HIGH にしてください。** HIGHにしないと電源が切れます（M5Unified / M5StickCPlus2 ライブラリの `begin()` が実装上この処理を行います）。
- **電源OFF**:
  - USBを外した状態でボタンCを6秒以上長押し。
  - プログラムから HOLD（G4）を 0 にする（`StickCP2.Power.powerOff()` / `M5.Power.powerOff()`）。
- **USBをつないでいる間は完全には切れません。** ボタンC 6秒長押しで画面が消えてスリープするだけです。
  → 消費電流（ディープスリープ時など）は、USBを外してバッテリだけの状態で測ってください。
- PC側でポートが認識されないとき（C-to-Cケーブルなど）: ケーブルを抜く → ボタンCを長押しして緑LEDが点くまで待つ（電源OFF）→ もう一度つなぐ。

## 5. M5StickC PLUS との違い

| 項目 | PLUS | PLUS2 |
|---|---|---|
| SoC | ESP32-PICO-D4 | ESP32-PICO-V3-02 |
| 電源管理 | AXP192 | なし（GPIO4 HOLD 方式） |
| バッテリ | 120mAh | 200mAh |
| メモリ | 520KB SRAM + 4MB Flash | 2MB PSRAM + 8MB Flash |
| USB-UART | CH552 | CH9102 |
| 本体色 | 赤みがかったオレンジ | 黄色みがかったオレンジ |
| IR | G9 | G19 |
| LED | G10 | G19（IRと共有） |
| LCD DC / RST | G23 / G18 | G14 / G12 |
| ボタンC | 普通のボタン | G35（WAKE兼用） |
| バッテリ電圧 | AXP192 経由 | G38（ADC） |
| 電源ON/OFF | 1回押しでON、2回押しでOFF | 2秒長押しでON、6秒長押し（またはG4=0）でOFF |

PLUS向けのコード（AXP192を使うもの、`M5StickCPlus` ライブラリ）はそのままでは動きません。ピン番号も変わっているので、移植するときは書き直しが必要です。公式によると、Wi-FiとIRの電波の強さは改善されています。

## 6. 開発環境

### Arduino IDE
1. 「ファイル > 環境設定 > 追加のボードマネージャのURL」に次を追加します:
   `https://static-cdn.m5stack.com/resource/arduino/package_m5stack_index.json`
2. ボードマネージャで「M5Stack」を検索してインストールします。
3. 「ツール > ボード > M5Stack > **M5StickCPlus2**」を選びます。
4. ライブラリマネージャで `M5StickCPlus2` をインストールします。依存ライブラリを聞かれたら「Install All」を選びます（M5Unified、M5GFX などが入ります）。
5. USBドライバ（CH9102）をインストールします: [Windows用](https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/drivers/CH9102_VCP_SER_Windows.exe) / [macOS用 v1.7](https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/drivers/CH9102_VCP_MacOS_v1.7.zip)
6. 書き込みがタイムアウトしたり「Failed to write to target RAM」と出たりしたら、ドライバを入れ直してください。

### PlatformIO（公式ページに載っている設定）
```ini
[env:m5stickc_plus2]
platform = espressif32@6.7.0
board = m5stick-c
framework = arduino
upload_speed = 1500000
monitor_speed = 115200
build_flags =
    -DBOARD_HAS_PSRAM
    -mfix-esp32-psram-cache-issue
    -DCORE_DEBUG_LEVEL=5
lib_deps =
    M5Unified=https://github.com/m5stack/M5Unified
```

### ライブラリの選び方
- `M5StickCPlus2`（v1.0.2）は M5Unified の上に作られた薄いラッパーです。オブジェクト名は `StickCP2`。
- ただし GitHub の README では、このライブラリは**非推奨（deprecated）**とされ、「M5GFX と M5Unified を使うこと」と案内されています。公式ドキュメントのArduino入門ページは、まだ `M5StickCPlus2` を使う手順のままです（出典の間で食い違っています）。
- **これから作るなら M5Unified（`#include <M5Unified.h>`、`M5.` で呼び出す）を使うのがおすすめです。** 後継機の StickS3 も M5Unified で動くので、コードをそのまま使い回しやすくなります。

### 主なAPI（M5Unified。M5StickCPlus2 では `M5.` を `StickCP2.` に読み替え）
```cpp
auto cfg = M5.config();
M5.begin(cfg);                 // 電源保持（G4）を含めて初期化する
M5.update();                   // loop() のたびに呼ぶ（ボタンの状態を更新）
M5.BtnA.wasPressed();          // ボタンA/B（PWR = ボタンC）
M5.Display.println("hello");   // 画面表示（M5GFX）
M5.Imu.update(); M5.Imu.getImuData();  // IMU
M5.Rtc.getDateTime();          // RTC
M5.Speaker.tone(2000, 100);    // ブザー
M5.Mic.record(...);            // マイク
M5.Power.getBatteryLevel();    // 電池残量の目安 0-100
M5.Power.getBatteryVoltage();  // 電池電圧 mV
M5.Power.timerSleep(5);        // 5秒後に起動（電源が切れ、RTCで起こす。バッテリ駆動時のみ）
M5.Power.powerOff();           // 電源OFF（G4=LOW）
M5.Power.deepSleep(us);        // ESP32のディープスリープ
```
※ `begin` / `wasPressed` / `timerSleep` / `powerOff` は公式のサンプルで、`getBatteryLevel` / `getBatteryVoltage` / `deepSleep` は Power API リファレンスで確認しました。Display / Imu / Rtc / Speaker / Mic の呼び出し方は一般的な M5Unified の書き方で、今回の調査では確かめていません（未検証）。M5Unified の examples（Imu, Rtc, Speaker, Microphone）で確認してください。

### UiFlow
- UiFlow1・UiFlow2 の両方に対応しています（MicroPython ベースのブロックプログラミング）。M5Burner でファームウェアを書き込んで使います。

## 7. 後継機 M5StickS3（参考）

| 項目 | StickC PLUS2 | StickS3（K150） |
|---|---|---|
| SoC | ESP32-PICO-V3-02 | ESP32-S3-PICO-1-N8R8（LX7 240MHz） |
| PSRAM | 2MB | 8MB（Octal） |
| LCD | 1.14" ST7789V2 | 1.14" ST7789P3（どちらも135×240） |
| IMU | MPU6886 | BMI270 |
| 音声 | ブザー＋PDMマイク | ES8311コーデック＋スピーカー1W＋MEMSマイク |
| IR | 送信のみ | 送信＋受信 |
| バッテリ | 200mAh | 250mAh |
| 電源IC | なし | M5PM1 |
| 外形 / 重量 | 48×24×13.5mm / 16.7g | 48×24×15mm / 20g |

StickS3 では、一部のHAT（Hat Mini JoyC、Hat Mini EncoderC、Hat 18650C）が使えません。これから新しく買うなら StickS3 も検討してください。

## 8. 気をつけること・よくあるつまずき

1. **G4（HOLD）をHIGHにし忘れると、起動してすぐ電源が切れます。** ライブラリを使わずに ESP-IDF などで書くときは特に注意してください。
2. **USBをつないでいる間は電源が完全には切れません。** そのため消費電流の測定や `timerSleep` の動作確認は、バッテリだけで行います（`timerSleep` はバッテリ駆動時だけ動きます）。
3. PLUS向けのサンプル（AXP192を使うもの）は動きません。
4. GitHub の issue でよく出ている話題（M5StickCPlus2 リポジトリ）:
   - PWMを初期化すると、再起動するまで画面が真っ暗になる（#9）
   - 画面を完全に消す方法（#8）
   - もっと省電力にしたい（#7、ハードウェア面の改善要望）
   - ボタンCが使えない（#2）
5. 電池の持ちは公式に数字がありません（ネット上の非公式な数字はばらつきが大きいので参考にしないでください）。必要なら実機で測ってください。

## 9. 資料リンク

- 公式製品ページ: https://docs.m5stack.com/en/core/M5StickC%20PLUS2 （日本語版: https://docs.m5stack.com/ja/core/M5StickC%20PLUS2 ）
- 回路図 v0.5: https://m5stack-doc.oss-cn-shenzhen.aliyuncs.com/512/Sch_M5StickC_Plus2_v0.5.pdf
- 製品PDF: https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/static/pdf/static/en/core/StickC-Plus2.pdf
- データシート:
  - ESP32-PICO: https://m5stack-doc.oss-cn-shenzhen.aliyuncs.com/669/esp32-pico_series_datasheet_en.pdf
  - ST7789V: https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/datasheet/core/ST7789V.pdf
  - BM8563: https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/datasheet/core/BM8563_V1.1_cn.pdf
  - MPU6886: https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/datasheet/core/MPU-6886-000193%2Bv1.1_GHIC_en.pdf
  - SPM1423: https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/datasheet/core/SPM1423HM4H-B_datasheet_en.pdf
- Arduino入門: https://docs.m5stack.com/en/arduino/m5stickc_plus2/program
- スリープ/起動のサンプル: https://docs.m5stack.com/en/arduino/m5stickc_plus2/wakeup
- M5Unified Power API: https://docs.m5stack.com/en/arduino/m5unified/power_class
- ライブラリ: https://github.com/m5stack/M5StickCPlus2 / https://github.com/m5stack/M5Unified
- 出荷時ファームウェア: https://github.com/m5stack/M5StickCPlus2-UserDemo （戻し方: https://docs.m5stack.com/en/guide/stickc_plus2/restore_factory ）
- UiFlow2: https://docs.m5stack.com/en/uiflow2/m5stickcplus2/program
- ESPHome: https://devices.esphome.io/devices/m5stack-m5stickc-plus2/
- 機種の比較: https://docs.m5stack.com/en/products_selector/m5stick_compare?select=K016-P2
- 国内販売: https://www.switch-science.com/products/9350
- 後継 StickS3: https://docs.m5stack.com/en/core/StickS3
