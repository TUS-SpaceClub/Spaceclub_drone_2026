# Spaceclub Drone 2026

東京理科大学 宇宙クラブ ドローン班（2026年度）の機体制御ファームウェア・地上局（GCS）・シミュレーション関連リポジトリです。

## ディレクトリ構成

| パス | 内容 |
| :--- | :--- |
| [`DroneShow_2026/`](DroneShow_2026/README.md) | **2026年度 理大祭 屋内自律ドローンショー**（XIAO nRF52840 / 2.4GHz ESB無線 / Python Web GCS / 観客向け3D配信 / Gazebo SITL初期環境） |
| [`HikoRobo_2026_Archive/`](HikoRobo_2026_Archive/README.md) | **飛行ロボコン関連アーカイブ**（ミッションエディタ、初期BLE/MAVLinkスケッチ、パラメータ設定など） |
| `MAVLink/`, `src/` | Arduino 向け MAVLink v2 Cライブラリヘッダ |
| `Spaceclub_drone_show.ino`, `XIAO_MAVLink_Bluetooth.ino`, `drone_gcs_ble.py` | 初期プロトタイプ（MAVLink–BLE ブリッジ・自動旋回テスト） |

> ドローンショーシステムの詳細・セットアップ・実施実績については [**`DroneShow_2026/README.md`**](DroneShow_2026/README.md) を参照してください。  
> 🎥 **実機デモ動画（YouTube）**: [理科大生による室内自作ドローンショー｜理大祭2026 宇宙クラブ](https://youtu.be/7yyFw58-vdY)

---

## 共通セットアップ（Seeed XIAO nRF52840 / Arduino IDE）

### 1. Arduino IDE の準備
1. **ボード追加**: 「ファイル」＞「基本設定」の「追加のボードマネージャのURL」に以下を追加します。
   ```text
   https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
   ```
2. **ボードのインストール**: ボードマネージャから **Seeed nRF52** をインストールします。
3. **ライブラリのインストール**: 必要に応じてライブラリマネージャから **ArduinoBLE** 等をインストールします。

### 2. ハードウェア配線（FC との UART 接続）
- **XIAO D7 (RX)** ⇔ FC 側 UART **TX**
- **XIAO D6 (TX)** ⇔ FC 側 UART **RX**
- **GND** ⇔ **GND**

※ FC 側（Mission Planner 等）のシリアル設定はプロトコル `MAVLink2 (2)`、ボーレート `115200` を使用します。

> **注意（Arduino IDE の複数 `.ino` ファイル仕様）**:  
> 同一フォルダ内に複数の `.ino` ファイルがあると結合してコンパイルされ、`setup()` / `loop()` の重複エラーになります。使用しないスケッチは別フォルダへ退避するか拡張子を変更してください。
