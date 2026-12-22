# Spaceclub Drone 2026

🌐 **日本語** | [English](README_en.md)

東京理科大学 宇宙クラブ ドローン班（2026年度）の機体制御ファームウェア・地上局（GCS）・フライトログ解析リポジトリです。

## ディレクトリ構成

| パス | 内容 |
| :--- | :--- |
| [`DroneShow_2026/`](DroneShow_2026/README.md) | **2026年度 理大祭 屋内自律ドローンショー** |
| [`HikoRobo_2026_Archive/`](HikoRobo_2026_Archive/README.md) | **飛行ロボコン関連アーカイブ**（ひころぼ ミッション・補助員確認用HTML、初期BLE/MAVLinkコード、パラメータなど） |
| `prototypes/` | 初期プロトタイプ・資料（`Spaceclub_drone_show.ino`, `XIAO_MAVLink_Bluetooth.ino`, `drone_gcs_ble.py`, `plot_trajectory.py`, `NTM_System_Description_report.html`, `src/`） |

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
3. **ライブラリのインストール**: **BLE を使用する場合は、ライブラリマネージャから `ArduinoBLE` をインストールしてください。**（LED演出を使う場合は `Adafruit NeoPixel` もインストールします）

### 2. ハードウェア配線（FC との UART 接続）
- **XIAO D7 (RX)** ⇔ FC 側 UART **TX**
- **XIAO D6 (TX)** ⇔ FC 側 UART **RX**
- **GND** ⇔ **GND**

FC 側（Mission Planner などのパラメータ設定）では、接続したシリアルポートを以下のように設定します（`1014_2_success.param` の例）：
- `SERIAL2_PROTOCOL = 2`（MAVLink2）
- `SERIAL2_BAUD = 115`（115200 bps）

> **Arduino IDE の注意**:  
> 1つのフォルダに `.ino` ファイルが複数入っているとコンパイルエラーになります。使いたい `.ino` だけを専用フォルダに置いて開いてください。
