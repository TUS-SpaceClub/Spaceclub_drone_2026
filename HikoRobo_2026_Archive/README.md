# ✈️ HikoRobo 2026 Archive（飛行ロボコン関連アーカイブ）

東京理科大学 宇宙クラブ（2026年度）の**飛行ロボコン（ひころぼ）**および、初期の **MAVLink + BLE 通信プロトタイプ** に関するコード・ツール一式をまとめたアーカイブディレクトリです。

> 2026年度 理大祭 屋内自律ドローンショーの本番システム（2.4GHz ESB 無線・Web GCS・LED同期演出）については、[`../DroneShow_2026/README.md`](../DroneShow_2026/README.md) を参照してください。

---

## ファイル・ディレクトリ構成

| ファイル / ディレクトリ | 内容 |
| :--- | :--- |
| `hikoro-mission-editor.html` | **ひころぼ ミッション・補助員確認用 HTML ツール**（ブラウザで単体動作するミッション設計・確認用UI） |
| `old_gcs.py` | **BLE 版デスクトップ GCS**（`customtkinter` + `bleak` を用いた `DRONE_CONTROL` 画面・HUD/レーダー表示・`flight_logs/` CSV保存） |
| `XIAO_MAVLink_Bluetooth.ino` | **Seeed XIAO nRF52840 用 MAVLink–BLE ブリッジ＆初期自律制御スケッチ** |
| `Spaceclub_drone_show.ino` | 初期の自動旋回テスト用スケッチ |
| `ESP32_MAVLink_Bluetooth.ino` | 初期検証用の BLE UART (`Drone_XIAO_1`) 送信スケッチ |
| `sketch_sep10a.ino` | 検証用テストスケッチ |
| `ble_bidirectional_test.py` | `bleak` を用いた BLE 双方向通信（距離・位置・速度・ACK パケット）の単体テストスクリプト |
| `plot_trajectory.py` | `flight_logs/` に記録された CSV ログから飛行軌跡（XY平面）を描画するスクリプト |
| `prepare_sketch.py` | `XIAO_MAVLink_Bluetooth.ino` と `src/` を `build/XIAO_MAVLink_Bluetooth/` へ切り出して単独ビルド可能にする補助スクリプト |
| `1009.param` | 機体試験時の ArduPilot パラメータファイル |
| `src/` | Arduino 向け MAVLink C ライブラリヘッダ |

---

## 補足（ビルド・実行時の注意）

- **Arduino IDE でのビルド**:  
  このフォルダ直下には複数の `.ino` ファイルが混在しているため、そのまま開くと複数定義エラーになります。`XIAO_MAVLink_Bluetooth.ino` をコンパイルする場合は `python prepare_sketch.py` を実行し、生成された `build/XIAO_MAVLink_Bluetooth/XIAO_MAVLink_Bluetooth.ino` を Arduino IDE で開いてください。
- **Python 依存ライブラリ（BLE GCS / 軌跡プロット）**:  
  `old_gcs.py` / `ble_bidirectional_test.py` では `bleak`・`customtkinter`、`plot_trajectory.py` では `pandas`・`matplotlib` を使用します。
