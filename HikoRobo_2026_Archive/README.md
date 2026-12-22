# HikoRobo 2026 Archive（飛行ロボコン関連アーカイブ）

🌐 **日本語** | [English](README_en.md)

東京理科大学 宇宙クラブ（2026年度）の飛行ロボコン（ひころぼ）と、BLE 通信に関するコード・ツール一式です。

> 2026年度 理大祭の屋内自律ドローンショーについては [`../DroneShow_2026/README.md`](../DroneShow_2026/README.md) を参照してください。

---

## ファイル・ディレクトリ構成

| ファイル / ディレクトリ | 内容 |
| :--- | :--- |
| `hikoro-mission-editor.html` | ひころぼ ミッション・補助員確認用 HTML（ブラウザで開くだけ） |
| `old_gcs.py` | BLE 版デスクトップ地上局（`customtkinter` + `bleak`、CSVログ保存） |
| `XIAO_MAVLink_Bluetooth.ino` | `XIAO nRF52840` 用 MAVLink–BLE 通信・自律制御コード |
| `Spaceclub_drone_show.ino` | 初期の自動旋回テストコード |
| `ESP32_MAVLink_Bluetooth.ino` | BLE 通信テストコード（`Drone_XIAO_1`） |
| `sketch_sep10a.ino` | 動作確認用テストコード |
| `ble_bidirectional_test.py` | BLE 双方向通信のテストスクリプト |
| `plot_trajectory.py` | CSV ログから飛行軌跡（XY平面）を描画するスクリプト |
| `prepare_sketch.py` | `XIAO_MAVLink_Bluetooth.ino` を単独フォルダ（`build/`）にコピーする補助スクリプト |
| `1009.param` | ArduPilot パラメータ設定 |
| `src/` | Arduino 向け MAVLink v2 ライブラリ |

---

## 補足

- **Arduino IDE で開く場合**:  
  このフォルダには `.ino` ファイルが複数入っているため、そのまま開くとビルドエラーになります。`XIAO_MAVLink_Bluetooth.ino` を使う場合は、`python prepare_sketch.py` を実行して生成された `build/XIAO_MAVLink_Bluetooth/XIAO_MAVLink_Bluetooth.ino` を開いてください。
- **Python ライブラリ**:  
  `old_gcs.py` / `ble_bidirectional_test.py` は `bleak`・`customtkinter`、`plot_trajectory.py` は `pandas`・`matplotlib` を使います。
