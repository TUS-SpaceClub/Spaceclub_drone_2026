# 🛸 Spaceclub Drone Show 2026

**GPSなしの屋内環境で完結する、自律飛行・音楽同期LED・観客スマホ3Dリアルタイム観覧対応 ドローンショーシステム**

東京理科大学 宇宙クラブ（2026年度 理大祭出展企画）で開発した、屋内自律ドローンショーの機体制御ファームウェア・Web地上局（GCS）・フライトログ解析（および事前通信確認用のGazebo SITL初期環境）一式です。

🎥 **実機デモ動画（YouTube）**: [**理科大生による室内自作ドローンショー｜理大祭2026 宇宙クラブ**](https://youtu.be/7yyFw58-vdY)

![System Architecture](docs/system_architecture_2026.png)

---

## 1. 開発目的・背景

屋外のドローンショーは GPS 測位を前提としていますが、**大学の教室（屋内）では GPS が受信できず、安全ネットに囲まれた狭い空間で機体を安定制御する仕組み**が必要になります。  
本プロジェクトでは以下を実現するために、機体制御から地上局・観客向けUIまでを開発しました。

1. **GPSなし・屋内での安全な自律飛行**: `Optical Flow`（光学式移動量センサ）＋ `ToF LiDAR`（対地高度センサ）と `ArduPilot (MAVLink)` を組み合わせ、屋内で自律ホバリング・周回飛行を実行。
2. **音楽同期 LED 演出**: 搭載した `WS2812B`（16灯）を `50fps` で音楽タイムラインと同期発光。
3. **観客スマホへのリアルタイム3D配信**: 会場の観客が自分のスマートフォン（4G/5G回線・Wi-Fi不要）から、機体のリアルタイム3D飛行軌跡を観覧できる体験を提供。

---

## 2. システム構成と使用技術

| レイヤ | 使用技術・構成要素 | 役割 |
| :--- | :--- | :--- |
| **機体制御 (Onboard)** | `Seeed XIAO nRF52840 Sense`, `ArduPilot (MAVLink)`, `Optical Flow + ToF LiDAR`, `WS2812B 16灯LED` | 自律制御・タイムライン同期（C++/Arduino）、`LOITER / ALT_HOLD / LAND` 制御、`50fps` LED演出 |
| **独自無線 & Web地上局** | `2.4GHz ESB 独自無線`, `Python (aiohttp + WebSocket)`, `HTML5 3Dモニター`, `CSVロガー` | 低遅延コマンド送信・`10Hz` テレメトリ受信、予定経路 vs 実飛行軌跡の3D可視化、全フライトデータ自動記録 |
| **観客スマホ配信 (4G/5G)** | `Cloudflare Tunnel`, `Cloudflare Workers`, View-Only 3D Viewer | ローカルGCSを安全にHTTPS公開し、固定QRコードから常に最新URLへリダイレクトして観覧提供 |
| **安全設計・検証 (PDCA)** | `CH6 緊急手動介入`, `FlowQual 監視`, `XIAO側 1.45〜1.75m 境界引き戻し` | プロポ即手動復帰、暗所・床抜け時のフェイルセーフ、2日目ドリフトログを受けた現地改修（後半3フライトで稼働）・離陸PWM最適化 |

---

## 3. ディレクトリ構成と設計判断

```text
DroneShow_2026/
├── arduino/               # 機体側・ESB無線ドングル側ファームウェア (XIAO nRF52840)
├── gcs/                   # Python Web地上局 (drone_show_web_gcs.py), HTML5 3D UI, フライトログ
├── simulation/            # 飛行前のMAVLink通信・状態遷移確認用 Gazebo SITL 初期環境
├── parameter/             # ArduPilot パラメータ設定
└── docs/                  # 構成図・解析画像・まとめ資料
```

### 主な設計判断（Design Rationale）
1. **BLE から `2.4GHz ESB` 独自無線への移行**  
   初期プロトタイプ（リポジトリルートの `drone_gcs_ble.py`）では BLE を使用していましたが、通信遅延や接続安定性・同時演出同期の観点から、`XIAO nRF52840` のハードウェア機能を使った `2.4GHz ESB` 独自無線（`XIAO_DroneShow_ESB`）へ発展させました。
2. **実機ログ解析に基づく `XIAO` 側 `1.45〜1.75m` 境界引き戻し制御（簡易ジオフェンス）の現地実装**  
   ArduPilot 標準のジオフェンス（`FENCE_ENABLE=0`）は使用せず、理大祭2日目のドリフト接近ログ（`155245` Run#1：最大半径 `2.42m` で手動介入）を解析して、`XIAO` 側に離陸原点から `1.45m` 超で引き戻しを開始し `1.75m` で原点復帰を優先する `applyShowGeofence()`（および中盤ホバリング時の原点復帰）を現地実装しました。後半3フライトで実稼働し、完走時の最大半径を `1.67〜1.68m` に抑制しています（あわせて `FlowQual` 監視・離陸PWM `1670 → 1700` 最適化も導入）。
3. **観客向け Web GCS の Read-Only 公開設計**  
   `Cloudflare Tunnel` + `Workers` による 302 リダイレクトで固定QRコード運用を実現しつつ、観客側ブラウザには操作権限を渡さない（View Only）構成としました。

---

## 4. 実験結果・理大祭での実施実績

2026年11月20日〜21日の理大祭（野田キャンパス）において、地上局 CSV ログ（`gcs/flight_logs/droneshow_log_2026112*.csv` 全21本）から確認できた実施結果は以下のとおりです。

- **`FULL_SHOW`（本番ショーパターン・高度 1.0m 以上）実施回数**: **計 13 回**（11/20：6回、11/21：7回）
- **飛行中（`Armed = 1`）の FC フェイルセーフ発生件数**: **全 21 本のログで 0 件**（※地上待機・プロポ電源OFF時 `Armed = 0` の `Failsafe = 1` 記録を除く）
- **標準的なショー飛行時間**: **約 115〜133 秒** / **最大到達高度**: `1.17m 〜 2.16m`

### 実機フライトログ解析（安全設計の判断根拠）
![Flight Log Analysis](docs/flight_analysis_20261121_164913.png)

### 実機映像 × 同時刻推定位置ログ同期（屋内ローカル座標）
[![Synced Flight and Local XY Position — Click to watch on YouTube](docs/synced_preview_16x9.jpg)](https://youtu.be/7yyFw58-vdY)
*▲ 画像クリックで YouTube 実機デモ動画（[https://youtu.be/7yyFw58-vdY](https://youtu.be/7yyFw58-vdY)）が開きます*

---

## 5. セットアップと起動方法（Web GCS）

### 必要な環境
- Python 3.10+
- 依存パッケージ: `aiohttp`, `pyserial` など（`setup_environment.sh` 参照）
- 観客向け外部公開を使う場合: `cloudflared` および `gcs/.env`

### 環境変数（`gcs/.env`）
Cloudflare Workers による固定QRコード自動リダイレクトを利用する場合は、`gcs/.env` に以下を設定してください（※ `.env` は `.gitignore` 対象です）。

```env
CF_ACCOUNT_ID=your_cloudflare_account_id
CF_API_TOKEN=your_cloudflare_api_token
CF_EMAIL=your_cloudflare_email
CF_WORKER_NAME=droneshow
CF_FIXED_URL=https://your-worker.example.workers.dev
```

### 起動コマンド例
```bash
cd DroneShow_2026/gcs
python drone_show_web_gcs.py
```

---

## 6. Notes and Limitations（前提・制約事項）
- **Simulation scope（シミュレーションの位置づけ）**:  
  `simulation/` の Gazebo SITL 環境は、CAD形状と概算の慣性・ロータパラメータを用いて**飛行前の MAVLink 通信・状態遷移を確認するための初期環境**であり、空力特性やオプティカルフロー誤差の厳密なシステム同定は行っていません。軌道追従および制御ゲインのチューニングはすべて実機テストとフライトログ解析に基づいて実施しました。  
  *(The Gazebo SITL setup uses CAD geometry with approximate inertial/rotor parameters to test MAVLink state transitions before flight rather than identified aerodynamics; trajectory and gain tuning were performed directly on hardware.)*

---

## 7. ライセンス・利用上の注意
- 本ディレクトリは東京理科大学 宇宙クラブでの共同開発成果物です。利用・引用の際はチーム規定および各ライブラリのライセンスに従ってください。
