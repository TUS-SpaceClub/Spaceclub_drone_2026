# Spaceclub Drone Show 2026

🌐 **日本語** | [English](README_en.md)

**GPSなし環境で完結する、屋内自律ドローンショーシステム**

東京理科大学 宇宙クラブ（2026年度 理大祭出展企画）で開発した、屋内自律ドローンショーの機体制御ファームウェア・Python地上局・フライトログ解析一式です。

🎥 **実際の動画**: [**理科大生による室内自作ドローンショー｜理大祭2026 宇宙クラブ**](https://youtu.be/7yyFw58-vdY)

![System Architecture](docs/system_connection_simple_ppt.png)

---

## 1. 開発目的・背景

屋外のドローンショーは GPS を前提としていますが、大学の教室（屋内）では GPS が受信できません。  
本プロジェクトでは以下を開発しました。

1. **屋内での自律飛行**: オプティカルフローセンサ（`PMW3901`）と ToF LiDAR（`VL53L0X`）を積んだ `MATEKSYS 3901-L0X` で位置・高度を推定し、`ArduPilot` と `Seeed XIAO nRF52840 Sense` を組み合わせて屋内で自律飛行を行います。
2. **音楽に合わせて光る LED 演出**: 機体に搭載した `WS2812B`（16灯）を音楽に合わせて光らせます。
3. **観客スマホへのリアルタイム3D配信**: 観客が自分のスマートフォンから、機体のリアルタイム3D軌跡を見られる配信を作りました。

---

## 2. システム構成

| 区分 | 構成要素 | 役割 |
| :--- | :--- | :--- |
| **機体** | `Seeed XIAO nRF52840 Sense`, `ArduPilot (MicoAir405v2)`, `MATEKSYS 3901-L0X`（`PMW3901` + `VL53L0X`）, `WS2812B`（16灯） | 自律飛行の制御（C++/Arduino）、`LOITER / ALT_HOLD / LAND` 制御、LED 演出 |
| **無線・地上局** | `2.4GHz ESB 無線`, `Python`（`aiohttp` + `WebSocket`）, `HTML5` 3Dモニター, CSVログ | コマンド送信・`10Hz` テレメトリ受信、3D軌跡表示、フライトログ保存 |
| **観客スマホ配信** | `Cloudflare Tunnel`, `Cloudflare Workers`, 閲覧専用 3D 画面 | 地上局を HTTPS 公開し、固定QRコードから最新URLへリダイレクトして表示 |
| **安全対策** | `CH6 手動介入`, `FlowQual 監視`, `XIAO側 1.45〜1.75m 境界引き戻し` | プロポ操作での手動復帰、暗所対策、2日目に現地追加した境界引き戻し（後半3フライトで稼働） |

---

## 3. ディレクトリ構成

```text
DroneShow_2026/
├── arduino/      # 機体側ファームウェア (XIAO nRF52840)
├── gcs/          # Python地上局 (drone_show_web_gcs.py), 3D画面, フライトログ
├── parameter/    # ArduPilot パラメータ設定
└── docs/         # 構成図・資料
```

---

## 4. セットアップと起動方法

### 必要なもの
- Python 3.10 以上
- 依存パッケージ（`gcs/requirements.txt` を参照）

### インストール
```bash
cd DroneShow_2026/gcs
pip install -r requirements.txt
```

### 起動
```bash
python drone_show_web_gcs.py
```

- 起動後、PC ブラウザで `http://localhost:8080` を開くと地上局画面が表示されます。
- 機体側（`arduino/`）をビルドする場合は、ルート [`README.md`](../README.md) の Arduino IDE 手順を参照してください。

---

## 5. 実施結果（理大祭2026）

2026年11月20日〜21日の理大祭（野田キャンパス）にて、本番ショー（`FULL_SHOW`・高度 `1.0m` 以上）を **計 13 回実施** しました（飛行中 `Armed = 1` の FC フェイルセーフは 0 件）。

- **実際の動画（YouTube）**: [https://youtu.be/7yyFw58-vdY](https://youtu.be/7yyFw58-vdY)
