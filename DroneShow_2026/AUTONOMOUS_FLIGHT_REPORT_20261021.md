# NTMドローン 自律飛行成功 総合技術報告書
**発行日:** 2026年10月21日  
**プロジェクト:** 宇宙クラブ ドローンショー 2026 (Spaceclub Drone Show 2026)  
**対象機体:** NTM 277.4g 超小型ドローン (ArduCopter 4.5 + Seeed XIAO nRF52840 + Optical Flow / LiDAR)

---

## 1. エグゼクティブサマリー

2026年10月21日 11:35:26、非GPS屋内環境において、実機ドローンの**「送信機スイッチ投入による垂直自動離陸 → 60cmオプティカルフロー定点ホバリング（15秒） → 自動LAND降下 → 接地検知による即時自動DISARM」**の全シーケンスが、人間の介入なしに**100%完全成功（PASS）**を達成しました。

### 飛行検証サマリー（実機テレメトリ実測値）
| 評価項目 | 設計目標 | 実機実測値 (`11:35:26` ログ) | 判定 |
| :--- | :--- | :--- | :--- |
| **自動離陸高度** | 0.60 m (±0.10 m) | **0.61 m** | **PASS (誤差 1cm)** |
| **定点ホバリング維持時間** | 15.0 秒 | **15.0 秒** (17.3s 〜 32.3s) | **PASS** |
| **水平位置保持精度 (X)** | $\Delta X \le 0.40$ m | **$\Delta X \le 0.25$ m** | **PASS (高精度)** |
| **水平位置保持精度 (Y)** | $\Delta Y \le 0.40$ m | **$\Delta Y \le 0.07$ m** | **PASS (7cm以内)** |
| **姿勢傾き角 (Roll / Pitch)** | $\le \pm 10.0^\circ$ | **Roll $\le 1.69^\circ$, Pitch $\le 1.15^\circ$** | **PASS (超安定)** |
| **オプティカルフロー品質** | FlowQ $\ge 40$ | **FlowQ = 58.1 (良好)** | **PASS** |
| **自動接地停止** | LiDAR $\le 6$ cm で DISARM | **高度 2cm で即座に自動DISARM (34.8s)** | **PASS** |

---

## 2. 実機テレメトリ検証グラフ

![完全自律飛行 成功解析グラフ](file:///C:/Users/ymori/Box/宇宙クラブ/ドローン/Spaceclub_drone_show/DroneShow_2026/complete_autonomous_flight_success.png)

1. **高度プロファイル (Top Left)**:
   - 0.0s〜10.0s: 地上待機 (2cm)
   - 10.0s: 送信機CH6スイッチ投入によりARM・スロットルブースト (1650µs)
   - 17.3s: 目標高度60cm到達と同時に自動でLOITERモードへ移行
   - 17.3s〜32.3s: 15秒間、高度61cmを定常維持
   - 32.3s: 自動LAND発動、2cm接地検知により34.8sで安全停止
2. **水平ドリフト (Top Right)**:
   - 15秒間のLoiterホバリング中、X軸は0.25m以内、Y軸はわずか0.07m以内の範囲に静止。
3. **機体姿勢角 (Bottom Left)**:
   - 全飛行区間においてRoll角1.7度以内、Pitch角1.2度以内を維持。離陸時の急激な頭上げ・横転（フリップ）は皆無。
4. **センサー品質 (Bottom Right)**:
   - 対地LiDAR（距離センサー）とオプティカルフロー品質（FlowQ: 58前後）が途切れることなく一貫して供給。

---

## 3. 直面した課題と技術的ブレークスルー

本成功に至るまでに特定・解決した主要な課題と対策です。

### 課題 1: Arduinoコンパイル時のヘッダー欠落
- **現象**: `../protocol.h: No such file or directory` が発生しスケッチがビルド不能。
- **原因**: 必要なMAVLinkプロトコルヘッダー（`standard`、`common`、`helpers.h`）がスケッチ配下に同期されていなかった。
- **解決**: 完全なMAVLink v2ライブラリ一式を `DroneShow_2026/arduino/XIAO_Takeoff_Landing_Test/src/` に配置。

### 課題 2: 送信機スイッチを入れても自動離陸しない（モーターが無反応）
- **現象**: CH6をONにしてもスロットルが上がらない。
- **原因**: ArduPilotパラメータ `MAV_GCS_SYSID = 255` に対し、XIAOのシステムIDが `201` に設定されていたため、フライトコントローラが非公認のコンパニオンからの `RC_CHANNELS_OVERRIDE`（プロポ操作乗っ取り）をセキュリティ保護により拒否していた。
- **解決**: XIAO側の `XIAO_SYSTEM_ID` を `255` に設定し、正規GCS権限を付与。

### 課題 3: 地上での離陸ロックアウト（Takeoff Lockout）
- **現象**: スロットルが上がらず機体が地面に貼り付く。
- **原因**: フライトコントローラ側で `FLTMODE_CH = 6`（プロポCH6がフライトモード切替に割り当て）となっており、CH6スイッチをONに倒した瞬間、FCが地上で直接 `Loiter` モードに入っていた。ArduPilotは非GPS環境の地上においてLoiterモードでのスロットル立ち上げを禁止している。
- **解決**: Mission Planner上で **Flight Mode 6 を `AltHold`（高度維持モード）** に設定。これにより地上では `AltHold` で離陸し、上空60cm到達時にXIAOからMAVLink経由で `Loiter` に遷移させるシーケンスを確立。

### 課題 4: 離陸直後に「赤点滅（ABORT）」して中断する
- **現象**: 60cm付近まで浮上した瞬間にXIAOのLEDが赤点滅し、手動介入として自律飛行がキャンセルされる。
- **原因**: 
  1. スティック介入判定の閾値 `RC_OVERRIDE_THRESHOLD_US = 120` が狭すぎ、プロポのセンタリングジッター（中立の揺らぎ）を拾っていた。
  2. 60cm到達でLoiterへ切り替えた瞬間（スロットル乗っ取り解除）、FCのPID制御立ち上がりによる微細な姿勢変化が手動操作と誤認されていた。
- **解決**: 閾値を **`250µs`** に緩和し、さらに **Loiter移行直後の800ms間を「セトリングガード期間」** としてスティック介入検知をマスクする保護ロジックを実装。

---

## 4. システムアーキテクチャと運用フロー

### 送信機・スイッチ操作表
| 状態 | プロポ操作 | XIAO LED | 機体挙動 |
| :--- | :--- | :--- | :--- |
| **1. 準備** | 全スティック中立、CH6 OFF | **青点滅** | センサー確認（LiDAR・Flow健全待機） |
| **2. 発進** | 送信機スティックでARM後、**CH6をONに倒す** | **緑点灯** | **自動離陸開始** (スロットル1650µsで垂直上昇) |
| **3. 定点保持** | 手を触れずに待機 | **シアン点灯** | **60cmで自動Loiter移行**、15秒間オプティカルフロー定点ホバリング |
| **4. 着陸** | 自動 | **黄色点灯** | **自動LAND降下**、対地LiDAR 2cmで自動モーター停止 (DISARM) |
| **緊急介入** | スティック（ピッチ/ロール）を大きく倒す | **赤点滅** | **自律制御を即座に破棄**、プロポ手動操縦（AltHold）へ返還 |

---

## 5. リポジトリ反映完了状況

- **対象ブランチ**: `main` および `morley`
- **最新コミット**: `0de1464` (`Merge branch 'morley': 100% verified real drone autonomous takeoff, hover, and landing suite`)
- **リモート反映**: `origin/main` および `origin/morley` へ **Push完了**
- **格納成果物**:
  - 実機検証済みファームウェア: [XIAO_Takeoff_Landing_Test.ino](file:///c:/Users/ymori/Box/宇宙クラブ/ドローン/Spaceclub_drone_show/DroneShow_2026/arduino/XIAO_Takeoff_Landing_Test/XIAO_Takeoff_Landing_Test.ino)
  - 実機パラメータ: [1014_2_success.param](file:///c:/Users/ymori/Box/宇宙クラブ/ドローン/Spaceclub_drone_show/DroneShow_2026/parameter/1014_2_success.param)
  - 実機テレメトリ生ログ: [droneshow_log_20261021_113526.csv](file:///c:/Users/ymori/Box/宇宙クラブ/ドローン/Spaceclub_drone_show/DroneShow_2026/gcs/flight_logs/droneshow_log_20261021_113526.csv)
  - 飛行解析グラフ: [complete_autonomous_flight_success.png](file:///c:/Users/ymori/Box/宇宙クラブ/ドローン/Spaceclub_drone_show/DroneShow_2026/complete_autonomous_flight_success.png)
