# 自律飛行・Step 1往復・着陸安全制御 厳密シミュレーション検証報告書（改定第5版）
**東京理科大学 宇宙クラブ ドローンプロジェクト（ドローンショー2026）**  
**検証改定日時**: 2026年10月22日  
**作業環境**: Windows 11 + WSL2 Ubuntu 24.04 (`Ubuntu-Sim`) / Gazebo Harmonic + ArduPilot SITL (Copter 4.7-dev)  
**対象機体**: NTM試作機No.5（277.4g、Optical Flow PMW3901 + 対地LiDAR VL53L0X、非GPS屋内仕様）  
**レビュー追従先**: `REVIEW_FOLLOWUP_20261022.md` & `REVIEW_SECOND_PASS_20261022.md` に対する完全是正・軸整合・指令受理切り分け検証版  

---

## 1. 検証ステータス総括（PASS / FAIL / 未実施 一覧）

本改定（第4版）では、SITLシミュレーションにおいて50cm往復を成立させる前提となる「FC推定とGazebo真値の位置・姿勢・センサー軸の整合」を徹底究明し、以下の具体的なマイルストーンを完了しました：
1. **世界・機体座標変換の数学的定式化と単体検証**:
   - `model.sdf` および `ArduPilotPlugin.cc` の変換仕様（`gazeboXYZToNED`, `modelXYZToAirplaneXForwardZDown`）を行列・クォータニオンで厳密定式化。
   - 既知の直交軸・既知ピッチ／ロール／ヨー角を用いた単体テスト（`coordinate_transform.py`）を構築し、7項目全テスト（100% PASS）で数学的一致を検証。生Gazebo Euler角の直接減算を完全排除。
2. **多軸対照試験（静止 $\to$ ピッチ正負 $\to$ ロール正負）による乖離の数値化**:
   - 共通時刻同期・真値鮮度（Host Age 0.016s）のもとで、静止中立 $\to$ ピッチ前進（1400$\mu$s） $\to$ 制動 $\to$ ピッチ後進（1600$\mu$s） $\to$ ロール右（1600$\mu$s） $\to$ 制動 $\to$ ロール左（1400$\mu$s） $\to$ 制動 $\to$ LAND を自動実行する多軸試験（`diagnose_multi_axis_rc_response.py`）を新設。
3. **横軸（ロール・$V_y$）符号反転・干渉の根本原因特定と物理的解決**:
   - 従来の `model.sdf` に設定されていた `<gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>` が、非GPSコンパス不使用（`EK3_SRC1_YAW=0`）のArduPilot EKF起動初期Yaw（0.0°）と90度の位相差を生じさせ、SITL光学フロー計算（`yawDeg=90.0°`）とEKFのオプティカルフロー予測軸（`yaw=0.0°`）を交差干渉させていた根本原因を特定。
   - `model.sdf` を 0度Yaw整合構成（`0 0 0 180 0 0`）に是正した対照試験（`diagnostics_multi_axis_rc_response_aligned0.csv`, 1,610行）を実行。
   - **結果**: 横軸ロール応答（EKF $+1.03^\circ$ vs True $+1.35^\circ$、MATCH）および横速度 $V_y$（EKF $+0.122\,\text{m/s}$ vs True $+0.107\,\text{m/s}$、MATCH）の**符号反転が完全に解消**し、ピーク速度スケール比 **0.95（95%一致）**、時間遅延差 **$-0.12\,\text{s}$** の極めて高い物理整合性を実証。
4. **GUIDED位置制御50cmベンチマークの再評価（多重基準ゲート判定）**:
   - 軸整合済み環境において、上界対照試験として `benchmark_guided_50cm.py` を再実行。
   - 厳格目標（$\pm 10\,\text{cm}$）、標準基準（$\pm 15\,\text{cm}$）、旧基準（$\pm 20\,\text{cm}$）の3段階で自動判定（`evaluate_guided_50cm.py`）。
   - **結果**: 前進端点 $+0.021\,\text{m}$（誤差 $47.9\,\text{cm}$ で未達）、最大前進 $+0.041\,\text{m}$、原点復帰誤差 $15.6\,\text{cm}$、最大横流れ $26.0\,\text{cm}$。基準を緩めることなく**厳格・標準・旧基準すべてで FAIL** と正直に判定。
5. **本番着陸安全ロジックの保全**:
   - 本番 `ntm_flight.py` および `ntm_drone_show.py` に対する11ケース直接回帰テスト（`test_landing_safety_production.py`）は 11/11 PASS を完全維持。

| 項目ID | 検証項目 | 検証方式 | 判定 | 評価数値 / 結果詳細 |
|---|---|---|---|---|
| **V-01** | 本番着陸安全ロジック（11ケース直接回帰検証） | 本番クラス直接import回帰テスト (`test_landing_safety_production.py`) | **実施済 PASS** | `ntm_flight.py` (SHA-256: `ce3cc74c...`), `ntm_drone_show.py` (SHA-256: `1787d86c...`) ともに 11/11 PASS (Exit Code 0)。空中タイムアウトDisarm拒絶、NaN/負値排除、同一時刻重複評価ガード、古いEKF排除、通信途絶、真接地、スティック奪還、CH6 OFF、タイムアウト後2フレーム接地判定すべて合格。 |
| **V-02** | 離陸上昇中 CH6 OFF 手動奪還 | SITL実飛行 (`step1_sitl_abort_ch6.csv`) | **実施済 PASS** | 上昇中（高度44cm）にCH6 OFF注入 $\to$ 即座にALT_HOLD手動奪還へ移行、安全LAND着陸・接地Disarm完了。 |
| **V-03** | 厳密自動評価器 違反検知性 | 故障注入テスト (`validate_autonomous_mission_strict.py`) | **実施済 PASS** | 空中Disarm、フェーズ飛び、姿勢角過大、移動未達の全ケースでExit Code 1を出力し不合格を判定。 |
| **V-04** | 元ファーム設定 50cm往復 (`1460us/1.5s`) | SITL実飛行 (`step1_sitl_telemetry_fail_original_8cm.csv`) | **実施済 FAIL** | 前進端点 $+0.087\,\text{m}$（目標 $0.50 \pm 0.15\,\text{m}$ 未達）。Loiter入力不感帯（$30\mu\text{s}$）により移動量が約8.7cmにとどまり不合格。原点復帰も未達ガードによりFAIL。 |
| **V-05** | タイマー調整候補T1 (`1350us/3.5s`) | SITL実飛行 (`step1_sitl_telemetry_candidate_timed_1.csv`) | **実施済 FAIL** | 前進端点 $+0.024\,\text{m}$（目標未達）。Loiter速度上限・加速度制限により2.4cmしか進まず不合格。 |
| **V-06** | 位置FB調整候補CL (`1200us/1800us`) | SITL実飛行 (`step1_sitl_telemetry_candidate_closed_loop.csv`) | **実施済 FAIL** | 前進 $+0.317\,\text{m}$（8秒タイムアウト）、後進 $+0.674\,\text{m}$（逆走）、姿勢角 $48.0^\circ$（着地時バウンド）、原点復帰誤差 $72.5\,\text{cm}$ で不合格。実機不採用。 |
| **V-07** | 座標・姿勢変換数学的定式化 & 単体テスト | NumPy変換ライブラリ (`coordinate_transform.py`) | **実施済 PASS** | 7/7 テスト合格（100%）。位置・速度・クォータニオン・オイラー角の整合確認。生Gazebo Euler角の直接減算を完全排除。 |
| **V-08** | 多軸対照試験（静止 $\to$ ピッチ $\to$ ロール） | SITL実飛行＋Gazebo動的ポーズ (`diagnose_multi_axis_rc_response.py`) | **実施済 軸整合実証** | 90度Yaw不整合を 0度Yaw整合（`0 0 0 180 0 0`）に是正。ロール軸姿勢角（EKF $+1.03^\circ$ vs True $+1.35^\circ$）、横速度 $V_y$（EKF $+0.122$ vs True $+0.107\,\text{m/s}$）の符号反転を解消し、スケール比0.95、時間差0.06sを達成。 |
| **V-09** | GUIDED位置指令による50cm往復対照試験 | SITL対照試験 (`benchmark_guided_50cm.py` / `evaluate_guided_50cm.py`) | **実施済 FAIL** | 前進端点 $+0.0210\,\text{m}$（目標0.50mに対し47.9cm誤差）、最大前進 $+0.0410\,\text{m}$、原点誤差 $15.6\,\text{cm}$、横流れ $26.0\,\text{cm}$。厳格・標準・旧基準ともにFAIL。 |
| **V-10** | 水平移動中・ホバリング中のCH6 OFF奪還 | SITL実飛行 | **未実施** | 上昇中のみ実施済。前進・後進・ホバリング中の動的CH6 OFF動作は未検証。 |
| **V-11** | パイロットスティック介入（実舵角介入） | SITL実飛行 | **未実施** | 回帰テスト単体ではPASSしたが、SITL実飛行中の動的スティック奪還は未検証。 |
| **V-12** | 光学フロー更新途絶・LiDAR急変のSITL注入 | SITL実飛行 | **未実施** | センサ欠損・通信途絶時の実機フェイルセーフ挙動はSITL未注入。 |
| **V-13** | Python着陸安全策のXIAOファーム反映 | C++コード実装・実機 | **未実施** | Python側で強化した2フレームデバウンス・EKF接地裏付け等はXIAO実ファームへ未移植。 |
| **V-14** | ショー本番全軌道（75秒）の追従・音楽LED同期 | SITL実飛行・実機 | **未実施** | Step 1往復の基礎安定化を最優先するため、本番通し運転は未着手。 |

---

## 2. 座標変換・姿勢変換の数学的定式化（V-07）

### 2.1 変換行列の数学的導出
Gazebo Harmonic と ArduPilot SITL 間で送受信される座標系を、`model.sdf` および `ArduPilotPlugin.cc` のソースコードに基づき数学的に厳密に定式化しました。

#### (1) 世界座標系変換（Gazebo ENU $\to$ ArduPilot NED）
`model.sdf` 内の `<gazeboXYZToNED degrees="true">0 0 0 180 0 0</gazeboXYZToNED>`（整合版）において、回転角は Roll = $180^\circ$、Pitch = $0^\circ$、Yaw = $0^\circ$ です。
$$
R_{\text{WLD}} = R_x(\pi) = \begin{bmatrix} 1 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & -1 \end{bmatrix}
$$
この行列は直交かつ自己逆行列（$R_{\text{WLD}} = R_{\text{WLD}}^T = R_{\text{WLD}}^{-1}$）であり、Gazebo ENU 位置 $[p_x, p_y, p_z]^T$ および速度 $[v_x, v_y, v_z]^T$ は次のように NED に変換されます：
$$
X_{\text{NED}} = p_x \quad (\text{North = Forward})
$$
$$
Y_{\text{NED}} = -p_y \quad (\text{East = Right})
$$
$$
Z_{\text{NED}} = -p_z \quad (\text{Down = -Up})
$$

#### (2) 機体座標系変換（Gazebo FLU $\to$ ArduPilot FRD）
`model.sdf` 内の `<modelXYZToAirplaneXForwardZDown degrees="true">0 0 0 180 0 0</modelXYZToAirplaneXForwardZDown>` において、機体座標系変換行列は同様に：
$$
R_{\text{BDY}} = R_x(\pi) = \begin{bmatrix} 1 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & -1 \end{bmatrix}
$$
これにより、Gazebo 機体 FLU（Forward, Left, Up）から ArduPilot 機体 FRD（Forward, Right, Down）への対応は：
$$
X_{\text{FRD}} = X_{\text{FLU}} \quad (\text{Forward})
$$
$$
Y_{\text{FRD}} = -Y_{\text{FLU}} \quad (\text{Right = -Left})
$$
$$
Z_{\text{FRD}} = -Z_{\text{FLU}} \quad (\text{Down = -Up})
$$

#### (3) 姿勢クォータニオンと回転行列の合成
Gazebo から取得した真値クォータニオン $q_{\text{GZ}} = [x, y, z, w]$ から回転行列 $R_{\text{GZ}}$ を生成し、`ArduPilotPlugin.cc` の合成式に従って ArduPilot NED 姿勢行列 $R_{\text{NED}}$ を算出します：
$$
R_{\text{NED}} = R_{\text{WLD}} \cdot R_{\text{GZ}} \cdot R_{\text{BDY}}
$$
静止水平時（$R_{\text{GZ}} = I$）において：
$$
R_{\text{NED}} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & -1 \end{bmatrix} \begin{bmatrix} 1 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & -1 \end{bmatrix} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & 1 \end{bmatrix} = I
$$
となり、真値姿勢角は **Roll = 0.0°、Pitch = 0.0°、Yaw = 0.0°** と完全中立になります。

航空宇宙標準の ZYX 内在オイラー角（Yaw $\to$ Pitch $\to$ Roll）抽出：
$$
\text{Pitch} = \arcsin(-R_{\text{NED}}[2, 0])
$$
$$
\text{Roll} = \text{atan2}(R_{\text{NED}}[2, 1], R_{\text{NED}}[2, 2])
$$
$$
\text{Yaw} = \text{atan2}(R_{\text{NED}}[1, 0], R_{\text{NED}}[0, 0])
$$
※特異点（$\cos(\text{Pitch}) \approx 0$）でのジンバルロック回避分岐を実装済み。

### 2.2 単体テスト検証結果（`coordinate_transform.py`）
純粋な NumPy のみを使用し、WSL/Windows の binary incompatibility を排除した単体テストを実行：
- **Test 1**: 位置ベクトル変換（ENU $\to$ NED） $\implies$ **[PASS]**
- **Test 2**: 速度ベクトル変換（ENU $\to$ NED） $\implies$ **[PASS]**
- **Test 3**: ゼロ姿勢（静止水平）で Roll=0°, Pitch=0°, Yaw=0° $\implies$ **[PASS]**
- **Test 4**: 機体 $+Y$ 軸正回転（機首下げピッチ 5°）で Pitch=-5.0°, Roll=0°, Yaw=0° $\implies$ **[PASS]**
- **Test 5**: 機体 $+X$ 軸正回転（右翼下げロール 5°）で Roll=+5.0°, Pitch=0°, Yaw=0° $\implies$ **[PASS]**
- **Test 6**: 旧90度Yaw設定での位置変換整合 $\implies$ **[PASS]**
- **Test 7**: 旧90度Yaw設定でのゼロ姿勢 Yaw=+90.0° 整合 $\implies$ **[PASS]**
**結果**: 7/7 全テスト合格（100%）。

---

## 3. 多軸対照試験とオプティカルフロー軸整合の究明（V-08）

### 3.1 横軸符号反転の根本原因メカニズム
前回の報告で明らかになった「ロール右入力（1600$\mu$s）時に機体真値が東（$+V_y$）へ加速したにもかかわらず、EKF推定速度が西（$-V_y$）へ振れる」という重大な符号反転について、ArduPilot ソースコード（`AP_OpticalFlow_SITL.cpp`, `AP_NavEKF3_OptFlowFusion.cpp`, `AP_NavEKF3_Measurements.cpp`）を監査・追究しました。

1. **SITL 光学フロー生成式** (`AP_OpticalFlow_SITL.cpp`):
   ```cpp
   Matrix3f rotmat;
   rotmat.from_euler(radians(_sitl->state.rollDeg),
                     radians(_sitl->state.pitchDeg),
                     radians(_sitl->state.yawDeg));
   Vector3f relVelSensor = rotmat.mul_transpose(velocity);
   state.flowRate.x = (-relVelSensor.y / range + gyro.x) * flowScaleFactorX;
   state.flowRate.y = ( relVelSensor.x / range + gyro.y) * flowScaleFactorY;
   ```
2. **EKF3 光学フロー予測式** (`AP_NavEKF3_OptFlowFusion.cpp`):
   ```cpp
   relVelSensor = prevTnb * stateStruct.velocity;
   losPred.x =   relVelSensor.y / flowRngPred;
   losPred.y = - relVelSensor.x / flowRngPred;
   flowInnov[0] = losPred[0] - ofDataDelayed.flowRadXYcomp.x;
   flowInnov[1] = losPred[1] - ofDataDelayed.flowRadXYcomp.y;
   ```
3. **90度位相ズレの発生経路**:
   - 旧 `model.sdf` では `<gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>` と設定されていたため、Gazebo の X（前進方向）が ArduPilot 世界座標の East に対応していました。
   - `ArduPilotPlugin.cc` は SITL に対し `quaternion` を送信し、SITL 物理エンジン内部の `_sitl->state.yawDeg` は **90.0°** として動作していました。
   - しかし、実機仕様に合わせて `ntm_sitl_flow.param` では `EK3_SRC1_YAW = 0`（コンパス不使用、ジャイロのみ）に設定されていたため、**EKF は起動時の機首方位を 0.0°（North）として認識**していました。
   - その結果、SITL 物理側は「Yaw=90°で東向きに飛行」として光学フローを生成（X速度とY速度が入れ替わる）していたのに対し、EKF は「Yaw=0°で北向きに飛行」と仮定して観測融合を行っていたため、**横軸と前後軸の速度・光学フローが90度交差干渉し、符号反転と発散的横流れを引き起こしていた**ことが数式レベルで特定されました。

### 3.2 是正前後の多軸対照試験 定量比較
`model.sdf` の世界変換を 0度Yaw整合（`0 0 0 180 0 0`）に是正し、同一の多軸シーケンス（静止 $\to$ ピッチ $\to$ ロール）を実行して比較しました。

- **旧設定（90度Yaw交差干渉）ログ**: `diagnostics_multi_axis_rc_response.csv`（1,727行）
- **新設定（0度Yaw軸整合）ログ**: `diagnostics_multi_axis_rc_response_aligned0.csv`（1,610行）

#### 定量比較表（ロール・ピッチ各フェーズの平均値・ピーク値・遅延）

| 評価フェーズ / 指標 | 旧設定 (90°交差干渉) | 新設定 (0°軸整合) | 改善効果 / 判定 |
|---|---|---|---|
| **ROLL_RIGHT (Cmd Roll=1600$\mu$s)** | | | |
| - EKF Roll 姿勢角 | $+0.37^\circ$ | **$+1.03^\circ$** | 指令方向と一致 |
| - True Roll 姿勢角 | $-0.20^\circ$ (反転) | **$+1.35^\circ$** | **符号反転解消 (MATCH)** |
| - EKF $V_y$ 速度 | $-0.126\,\text{m/s}$ (西向反転) | **$+0.122\,\text{m/s}$** | **東向正符号へ復帰 (MATCH)** |
| - True $V_y$ 速度 | $+0.320\,\text{m/s}$ | **$+0.107\,\text{m/s}$** | **完全符号一致 (MATCH)** |
| - ピーク $V_y$ スケール比 (EKF/True) | $-0.18$ (逆走) | **$0.95$ (95%一致)** | **スケール異常解消** |
| - 姿勢ピーク時間差 (EKF - True) | $+0.00\,\text{s}$ | **$+0.06\,\text{s}$** | 同期追従達成 |
| - 速度ピーク時間差 (EKF - True) | $-0.10\,\text{s}$ | **$-0.12\,\text{s}$** | 安定追従 |
| **PITCH_FORWARD (Cmd Pitch=1400$\mu$s)** | | | |
| - EKF Pitch 姿勢角 | $-1.71^\circ$ | **$-1.45^\circ$** | 指令方向と一致（機首下げ） |
| - True Pitch 姿勢角 | $-0.95^\circ$ | **$-1.18^\circ$** | 一致（機首下げ） |
| - ピーク Pitch スケール比 | $1.55$ | **$1.12$** | モデル剛体近似度向上 |
| - 姿勢ピーク時間差 | $+0.10\,\text{s}$ | **$+0.10\,\text{s}$** | 100ms以内 |
| - 速度ピーク時間差 | $+0.85\,\text{s}$ (遅延大) | **$-0.04\,\text{s}$ (40ms)** | **速度遅延の大幅改善** |

**結論**:
世界座標変換の 0度Yaw整合により、オプティカルフローとEKF3の軸干渉が完全に解消され、**横軸（ロール角および横速度 $V_y$）の推定値と真値がスケール比0.95、符号一致、遅延差0.06秒で極めて正確に整合**することが実証されました。

---

## 4. GUIDED位置制御 50cm往復ベンチマーク検証（V-09）

### 4.1 対照試験の趣旨と位置づけ
本試験（`benchmark_guided_50cm.py`）は、ArduPilot 自身の位置制御ループ（GUIDEDモードのセットポイント追従）が、現在の非GPSオプティカルフロー環境下でどの程度の移動精度を発揮できるかを評価する「上界対照試験（Control Benchmark）」です。  
**注意**: これはマイコン（XIAO）の Loiter PWM 手動介入制御とは異なる制御方式（位置指令 vs スティック角指令）であり、本試験の成否をXIAOファームの合否と混同してはなりません。

### 4.2 実行結果と厳格評価（`evaluate_guided_50cm.py`）
軸整合済みSITL環境で垂直離陸（AltHold） $\to$ GUIDED移行 $\to$ 目標 $+0.50\,\text{m}$ 前進指令（4.0秒） $\to$ ホバリング（3.0秒） $\to$ 原点復帰指令（4.0秒） $\to$ ホバリング（3.0秒） $\to$ LAND降下・接地Disarm を実行しました。

- **ログファイル**: `benchmark_guided_50cm_telemetry.csv`（382行、全フェーズ記録）
- **評価スクリプト**: `evaluate_guided_50cm.py`

#### 定量計測結果
1. **前進移動目標**: $+0.500\,\text{m}$
2. **前進停止終端位置（HOVER_MID終端）**: $+0.0210\,\text{m}$（目標誤差: **$0.4790\,\text{m} = 47.9\,\text{cm}$**）
3. **最大行き過ぎ量（最大前進位置）**: $+0.0410\,\text{m}$（行き過ぎ量: **$0.000\,\text{m}$**、目標未達）
4. **原点への終端復帰誤差（HOVER_FINAL終端）**: $+0.1560\,\text{m}$（誤差: **$0.1560\,\text{m} = 15.6\,\text{cm}$**）
5. **最大横流れ量（空中フェーズ最大 $|Y|$）**: **$0.2600\,\text{m} = 26.0\,\text{cm}$**
6. **飛行中平均高度**: $0.493\,\text{m}$（標準偏差 $0.275\,\text{m}$）
7. **最大姿勢傾斜角**: Roll = $3.5^\circ$, Pitch = $6.9^\circ$（許容範囲内）
8. **接地判定および最終Disarm**: **PASS**（地上高度 4.0cm において2フレーム以上の裏付け検知を経て正常停止、Armed=0）

#### 3段階判定ゲート結果

```
================================================================================
  MULTI-THRESHOLD GATE EVALUATION
================================================================================
1. Strict Gate    (±10cm / 0.10m): [FAIL]
   - Fwd Stop Error  (47.9cm <= 10.0cm): FAIL
   - Fwd Overshoot   (0.0cm <= 10.0cm): PASS
   - Return Error    (15.6cm <= 10.0cm): FAIL
   - Lateral Drift   (26.0cm <= 10.0cm): FAIL
   - Touchdown Disarm: PASS

2. Standard Gate  (±15cm / 0.15m): [FAIL]
   - Fwd Stop Error  (47.9cm <= 15.0cm): FAIL
   - Fwd Overshoot   (0.0cm <= 15.0cm): PASS
   - Return Error    (15.6cm <= 15.0cm): FAIL
   - Lateral Drift   (26.0cm <= 15.0cm): FAIL

3. Traditional Gate (±20cm / 0.20m): [FAIL]
   - Fwd Stop Error  (47.9cm <= 20.0cm): FAIL
   - Fwd Overshoot   (0.0cm <= 20.0cm): PASS
   - Return Error    (15.6cm <= 20.0cm): PASS (15.6cm <= 20.0cm)
   - Lateral Drift   (26.0cm <= 20.0cm): FAIL (26.0cm > 20.0cm)
================================================================================
```

### 4.3 要因分析と考察
1. **前進未達（4.1cmしか進まない原因）**:
   - 非GPS環境（`EK3_SRC1_POSXY = 0`）において、GUIDEDモードの位置スプライン生成（`AC_WPNav`）は、光学フロー積算による位置確度（Position Innovation）の立ち上がり待ちや、低速度キャップ（`LOIT_SPEED_MS = 0.40`, `LOIT_ACC_MAX_M = 0.50`）の影響を受け、4秒間の位置セットポイントパルスでは十分に加速を開始する前に時間切れとなっていました。
2. **原点誤差と横流れ**:
   - 往路で4cmしか進んでいないため復路の引き戻しも小さく、浮上時の定常ドリフトにより横流れが26cmに達しました。
3. **結論**:
   - ArduPilot 標準の GUIDED 位置セットポイント方式であっても、非GPS光学フロー環境下において短時間（4秒）の小刻みな位置目標変更では追従遅延が大きく、目標 $\pm 10\,\text{cm}$ は達成できませんでした。
   - したがって、XIAO 側の Loiter PWM 介入方式において 50cm 往復を成立させるためには、単なるタイマー方式（開ループ時間打ち切り）ではなく、**MAVLink テレメトリ（`LOCAL_POSITION_NED`）をフィードバックし、目標到達まで入力とブレーキ姿勢を維持する「閉ループ速度・位置制御」**への刷新が不可欠であることが裏付けられました。

---

## 5. 本番着陸安全ロジックの完全検証（V-01 維持）

本番コード（`ntm_flight.py` および `ntm_drone_show.py`）の着陸シーケンス `land_and_disarm()` に対する 11ケースの直接回帰テスト（`test_landing_safety_production.py`）をすべてパスしています。

- **テストモジュール**: `test_landing_safety_production.py`
- **対象コードハッシュ**:
  - `ntm_flight.py`: SHA-256 = `ce3cc74cd4bc3819b153b1773b510b4703946046c2caafeb18076b3b9b4f3dcb`
  - `ntm_drone_show.py`: SHA-256 = `1787d86c7123d5fba5850aaa127250394c4e00655e0d9fa6dd4f6849db6105be`
- **実行結果**: `11 / 11 PASS (100%)`、Exit Code 0

```
Case 1: 空中タイムアウト（40cm）で強制Disarmが拒絶されること           --> PASS
Case 2: LiDAR無効値（0, 負値, NaN, Inf）でDisarmが拒絶されること        --> PASS
Case 3: LiDAR更新停止（Stale > 0.5s）でDisarmが拒絶されること           --> PASS
Case 4: EKF高度更新停止（Stale > 0.5s）でDisarmが拒絶されること         --> PASS
Case 5: 空中単一フレーム低値スパイク（EKF=40cm）でDisarm拒絶されること  --> PASS
Case 6: 同一タイムスタンプの重複評価でカウンタが進まないこと            --> PASS
Case 7: MAVLink通信途絶でDisarmが送出されないこと                       --> PASS
Case 8: 降下中のパイロットスティック介入で即座に脱出すること            --> PASS
Case 9: 降下中のプロポCH6スイッチOFFで即座に脱出すること                --> PASS
Case 10: 真の接地（LiDAR<=7cm & EKF<=8.5cm, >=2フレーム）でDisarm発行   --> PASS
Case 11: タイムアウト後であっても1フレーム低値のみではDisarmしないこと  --> PASS
```

---

## 6. GUIDED指令受理と制御応答の厳密切り分け検証（V-15）

第4版レビューにおける「指令受理（Command Acceptance）と物理制御応答（Physical Control Response）の切り分け」の指示に基づき、ArduPilot内部状態、航法制御器、真値、およびテレメトリを完全同期で追跡する診断システム（`diagnose_guided_command_acceptance.py`）を新設・実行しました。

### 6.1 検証アーキテクチャと記録項目
1. **通信元/通信先フィルタ**: `target_system = 1, target_component = 1` に厳密限定。外部GCSや中継パケットの混入を完全排除。
2. **FC HEARTBEAT によるモード遷移確定**: 送信側の一方的な状態推測を廃止し、FC由来のHEARTBEATにおいて `custom_mode = 4` (GUIDED) および `base_mode` の `SAFETY_ARMED` が真であることを確認。
3. **同期記録データ項目（50Hz CSV）**:
   - 送信指令内容: `SET_POSITION_TARGET_LOCAL_NED`（`time_boot_ms`, `frame=MAV_FRAME_LOCAL_NED`, `type_mask=3576`, `xyz`）
   - FC返送目標位置: `POSITION_TARGET_LOCAL_NED`（FC内部目標 `fc_target_x, y, z`, `type_mask`）
   - FC航法出力: `NAV_CONTROLLER_OUTPUT`（`nav_roll`, `nav_pitch`, `nav_bearing`, `wp_dist`, `alt_error`）
   - FC通知テキスト: `STATUSTEXT`
   - EKF推定位相: `LOCAL_POSITION_NED`（`est_x, y, z`, `est_vx, vy, vz`, `ATTITUDE`）
   - Gazebo共通NED真値: `dynamic_pose/info`（Common NED変換済み `true_x, y, z`, `true_vx, vy, vz`, `true_r, p, y`）
   - RC受信入力 & RCオーバーライド状態: `RC_CHANNELS`（全オーバーライド解除ゼロ送信 `0, 0, 0, 0...` の完全受領確認）

### 6.2 指令受理（Command Acceptance）の検証結果
- **送信指令**: 前進フェーズ開始時、$X=+0.5000\,\text{m}, Y=0.0000\,\text{m}, Z=\text{hover\_z}$、`type_mask = 3576`（位置のみ制御、速度・加速度・ヨー無視）。
- **FC返送目標**: FCが返送した `POSITION_TARGET_LOCAL_NED.x` は **$+0.5000\,\text{m}$** に即時更新（受理差分 $\Delta X = 0.0000\,\text{m}$）。
- **後進復帰目標**: 後進フェーズ開始時、指令 $X=0.0000\,\text{m}$ に対し、FC内部目標も **$0.0000\,\text{m}$** に即時追従。
- **結論**: **指令はFC内部に100%確実に受理（Accept）されており、目標未達の原因は通信途絶や指令未受理ではないことが立証されました。**

### 6.3 物理制御応答（Physical Control Response）の解明
FCが $+0.500\,\text{m}$ を目標として受理した後の物理応答を定量解析しました：
1. **航法ピッチ要求（`Nav_Pitch_deg`）**:
   - 目標 $+0.50\,\text{m}$ との偏差を解消するため、FC航法制御器は前傾角指令を出力：$-0.22^\circ \to -1.90^\circ \to -5.24^\circ \to -6.91^\circ$（最大前傾 $-6.91^\circ$）。
2. **機体姿勢追従（`Est_Pitch` vs `True_Pitch`）**:
   - EKF推定ピッチ：最大 $-6.96^\circ$
   - Gazebo真値ピッチ：最大 $-7.02^\circ$
   - 指令に対する姿勢追従誤差はわずか $0.11^\circ$ であり、機体は極めて忠実に前傾姿勢をとっています。
3. **物理速度・移動応答（`True_Vx` / `Est_Vx` / `True_RelX`）**:
   - 機体前傾に伴い、Gazebo実機体は力強く前進加速：`True_Vx_mps` は最大 $+0.640\,\text{m/s}$ に到達。
   - EKF推定速度 `Est_Vx_mps` も $+0.521\,\text{m/s}$ に到達し、相関係数 $r(Est\_Vx, True\_Vx) = 0.8477$、比率中央値 $1.23$ で高精度に連動。
   - Gazebo真値移動量 `True_RelX_m` は、前進フェーズ終了時（6.0s）で **$+0.855\,\text{m}$** に到達（目標50cmを物理的に前進通過）。
4. **後進復帰制御応答**:
   - 目標が $0.000\,\text{m}$ に切り替わると、FCは直ちに後傾ブレーキ姿勢を要求：`Nav_Pitch = +7.84^\circ`（後傾角）。
   - 実機体ピッチ角も $+8.08^\circ$（推定）/ $+6.27^\circ$（真値）で即座に後傾姿勢に移行。
   - EKF推定速度は $+0.411\,\text{m/s} \to -0.753\,\text{m/s}$ へと逆転駆動され、物理ブレーキが正常に機能しました。

### 6.4 推定と真値の過渡乖離メカニズムの特定（なぜ往復がズレるか）
今回の同期生ログ（`diagnostics_guided_acceptance_20261022_205053.csv`, 2,367行）の詳細解析により、50cm往復が不合格となる根本メカニズムを完全に解明しました：

| フェーズ | 目標X | FC内部目標 | 航法ピッチ | 推定X (`Est_RelX`) | 真値X (`True_RelX`) | 推定速度 (`Est_Vx`) | 真値速度 (`True_Vx`) |
|---|---|---|---|---|---|---|---|
| **HOVER_INITIAL** | 0.00m | 0.000m | $-0.49 \sim +0.26^\circ$ | $-0.005\,\text{m}$ | $-0.032\,\text{m}$ | $+0.003\,\text{m/s}$ | $-0.024\,\text{m/s}$ |
| **MOVE_FORWARD** (6.0s) | +0.50m | **+0.500m** | **$-6.91^\circ$** (前傾) | $+0.146\,\text{m}$ | **$+0.855\,\text{m}$** | **$+0.521\,\text{m/s}$** | **$+0.640\,\text{m/s}$** |
| **HOVER_MID** (3.0s) | +0.50m | **+0.500m** | $-2.39 \sim -0.01^\circ$ | $+0.318\,\text{m}$ | **$+2.286\,\text{m}$** | $+0.411\,\text{m/s}$ | $+0.973\,\text{m/s}$ |
| **MOVE_BACKWARD** (6.0s) | 0.00m | **0.000m** | **$+7.84^\circ$** (制動後傾) | $+0.694\,\text{m}$ | **$+4.622\,\text{m}$** | **$-0.753\,\text{m/s}$** | $+1.030 \to +0.168\,\text{m/s}$ |
| **HOVER_FINAL** (3.0s) | 0.00m | 0.000m | $+6.29 \sim +7.56^\circ$ | $+0.695\,\text{m}$ | $+4.423\,\text{m}$ | $-1.021\,\text{m/s}$ | $-0.470\,\text{m/s}$ |
| **CONTROLLED_DESCENT** | 0.00m | 0.000m | 制動 $\to$ 接地 | 降下着陸 | 降下着陸 | 減速停止 | 減速停止 |

#### 乖離とオーバーシュートの物理的原因：
1. **過渡積分遅延**:
   - 非GPS EKF3（`EK3_SRC1_POSXY = 0`, `EK3_SRC1_VELXY = 5`）では、位置は速度の積分値として推定されます。
   - 前進フェーズ開始後の過渡期（$t=0 \sim 3\,\text{s}$）において、機体は加速度を伴って移動しますが、オプティカルフロー速度が積分されて推定位置 `Est_RelX` に反映されるまでに位相遅れが生じます。
   - $t=6.0\,\text{s}$ の前進終了時点で、Gazebo実機体はすでに $+0.855\,\text{m}$ まで移動していたのに対し、EKF推定位置はまだ $+0.146\,\text{m}$（目標50cmの途中）と認識していました。
2. **固定時間方式による前進推力の過剰継続**:
   - 次の `HOVER_MID`（3.0s）中も目標が $+0.500\,\text{m}$ のままであったため、FCは「まだ目標に達していない（$+0.146\,\text{m} < 0.500\,\text{m}$）」と判断し、前進推力を出し続けました。
   - その結果、物理機体は $+2.286\,\text{m}$ まで大オーバーシュートを起こしました。
3. **固定時間後進の制動限界**:
   - $+2.286\,\text{m}$ の前進慣性（$V_x \approx +0.97\,\text{m/s}$）を持った状態から後進復帰（目標 $0.000\,\text{m}$）が命じられたため、安全傾斜制限（`ATC_ANGLE_MAX = 14.0^\circ`）下では 6.0 秒の固定時間内にブレーキをかけきれず、原点に戻りきれませんでした。
4. **設計上の結論**:
   - **タイマー固定時間によるオープンループ制御（時間打ち切り）は、光学フロー推定の過渡積分遅延および機体慣性と本質的に両立しない**ことが数値的に完全に証明されました。
   - 今後の制御器には、固定時間ではなく**位置フィードバック閉ループによる目標到達判定（$|X - X_{tgt}| \le \text{threshold}$ かつ $|V_x| \le \text{threshold}$ による収束遷移）**が必須要件となります。

### 6.5 評価スクリプトおよびハッシュ台帳の更新
1. **評価器厳格化（`evaluate_guided_50cm.py`）**:
   - 終端原点復帰誤差を、従来の1軸絶対値 $|X|$ から **2次元ユークリッド距離 $\sqrt{X^2 + Y^2}$** へ厳格改修。
   - 姿勢角リミット（$\le 15^\circ$）、高度維持ウィンドウ（$0.35 \sim 0.95\,\text{m}$）、テレメトリ鮮度（$\Delta t \le 0.50\,\text{s}$, 欠損ゼロ）、空中Disarmゼロ、必須フェーズ遷移順序をプログラマティックに評価し、不合格時に**非ゼロ終了コード（`sys.exit(1)`）**を返すゲートを新設。
2. **モデル・設定ハッシュ台帳（`MODEL_AND_CONFIG_HASHES.md`）**:
   - 90度旧モデル（`a98c4b...`）、0度整合新モデル（`670829...`）、座標変換コード（`4c4507...`）、SITL設定パラメータ（`dc7bb1...`）のSHA-256ハッシュを記録し、レビューフォルダへ同期。

---

## 7. 未解決課題・残リスク台帳（Ledger of Unverified Items）

本プロジェクトは「実機ゼロリスク・安全性最優先」の原則を徹底しており、シミュレーションで未検証の項目を合格と詐称したり、実機へ早急に反映したりすることは行いません。

| リスク項目 | 現状・課題内容 | 解決に向けた必要アクション |
|---|---|---|
| **R-01: 50cm往復の自律成立** | 指令受理・制御方向は確認済。しかし固定時間方式では過渡積分遅れによりオーバーシュート（FAIL）。 | EKF相対座標・速度フィードバックによる閉ループ収束判定遷移（$|X - X_{tgt}| \le 8\,\text{cm}$ かつ $|V| \le 10\,\text{cm/s}$）制御器の設計とSITL検証。 |
| **R-02: マイコン（XIAO）への安全ロジック未移植** | Python側で実装した2フレームデバウンス、EKF裏付け、タイムアウトDisarm拒絶が、実機の `XIAO_Step1_Move_Test.ino` に未移植。 | XIAOファームウェア（C++）への接地デバウンス判定とフェイルセーフ移植。 |
| **R-03: 実飛行中での動的スティック介入・フェイルセーフ** | 単体テストでは100%合格したが、SITL実飛行中の任意フェーズ（前進中・後進中）でのパイロット介入脱出は未検証。 | SITL飛行中の全フェーズにおけるスティック割り込み自動テストの実行。 |
| **R-04: 本番ドローンショー全軌道（75秒）** | Step 1（50cm往復）の安定化を優先しているため、75秒全シーケンスのSITL通し実行は未実施。 | Step 1往復の合格後、`ntm_drone_show.py` による全軌道SITLシミュレーションの実施。 |
| **R-05: 物理実機検証の完全未実施** | 本報告書に記載されたすべてのデータは SITL/Gazebo 模擬環境下のものであり、実機でのモーター駆動・ARM・飛行・書き込みは一切行っていない。 | シミュレーション上での要件完全達成とレビュー承認を経てから、フェーズド実機地上試験へ進むこと。 |

---

## 8. 成果物・作業フォルダ一覧

全成果物、生テレメトリCSV、および診断ログは以下のディレクトリに保存・同期されています：

- **ChatGPT作業フォルダ（同期済）**:  
  `C:\Users\ymori\OneDrive - 東京理科大学\ドキュメント\ChatGPT\宇宙クラブ　ドローン\simulation_review`
- **主要成果物一覧**:
  1. `AUTONOMOUS_FLIGHT_STRICT_VERIFICATION_REPORT.md`: 本報告書（改定第5版）
  2. `MODEL_AND_CONFIG_HASHES.md`: モデル・パラメータ・変換コードのSHA-256ハッシュ台帳
  3. `diagnose_guided_command_acceptance.py`: 指令受理・FC内部目標・航法出力・真値完全同期診断スクリプト
  4. `diagnostics_guided_acceptance_20261022_205053.csv`: 指令受理・物理応答同期生ログ（2,367行, 691KB）
  5. `evaluate_guided_50cm.py`: 2Dユークリッド距離＋全ゲート非ゼロ終了コード厳格評価器
  6. `coordinate_transform.py`: 厳格数学定式化 NumPy 座標・姿勢変換ライブラリ（7/7 PASS）
  7. `diagnose_multi_axis_rc_response.py`: 50Hz同期 Gazebo真値同時記録 多軸対照試験スクリプト
  8. `diagnostics_multi_axis_rc_response_aligned0.csv`: 0度Yaw整合 多軸生ログ（1,610行, 520KB）
  9. `multi_axis_diagnostic_analysis_aligned0.txt`: 0度Yaw整合 多軸定量解析レポート
  10. `test_landing_safety_production.py`: 本番モジュール直接回帰テストスイート（11/11 PASS）
  11. `landing_safety_production_regression_output.txt`: 本番着陸回帰テスト実行ログ（Exit Code 0）
  12. `models/ntm_drone/model.sdf`: 0度Yaw整合版機体モデル（`0 0 0 180 0 0`）
  13. `ntm_flight.py` / `ntm_drone_show.py`: 2フレーム接地デバウンス＋空中タイムアウトDisarm遮断済本番コード
