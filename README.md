# Spaceclub_drone_show

XIAO nRF52840とArduCopterをUART接続し、PCのBLE GUIから円旋回と8の字を別々に開始します。受信した実際の位置をCSVへ保存し、オフラインで軌跡を描画できます。

## 使用ファイル

| ファイル | 用途 |
| --- | --- |
| `XIAO_MAVLink_Bluetooth.ino` | FC受信、飛行状態管理、目標送信、BLE通信 |
| `drone_gcs_ble.py` | GUI、命令送信、状態表示、CSV記録 |
| `telemetry_protocol.py` | 分割通知の再構成・検証。GUIと同じフォルダーに必要 |
| `plot_trajectory.py` | 最新の有効なログ、または指定CSVの軌跡描画 |
| `prepare_sketch.py` | Arduino IDE用の独立したスケッチフォルダー作成 |
| `tests/` | INOのホスト側テスト、Python通信・描画テスト |

既存のESP32用・RC試験用スケッチは別プログラムです。今回の操作では上表のINOを使用します。

## 円旋回の後に8の字を実行する

1. 手動離陸後にAltHoldで安定させ、GUIの新しいFC/RCデータを確認します。
2. **START CIRCLE**：Guided確認→開始位置で3秒保持→右円8点を1周→出発点で3秒保持・検証→AltHold復帰。
3. `ALT_HOLD_CONFIRMED`とモード`ALT`を確認して操縦者が位置を安定させます。`PATH_VERIFIED`と検証済み円数1なら軌道検証も成功しています。
4. **START FIGURE8**：新しい開始位置・方位を取得→Guided確認→3秒保持→右円1周→出発点で3秒保持・検証→左円1周→出発点で3秒保持・検証→AltHold復帰。検証済み円数は最終的に2です。

`CIRCLE`を2回押しても左右交互になりません。毎回右円です。8の字は1回の`FIGURE8`で実行します。左右は**開始時の機首方位**が基準です。操縦者から見た左右を自動判別しません。ヨー目標は開始方位で固定し、機首を進行方向に向け続ける飛行ではありません。

半径1.70m、1周8点×2.5秒＝20秒です。円は前後の保持を含め約26秒、8の字は約49秒（モード変更時間は別）。位置目標は10Hzで繰り返し送信し、2.5秒ごとに次の頂点へ切り替えます。各頂点への到達までは待ちません。

右円の終了時に、出発点への距離0.60m以下、高度差0.30m以下、低速、周回量・最大誤差・センサーを検証します。3秒の保持終了時に成功した場合だけ左円へ進み、失敗なら`PATH_NOT_VERIFIED`でAltHoldへ戻ります。厳密な同一点への復帰を保証するものではありません。8の字の目標範囲は左右6.8m・前後3.4mで、機体寸法と追従誤差の余裕は別途必要です。

AltHoldは水平位置を保持しません。円と8の字の間は操縦者が安定させてください。8の字開始時にその時点の位置・方位を取り直すため、先の円と同じ会場座標になるとは限りません。

## FC・XIAOの準備

対象はArduCopterのStabilize(0)、AltHold(2)、Guided(4)、Loiter(5)、FlowHold(22)です。開始元はAltHold / Loiter / FlowHoldを許可し、終了時はAltHoldを要求します。

| XIAO | 接続先 |
| --- | --- |
| D6 TX | FC UART RX |
| D7 RX | FC UART TX |
| GND | FC GND |
| D0 | 外部WS2812B LEDデータ入力（1個） |

電源・信号電圧は機器の仕様に合わせます。使用UARTの`SERIALx_PROTOCOL=2`（MAVLink2）、`SERIALx_BAUD=115`（115200bps）を設定します。XIAOのsystem IDは201で、同じネットワーク内で重複させないでください。

Heartbeatの種類からArduPilotの対応回転翼機を識別し、system/component IDを固定します。以後のFC状態・RC・位置・姿勢・センサー・ACKはその組からのみ受信します。複数機が接続される場合は`EXPECTED_FC_SYSTEM_ID`を指定します。既定の0は最初に見つかった対応FCです。別componentからセンサーを直接送る構成は対象外です。

下向き距離センサーも最初のIDに固定します。複数ある場合は`EXPECTED_RANGE_ID`を指定します。FC再起動・構成変更後はXIAOも再起動し、原点・IDを再確認してください。

`MAV_CMD_SET_MESSAGE_INTERVAL`で位置・姿勢・フロー・距離・RCを100ms周期、バッテリー状態を1秒周期で要求します（ArduPilot 4.0以降）。届かなければ開始を拒否します。Guided位置制御に対応するEKF設定と有効な原点が必要です。フロー品質が高いだけでは位置推定の精度を保証できません。

### Arduino IDEへの配置と書き込み

1. Seeed nRF52 **mbed-enabled** Boardsを追加し、XIAO nRF52840を選びます。追加URL：`https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json`
2. ArduinoBLE、Adafruit NeoPixelをインストールします。
3. `python prepare_sketch.py`を実行し、`build/XIAO_MAVLink_Bluetooth/XIAO_MAVLink_Bluetooth.ino`を開きます。MAVLinkの`src`もコピーされます。リポジトリ直下には他のINOがあるため、そのままスケッチとしてコンパイルしないでください。
4. 検証・書き込みし、115200bpsのシリアルモニターで確認します。

**既定は`ENABLE_CIRCLE_FLIGHT=0`で、Armed中の飛行開始を拒否します。** ベンチ確認後に実飛行を有効にする場合、元のINOを1に変更し、配置スクリプトを再実行して書き込みます。自動ARM・TAKEOFF・LANDは行いません。

## 開始条件と中断

開始条件はArmed、対応ホバーモード、新しいFC/RC/位置/姿勢/フロー/距離、Heartbeat上のFailsafeなし、フロー品質35以上、対地高度0.5〜2.0m、水平速度0.50m/s以下、鉛直速度0.30m/s以下、最大Roll/Pitch15度以下です。

対地高度は下向き距離×cos(roll)×cos(pitch)で、平坦な床を前提とする近似です。新しい有効な距離と姿勢がある場合だけ使います。飛行中は対地高度0.35〜2.5m、開始時からのローカルZ差0.8m、速度・傾斜・追従誤差も監視します。FCへの位置目標にはローカルNED座標を使い、地面基準の高度と分けています。

DisarmedでのCIRCLE / FIGURE8は、Guided切り替えと8秒のLED確認をするベンチ処理です。実際の軌道目標は送りません。有効で新しい距離25cm以下、姿勢、RC/FC、対応ホバーモードが必要です。未受信の0や古い距離では開始しません。FCがGuidedを拒否する場合もあります。

CH6をStabilize / AltHold / AltHold-triggerの3段に設定する前提です。

- ≤1300µsはStabilize、1300超〜1700µsは中央、1700超は上側の区分。
- CH6≤1700µsを0.5秒保持して再準備し、≥1750µsを1秒保持するとCIRCLEを開始。
- GUI開始は中央または上側で可能。開始時の区分を記録し、動作中に別区分へ操作すると中断します。中央のままGUI開始しても即中断しません。
- Stabilize側に移した場合は自動処理を止め、FCのRC設定による切り替えに任せます。それ以外の区分変更はAltHoldを要求します。
- CH1〜CH4のいずれかが開始時から100µs以上動く状態が100ms続くと、AltHold復帰を要求します。

実行中・Guided待ち・AltHold復帰待ち・復帰失敗中の新規開始は`BUSY`です。AltHoldは最大3回要求し、新しいHeartbeatで確認します。`RETURN_FAILED`は操縦者の対応が必要です。RC/FC喪失時にはAltHold命令を送れない場合があり、FC側のFailsafe設定にも依存します。赤LEDだけでは復帰成功と判断できません。

## GUIの起動

Python 3.10以上、Tkinter、Bluetooth対応PCを使用します。

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe drone_gcs_ble.py
```

CONNECT BLEで`Drone_XIAO_1`を検索します。対地高度、姿勢、レート、モード、Armed、フロー品質、状態、理由、検証済み円数を表示します。FAILSAFEはHeartbeatのsystem_statusによる判定であり、FC内部の全異常を網羅しません。

地図はパネルの大きさに合わせて伸縮し、初期表示は機体を中心とした2倍拡大です。「＋」「−」で1〜6倍に変更でき、「全体表示」で会場全体に戻せます。拡大中は機体に追従します。ウィンドウを広げると地図側の表示領域が広がり、軌跡はズームやリサイズ後も同じ座標に表示されます。MISSION STARTとタイマーも引き続き使用できます。

開始ボタンは新しいテレメトリー、FC/RC、対応ホバーモード、待機状態がそろう場合だけ有効です。ino側でも再検査します。送信後はXIAOのACCEPTED / REJECTED / BUSYを待ちます。ACCEPTEDは開始要求の受付であり、FCのGuided受理ではありません。6秒のACKタイムアウトは「実行状況不明」と表示し、自動再送しません。

完全な通知が1.5秒届かないとTELEMETRY STALE、FCのHeartbeatが古いとFC STALEとして開始操作を無効化します。BLEの接続状態とFCデータの鮮度は別です。表示・CSVはTkのメインスレッドで、BLEは専用asyncioスレッドで処理します。

位置基準は最初の有効サンプル、および受信したDisarmed→Armed遷移時に設定します。Arming後に接続した場合、離陸点は復元できません。ログの`Baseline=FIRST_VALID_SAMPLE`はその時点が表示原点です。前方・右方向は基準Yawに対して回転した座標です。会場図の配置は固定の例示で、実際の会場位置の測定ではありません。

### BLE v1（旧GUIと互換性なし）

INOとGUIを同時に更新します。1通知最大20バイトで、8バイトのヘッダーと最大12バイトの本文です。ヘッダー：magic A7、version 1、16bit連番LE、断片番号、総数、CRC16-CCITT-FALSE LE。CRCはCSV本文全体を対象にします。GUIは1秒以内に全断片がそろい、CRC・項目数・数値が正しい場合だけ採用します。欠損・破損・古い連番は破棄します。

約200msごとにスナップショットを作り、1ループ最大1断片を8ms以上あけて送信します。MAVLink受信・安全処理を先に実行し、BLE送信の待ちループを作りません。レートは完成したスナップショット数で、実効速度によって約5Hzを下回る場合があります。

本文27項目：`time_ms, roll, pitch, yaw, x, y, local_alt, state, armed, mode, failsafe, flow, reason, agl, fc_fresh, rc_fresh, sensors_ready, pattern, event, run_id, target_x, target_y, target_alt, leg, completed_legs, command_id, command_result`。

`agl=-1`は有効な対地高度なし。`reason`は開始拒否または中断・完了理由を保持します。`COMPLETE`はAltHold復帰確認であり、軌道成功は`PATH_VERIFIED`と検証済み円数でも確認します。

命令は`CIRCLE:<id>` / `FIGURE8:<id>`（IDは1〜2147483647）。GUIが自動付与し、直近と同じIDは再実行しません。手入力欄にはCIRCLEかFIGURE8だけ入力します。暗号化・認証を追加する変更ではありません。

## CSVと軌道描画

GUIと同じフォルダーの`flight_logs/flight_log_日時.csv`に保存します。従来の相対位置・姿勢に加え、FC時刻、対地高度、状態、飛行パターン、実行ID、左右の円、検証済み円数、データ鮮度、目標座標、表示原点、命令結果を記録します。`Rel_Alt_m`は表示原点からのローカル高度差、`AGL_m`は距離センサー由来です。

```powershell
python plot_trajectory.py
python plot_trajectory.py flight_logs/flight_log_....csv --targets
python plot_trajectory.py --field
python plot_trajectory.py flight_logs/flight_log_....csv --targets --save trajectory.png --no-show
```

未指定時は新しい順にCSVを調べ、有効なArmedサンプルがあるログを選びます。ヘッダーだけの最新ファイルは飛ばします。既定は局所座標の等縮尺表示、`--field`でGUIと同じ例示フィールド表示、`--targets`で受信した指令目標を重ねます。

Disarm区間、古いFC/センサー、実行ID・表示原点の変更、FC時刻の巻き戻り・1.5秒超の欠損では線を分割します。赤点は最後の記録サンプルで、着陸やDisarm位置ではありません。旧CSVも必須3列があれば読めますが、鮮度・実行IDがない場合、その情報による区別はできません。

## 検証

```powershell
New-Item -ItemType Directory -Force test-output
g++ -std=c++17 -I tests/stubs tests/flight_harness.cpp -o test-output/flight_harness.exe
.\test-output\flight_harness.exe test-output/telemetry_packets.txt
python -m unittest discover -s tests -v
python tests/gui_smoke.py
```

C++は実際のINOとMAVLinkヘッダーを使用し、ハードウェアI/Oだけを置換します。円・左右8の字の遷移、右円未達時の中断、終了時の余分な目標がないこと、受信元検証、再開始拒否、RC区分、対地高度、距離未受信拒否、通知サイズを検証します。C++の通知をPythonで再構成する相互テスト、破損・欠損・順不同・重複・連番周回、CSV選択と区間分割も検証します。GUI試験はBLE接続せず合成データで表示・ログ・ボタン制限・終了を確認します。

これらはホスト側の検証です。実ボード向けArduinoビルド、実BLEリンク、FC接続、SITLの機体ダイナミクス、実飛行の追従性能は別途確認が必要です。最初はプロペラを外して、未受信距離で開始しないこと、モード確認、RC介入、連打拒否、切断・再接続、FC通信断の表示を確認してください。

参照：[Guided命令](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html)、[モード変更](https://ardupilot.org/dev/docs/mavlink-get-set-flightmode.html)、[メッセージ周期](https://ardupilot.org/dev/docs/mavlink-requesting-data.html)、[光学フロー](https://ardupilot.org/copter/docs/common-optical-flow-sensor-setup.html)、[Seeed BLE環境](https://wiki.seeedstudio.com/XIAO-BLE-Sense-Bluetooth-Usage/)。
