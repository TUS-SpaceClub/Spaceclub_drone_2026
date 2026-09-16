# 🛸 Spaceclub_drone_show
**MAVLink to BLE Bridge & Auto-Pilot Controller**

室内自律ドローン用の位置情報中継および自動旋回制御プログラムです。
フライトコントローラー（FC）の情報をSeeed XIAO nRF52840経由でPCへBLE（Bluetooth）送信し、PC側のGUIからコマンドを受け取って自動飛行（円旋回など）を実行します。

## ⚙️ システム構成
- **マイコン:** Seeed XIAO nRF52840
- **FC:** MicoAir405v2 (または Kakute F7/H7) + MATEKSYS 3901-L0X
- **動作の仕組み:** FCがLiDARやオプティカルフローを用いて算出したEKF相対高度（XYZ座標）をXIAOが取得し、BLEで送信。PCから「START CIRCLE」を受信すると、XIAOが自律モードへ移行し水平旋回を行います。

---

## 🚀 環境構築と使い方
このプロジェクトはMAVLinkライブラリを内包しているため、面倒な設定なしですぐにコンパイル可能です！

### 1️⃣ Arduino IDE のセットアップ
1. **ボード追加:** 「ファイル」＞「基本設定」を開き、追加のボードマネージャのURLに以下を追加。
   https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json
2. **ボードのインストール:** 左側の「ボードマネージャ」から **Seeed nRF52** を検索しインストール。
3. **ライブラリのインストール:** 左側の「ライブラリマネージャ」から **ArduinoBLE** を検索しインストール。

### 2️⃣ コンパイルと書き込み
1. 「ツール」＞「ボード」から **Seeed XIAO nRF52840** を選択。
2. XIAOをUSBでPCに繋ぎ、ポートを選択して **「書き込み（→）」** を押すだけ！

> ⚠️ **【重要】Arduinoの「複数定義エラー」とファイル分割について**
> Arduino IDEは、同じフォルダ内に複数の .ino ファイルがあると**全てを1つに合体させてからコンパイル**する仕様です。
> そのため、過去のテストファイルなどを同じフォルダに入れたまま書き込みボタンを押すと、setup() や loop() が複数存在することになりエラー（multiple definition）になります。使わないファイルは拡張子を .ino.bak などに変更して無効化してください。
> 
> **💡 関数を別ファイルに分ける（分割コンパイル）テクニック**
> 逆にこの「合体する」仕様を利用して、コードを読みやすく整理することができます。
> 例として、sensors.ino という別のファイルを作って独自の関数（oid readSensors() { ... } など）を移動させれば、メインのファイルがスッキリします。ただし、その場合でも **setup() と loop() はプロジェクト全体でそれぞれ1つずつ**しか存在してはいけません。

### 3️⃣ ハードウェアの配線 (UART接続)
* **XIAO D7ピン (RX)** ⇔ FCの空いているUARTの **TX**
* **XIAO D6ピン (TX)** ⇔ FCの空いているUARTの **RX**
* **GND** ⇔ GND

※FC側（Mission Planner等）の設定：プロトコルを MAVLink2 (2)、ボーレートを 115200 に設定してください。

### 4️⃣ GCS (地上コントローラー) の起動
1. Python環境がインストールされたPCでターミナル（コマンドプロンプト）を開く。
2. 必要なライブラリをインストール: pip install bleak customtkinter
3. フォルダ内にある drone_gcs_ble.py を実行: python drone_gcs_ble.py
4. GUI画面が立ち上がったら「CONNECT BLE」を押すことで、高度やセンサー状態、エラー要因、レーダー表示がリアルタイムに確認できます！
