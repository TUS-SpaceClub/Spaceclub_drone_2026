# Spaceclub_drone_show
## Drone MAVLink to BLE Bridge

室内自律ドローン用の位置情報中継プログラムです。
フライトコントローラー（FC）が計算した超高精度な現在位置を、Seeed XIAO nRF52840 を介して地上PCにBLE（Bluetooth Low Energy）で送信します。

## 概要・アーキテクチャ

* **使用マイコン**: Seeed XIAO nRF52840
* **使用FC**: MicoAir405v2 (または Kakute F7/H7) + MATEKSYS 3901-L0X
* **仕組み**: 
  FCがオプティカルフローとLiDAR、IMUの情報をEKF3で融合し、現在座標を計算。
  XIAO nRF52840はFCから送られてくるMAVLink（`LOCAL_POSITION_NED`）を受信し、BLEのUARTサービスを使って地上PCへCSV形式（時間, X, Y, Z）で転送します。

## チームメンバー向け：環境構築と使い方

このプロジェクトは、厄介なMAVLinkライブラリをプロジェクト内に内包（`src`フォルダ）しているため、面倒なライブラリ設定なしでコンパイルできます！

### 1. Arduino IDE の準備
1. Arduino IDEの「ファイル」＞「基本設定」を開き、「追加のボードマネージャのURL」に以下を追加します。
   `https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json`
2. 左側の「ボードマネージャ」から **`Seeed nRF52`** を検索し、インストールします。
3. 左側の「ライブラリマネージャ」から **`ArduinoBLE`** を検索し、インストールします。

### 2. コンパイルと書き込み
1. 「ツール」＞「ボード」から **`Seeed XIAO nRF52840`** を選択します。
2. マイコンをPCに繋ぎ、ポートを選択して「書き込み」を押すだけで完了です！

> [!WARNING]
> **【重要】書き込み時のコンパイルエラーについて（複数定義エラー）**
> Arduino IDEの仕様上、同じフォルダ内に複数の `.ino` ファイルが存在すると、書き込みボタン（→）を押した際に**すべての `.ino` ファイルが1つに合体されてコンパイル**されてしまいます。
> その結果、`setup()` や `loop()` 関数が重複し、「複数定義されている（multiple definition of setup）」というエラーが出て書き込みに失敗します。
> これを防ぐため、フォルダ内には書き込みたいメインの `.ino` ファイル**1つだけ**を残し、過去のテストコードなどは拡張子を `.ino.bak` などに変更して無効化してください。
> *(※なお、`README.md` や `.py` ファイルはコンパイル対象外なので、IDEのタブで開いておいても全く問題ありません)*

### 3. ハードウェアの接続
XIAO nRF52840 と FC を以下のようにUART接続します。
* **XIAO D7ピン (RX)** ⇔ FCの空いているUARTの **TX**
* **XIAO D6ピン (TX)** ⇔ FCの空いているUARTの **RX**
* GND ⇔ GND

※FC側のシリアルポートは、Mission Planner等の設定でプロトコルを `MAVLink2 (2)` に、ボーレートを `115200` に設定してください。

### 4. データの受信確認
PCやスマホのBLEスキャナーアプリ（LightBlue、nRF Connectなど）を開きます。
`Drone_XIAO_1` というデバイスに接続すると、機体の現在のXYZ座標がリアルタイムで受信できます。
