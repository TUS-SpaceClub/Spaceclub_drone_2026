#include <Arduino.h>
#include <ArduinoBLE.h>
#include "src/common/mavlink.h" // MAVLinkライブラリ

// BLE UARTサービスのUUID (Nordic UART Service)
BLEService uartService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E"); 
// 送信用キャラクタリスティック (最大文字数を長めに確保)
BLEStringCharacteristic txChar("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", BLENotify, 50);

// XIAO nRF52840のシリアルポート (TX: D6ピン, RX: D7ピン)
#define RX_PIN D7
#define TX_PIN D6

void setup() {
  Serial.begin(115200);
  
  // FC用シリアル (MAVLink通信)
  Serial1.begin(115200); // XIAOはピン指定不要で自動的にD6,D7になります

  // BLEの初期化
  if (!BLE.begin()) {
    Serial.println("Starting BLE failed!");
    while (1);
  }

  // BLEの設定
  BLE.setLocalName("Drone_XIAO_1"); // PCから見える名前
  BLE.setAdvertisedService(uartService);
  uartService.addCharacteristic(txChar);
  BLE.addService(uartService);
  
  // 接続待機を開始
  BLE.advertise();

  Serial.println("XIAO nRF52840 Started. BLE Ready.");
  Serial.println("Waiting for MAVLink LOCAL_POSITION_NED...");
}

void loop() {
  // BLEの接続状態をチェック（接続維持に必要）
  BLEDevice central = BLE.central();

  // FCからMAVLinkメッセージを受信
  while (Serial1.available() > 0) {
    uint8_t c = Serial1.read();
    mavlink_message_t msg;
    mavlink_status_t status;
    
    // 1バイトずつパースしてメッセージが完成したかチェック
    if (mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status)) {
      
      // LOCAL_POSITION_NED (メッセージID: 32) の処理
      if (msg.msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED) {
        mavlink_local_position_ned_t pos;
        mavlink_msg_local_position_ned_decode(&msg, &pos);
        
        float x = pos.x; 
        float y = pos.y; 
        float z = pos.z; 
        
        // CSV形式の文字列を作成
        String output = String(millis()) + "," + String(x, 2) + "," + String(y, 2) + "," + String(-z, 2); 
        
        // USBシリアルに出力 (デバッグ用)
        Serial.println(output);

        // PC（スマホ等）がBLE接続されていればデータを送信
        if (central && central.connected()) {
          txChar.writeValue(output);
        }
      }
    }
  }
}