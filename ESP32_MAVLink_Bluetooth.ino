#include <Arduino.h>
#include <ArduinoBLE.h>
#include <Adafruit_NeoPixel.h>
#include "src/common/mavlink.h"

// --- 外部LED (WS2812B) の設定 ---
// XIAOの「D0」ピンに接続
#define LED_PIN    0 
// 繋いでいるLEDの数（1個の場合は1）
#define LED_COUNT  1  

Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

// --- BLE通信の設定 ---
BLEService uartService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
BLEStringCharacteristic txChar("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", BLENotify, 20);

void setup() {
  Serial.begin(115200);

  // FC用シリアル通信 (XIAO nRF52840の D6:TX, D7:RX)
  Serial1.begin(115200);

  // --- LEDの初期化 ---
  strip.begin();
  strip.setBrightness(100); // 明るさ (0〜255)
  
  // 初期状態を「赤色点灯（手動操縦モード）」にする
  for(int i=0; i<strip.numPixels(); i++) {
    strip.setPixelColor(i, strip.Color(255, 0, 0));
  }
  strip.show(); // 色を反映

  // --- BLEの初期化 ---
  if (!BLE.begin()) {
    Serial.println("BLE start failed!");
    while (1);
  }

  BLE.setLocalName("Drone_XIAO_1");
  BLE.setAdvertisedService(uartService);
  uartService.addCharacteristic(txChar);
  BLE.addService(uartService);
  BLE.advertise();

  Serial.println("XIAO nRF52840 Started. WS2812B is RED. BLE Ready.");
}

void loop() {
  BLE.poll();

  // FCからMAVLinkメッセージを受信
  while (Serial1.available() > 0) {
    uint8_t c = Serial1.read();
    mavlink_message_t msg;
    mavlink_status_t status;
    
    if (mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status)) {
      
      // LOCAL_POSITION_NED (位置情報: ID 32) をPCに飛ばす処理
      if (msg.msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED) {
        mavlink_local_position_ned_t pos;
        mavlink_msg_local_position_ned_decode(&msg, &pos);
        
        String output = String(millis()) + "," + String(pos.x, 2) + "," + String(pos.y, 2) + "," + String(-pos.z, 2); 

        // PCがBluetooth接続している時だけデータを送信
        BLEDevice central = BLE.central();
        if (central && central.connected()) {
          txChar.writeValue(output);
        }
      }
      
      // 今後ここに HEARTBEAT (ID 0) を受信した際の
      // 「自動操縦モード（青色点滅）への切り替え」を追加します
      
    }
  }
}
