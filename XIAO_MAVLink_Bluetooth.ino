#include <Arduino.h>
#include <ArduinoBLE.h>
#include <Adafruit_NeoPixel.h>
#include "src/common/mavlink.h"

// --- 外部LED (WS2812B) の設定 ---
#define LED_PIN     D0  // XIAOの「D0」ピン
#define NUM_LEDS    1   // LEDの数

Adafruit_NeoPixel pixels(NUM_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);

// --- BLE通信の設定 ---
BLEService uartService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
BLEStringCharacteristic txChar("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", BLENotify, 20);

void setup() {
  Serial.begin(115200);

  // FC用シリアル通信 (XIAO nRF52840の D6:TX, D7:RX)
  Serial1.begin(115200);

  // ==========================================
  // ① 内蔵LEDの初期化と「赤色点灯」
  // ==========================================
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);

  // 一旦すべての内蔵LEDを消灯（HIGHで消灯）
  digitalWrite(LED_RED, HIGH);
  digitalWrite(LED_GREEN, HIGH);
  digitalWrite(LED_BLUE, HIGH);

  // 内蔵LEDを「赤」に点灯（LOWで点灯）
  digitalWrite(LED_RED, LOW);

  // ==========================================
  // ② 外部LED(WS2812B)の初期化と「赤色点灯」
  // ==========================================
  pixels.begin();
  pixels.setBrightness(100);
  
  // 外部LEDを「赤」に点灯
  for(int i=0; i<NUM_LEDS; i++) {
    pixels.setPixelColor(i, pixels.Color(255, 0, 0));
  }
  pixels.show();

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

  Serial.println("XIAO nRF52840 Started. LEDs are RED (Adafruit_NeoPixel). BLE Ready.");
}

void loop() {
  BLE.poll();

  // ==========================================
  // 定期的なLEDの再点灯処理 (起動時の点灯失敗対策)
  // ==========================================
  static unsigned long lastLedUpdateTime = 0;
  if (millis() - lastLedUpdateTime > 1000) {
    lastLedUpdateTime = millis();
    
    // 内蔵LEDを「赤」に確実にするため定期的に送信
    digitalWrite(LED_RED, LOW);
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_BLUE, HIGH);
    
    // 外部LEDを「赤」に確実にするため定期的に送信
    for(int i=0; i<NUM_LEDS; i++) {
      pixels.setPixelColor(i, pixels.Color(255, 0, 0));
    }
    pixels.show();
  }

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
    }
  }
}
