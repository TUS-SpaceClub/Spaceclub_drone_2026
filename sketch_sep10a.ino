#include <Arduino.h>
#include <ArduinoBLE.h>
#include "src/common/mavlink.h"

// Nordic UART Service (NUS)
BLEService uartService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
BLEStringCharacteristic rxCharacteristic(
  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E",
  BLEWrite | BLEWriteWithoutResponse,
  20
);
BLECharacteristic txCharacteristic(
  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E",
  BLENotify,
  20
);

mavlink_message_t mavMessage;
mavlink_status_t mavStatus;

uint32_t receivedBytes = 0;
uint32_t validMessages = 0;
uint32_t heartbeatMessages = 0;
uint32_t localPositionMessages = 0;
uint32_t opticalFlowMessages = 0;
uint32_t distanceMessages = 0;
uint32_t commandAckMessages = 0;
uint32_t bleCommandMessages = 0;

bool telemetryRequested = false;
bool bleConnected = false;

void bleConnectHandler(BLEDevice central)
{
  bleConnected = true;
  Serial.print("[BLE] connected: ");
  Serial.println(central.address());
}

void bleDisconnectHandler(BLEDevice central)
{
  bleConnected = false;
  Serial.print("[BLE] disconnected: ");
  Serial.println(central.address());
}

void sendTextPacket(const String &text)
{
  if (!bleConnected || !txCharacteristic.subscribed()) {
    return;
  }

  uint8_t length = min((int)text.length(), 20);
  txCharacteristic.writeValue(
    reinterpret_cast<const uint8_t *>(text.c_str()),
    length
  );
}

void sendFloat3Packet(uint8_t packetType, float value1, float value2, float value3)
{
  if (!bleConnected || !txCharacteristic.subscribed()) {
    return;
  }

  uint8_t packet[13];
  packet[0] = packetType;
  memcpy(packet + 1, &value1, sizeof(float));
  memcpy(packet + 5, &value2, sizeof(float));
  memcpy(packet + 9, &value3, sizeof(float));
  txCharacteristic.writeValue(packet, sizeof(packet));
}

void sendDistancePacket(uint16_t currentDistanceCm)
{
  if (!bleConnected || !txCharacteristic.subscribed()) {
    return;
  }

  uint8_t packet[3];
  packet[0] = 'D';
  packet[1] = currentDistanceCm & 0xFF;
  packet[2] = (currentDistanceCm >> 8) & 0xFF;
  txCharacteristic.writeValue(packet, sizeof(packet));
}

void requestMessageInterval(
  uint8_t targetSystem,
  uint8_t targetComponent,
  uint32_t messageId,
  uint32_t intervalMicroseconds)
{
  mavlink_message_t requestMessage;
  uint8_t sendBuffer[MAVLINK_MAX_PACKET_LEN];

  const uint8_t xiaoSystemId = 200;
  const uint8_t xiaoComponentId = MAV_COMP_ID_ONBOARD_COMPUTER;

  mavlink_msg_command_long_pack(
    xiaoSystemId,
    xiaoComponentId,
    &requestMessage,
    targetSystem,
    targetComponent,
    MAV_CMD_SET_MESSAGE_INTERVAL,
    0,
    (float)messageId,
    (float)intervalMicroseconds,
    0, 0, 0, 0, 0
  );

  uint16_t messageLength =
    mavlink_msg_to_send_buffer(sendBuffer, &requestMessage);
  Serial1.write(sendBuffer, messageLength);
}

void requestTelemetry(uint8_t targetSystem, uint8_t targetComponent)
{
  const uint32_t intervalMicroseconds = 200000;  // 5 Hz

  requestMessageInterval(
    targetSystem, targetComponent,
    MAVLINK_MSG_ID_LOCAL_POSITION_NED,
    intervalMicroseconds
  );
  requestMessageInterval(
    targetSystem, targetComponent,
    MAVLINK_MSG_ID_OPTICAL_FLOW,
    intervalMicroseconds
  );
  requestMessageInterval(
    targetSystem, targetComponent,
    MAVLINK_MSG_ID_DISTANCE_SENSOR,
    intervalMicroseconds
  );

  Serial.println("[REQUEST] position, flow and distance at 5 Hz");
}

// PCからBLEで届いた文字列を処理する。
// 現段階では安全確認用のPINGだけを受け付け、FCの制御は行わない。
void handleBleCommand()
{
  if (!rxCharacteristic.written()) {
    return;
  }

  String command = rxCharacteristic.value();
  command.trim();
  command.toUpperCase();
  bleCommandMessages++;

  Serial.print("[BLE COMMAND] ");
  Serial.println(command);

  if (command == "PING") {
    sendTextPacket("A,PONG");
    Serial.println("[BLE REPLY] A,PONG");
  } else {
    sendTextPacket("A,UNKNOWN");
    Serial.println("[BLE REPLY] A,UNKNOWN");
  }
}

void setup()
{
  Serial.begin(115200);

  uint32_t startTime = millis();
  while (!Serial && millis() - startTime < 3000) {
  }

  // XIAO nRF52840: D6=TX, D7=RX
  Serial1.begin(115200);

  Serial.println();
  Serial.println("XIAO MAVLink + BLE bidirectional test started.");
  Serial.println("D6 = TX, D7 = RX, baud = 115200");

  if (!BLE.begin()) {
    Serial.println("[BLE] start failed");
    while (1) {
    }
  }

  BLE.setLocalName("Drone_XIAO_1");
  BLE.setDeviceName("Drone_XIAO_1");
  BLE.setAdvertisedService(uartService);

  uartService.addCharacteristic(rxCharacteristic);
  uartService.addCharacteristic(txCharacteristic);
  BLE.addService(uartService);

  BLE.setEventHandler(BLEConnected, bleConnectHandler);
  BLE.setEventHandler(BLEDisconnected, bleDisconnectHandler);

  const uint8_t readyPacket[] = {'R'};
  txCharacteristic.writeValue(readyPacket, sizeof(readyPacket));
  BLE.advertise();

  Serial.println("[BLE] advertising as Drone_XIAO_1");
  Serial.println("Waiting for FC and PC...");
}

void loop()
{
  BLE.poll();
  handleBleCommand();

  while (Serial1.available() > 0) {
    uint8_t receivedByte = Serial1.read();
    receivedBytes++;

    if (mavlink_parse_char(
          MAVLINK_COMM_0,
          receivedByte,
          &mavMessage,
          &mavStatus)) {

      validMessages++;

      switch (mavMessage.msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT: {
          mavlink_heartbeat_t heartbeat;
          mavlink_msg_heartbeat_decode(&mavMessage, &heartbeat);
          heartbeatMessages++;

          Serial.print("[HEARTBEAT] system=");
          Serial.print(mavMessage.sysid);
          Serial.print(" component=");
          Serial.print(mavMessage.compid);
          Serial.print(" custom_mode=");
          Serial.println(heartbeat.custom_mode);

          if (!telemetryRequested) {
            requestTelemetry(mavMessage.sysid, mavMessage.compid);
            telemetryRequested = true;
          }
          break;
        }

        case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
          mavlink_local_position_ned_t position;
          mavlink_msg_local_position_ned_decode(&mavMessage, &position);
          localPositionMessages++;

          Serial.print("[POSITION] x=");
          Serial.print(position.x, 2);
          Serial.print(" y=");
          Serial.print(position.y, 2);
          Serial.print(" z=");
          Serial.println(position.z, 2);

          sendFloat3Packet('P', position.x, position.y, position.z);
          sendFloat3Packet('V', position.vx, position.vy, position.vz);
          break;
        }

        case MAVLINK_MSG_ID_OPTICAL_FLOW: {
          opticalFlowMessages++;
          break;
        }

        case MAVLINK_MSG_ID_DISTANCE_SENSOR: {
          mavlink_distance_sensor_t distance;
          mavlink_msg_distance_sensor_decode(&mavMessage, &distance);
          distanceMessages++;
          sendDistancePacket(distance.current_distance);
          break;
        }

        case MAVLINK_MSG_ID_COMMAND_ACK: {
          mavlink_command_ack_t commandAck;
          mavlink_msg_command_ack_decode(&mavMessage, &commandAck);
          commandAckMessages++;

          Serial.print("[COMMAND_ACK] command=");
          Serial.print(commandAck.command);
          Serial.print(" result=");
          Serial.println(commandAck.result);
          break;
        }
      }
    }
  }

  static uint32_t lastReportTime = 0;
  if (millis() - lastReportTime >= 2000) {
    lastReportTime = millis();

    Serial.print("[STATUS] bytes=");
    Serial.print(receivedBytes);
    Serial.print(", valid=");
    Serial.print(validMessages);
    Serial.print(", heartbeat=");
    Serial.print(heartbeatMessages);
    Serial.print(", position=");
    Serial.print(localPositionMessages);
    Serial.print(", flow=");
    Serial.print(opticalFlowMessages);
    Serial.print(", distance=");
    Serial.print(distanceMessages);
    Serial.print(", ack=");
    Serial.print(commandAckMessages);
    Serial.print(", ble_commands=");
    Serial.print(bleCommandMessages);
    Serial.print(", ble=");
    Serial.println(bleConnected ? "connected" : "waiting");
  }
}