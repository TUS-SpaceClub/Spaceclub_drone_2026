// Host regression tests include the actual sketch and real MAVLink headers.
// Stubs replace hardware I/O only; this is not a vehicle dynamics simulation.
#include <cassert>
#include <iostream>
#include <fstream>
#include "Arduino.h"
#include "ArduinoBLE.h"
uint32_t fakeMillis = 1000;
FakeSerial Serial, Serial1;
FakeBLE BLE;
#define ENABLE_CIRCLE_FLIGHT 1
#include "../XIAO_MAVLink_Bluetooth.ino"

void freshData() {
  lastHeartbeatMs=lastPositionMs=lastAttitudeMs=lastFlowMs=lastRangeMs=lastRcMs=fakeMillis;
}
void ready() {
  circleState=CircleState::IDLE;
  fcSystemId=1; fcComponentId=1; fcCustomMode=COPTER_MODE_ALT_HOLD;
  fcBaseMode=MAV_MODE_FLAG_SAFETY_ARMED; fcFailsafe=false;
  positionFinite=true; localX=localY=0; localZ=-1;
  velocityX=velocityY=velocityZ=rollRad=pitchRad=actualYawRad=0;
  rangeMinCm=10; rangeMaxCm=400; distanceCm=100; flowQuality=100;
  for (int i=0;i<18;++i) rcPwm[i]=1500;
  freshData();
}
void simulate(FlightPattern pattern) {
  ready(); flightPattern=pattern; startFlightCircle();
  assert(circleState==CircleState::WAIT_GUIDED);
  fcCustomMode=COPTER_MODE_GUIDED; ++heartbeatSequence;
  updateCircle(); assert(circleState==CircleState::ENTRY_HOLD);
  bool sawLeft=false;
  for (int i=0;i<600 && circleState!=CircleState::WAIT_ALT_HOLD;++i) {
    fakeMillis+=100; freshData();
    // Ideal tracker follows previous target; tests geometry/state, not dynamics.
    localX=targetX; localY=targetY; localZ=targetZ;
    observeOrbitPosition(); checkSafety(); updateCircle();
    sawLeft |= activeLeg==1;
  }
  assert(circleState==CircleState::WAIT_ALT_HOLD);
  assert(completedLegs==(pattern==FlightPattern::CIRCLE ? 1 : 2));
  assert(sawLeft==(pattern==FlightPattern::FIGURE8));
  fcCustomMode=COPTER_MODE_ALT_HOLD; ++heartbeatSequence; updateCircle();
  assert(circleState==CircleState::COMPLETE);
}
int main(int argc,char **argv) {
  ready(); fcSystemId=fcComponentId=0;
  mavlink_message_t msg;
  mavlink_msg_heartbeat_pack(255,190,&msg,MAV_TYPE_GCS,MAV_AUTOPILOT_INVALID,0,0,MAV_STATE_ACTIVE);
  handleMavlink(msg); assert(fcSystemId==0);
  mavlink_msg_heartbeat_pack(1,1,&msg,MAV_TYPE_QUADROTOR,MAV_AUTOPILOT_ARDUPILOTMEGA,
      MAV_MODE_FLAG_SAFETY_ARMED,COPTER_MODE_ALT_HOLD,MAV_STATE_ACTIVE);
  handleMavlink(msg); assert(fcSystemId==1 && fcComponentId==1);
  mavlink_msg_heartbeat_pack(1,42,&msg,MAV_TYPE_CAMERA,MAV_AUTOPILOT_INVALID,0,0,MAV_STATE_ACTIVE);
  handleMavlink(msg); assert(fcComponentId==1 && fcArmed());
  mavlink_msg_local_position_ned_pack(2,1,&msg,123,99,99,-99,0,0,0);
  handleMavlink(msg); assert(localX==0);
  ready(); fcBaseMode=0; lastRangeMs=0; distanceCm=0;
  assert(!benchConditionsReady());
  ready(); localZ=-100; assert(startConditionsReady()); // AGL, not EKF-origin height
  distanceCm=30; assert(!startConditionsReady());
  ready(); handleBleCommand("CIRCLE:1"); assert(commandResult==std::string("ACCEPTED"));
  auto started=stateStartedMs; auto baseline=rcBaseline[0];
  fakeMillis+=100; rcPwm[0]+=50;
  handleBleCommand("FIGURE8:2"); assert(commandResult==std::string("BUSY"));
  assert(stateStartedMs==started && rcBaseline[0]==baseline && flightPattern==FlightPattern::CIRCLE);
  evaluateModeSwitchIntervention(); assert(circleState==CircleState::WAIT_GUIDED);
  rcPwm[5]=1800; evaluateModeSwitchIntervention(); assert(circleState==CircleState::WAIT_ALT_HOLD);
  handleBleCommand("FIGURE8:3"); assert(circleState==CircleState::WAIT_ALT_HOLD);
  simulate(FlightPattern::CIRCLE); simulate(FlightPattern::FIGURE8);
  ready(); flightPattern=FlightPattern::FIGURE8; startFlightCircle();
  fcCustomMode=COPTER_MODE_GUIDED; ++heartbeatSequence; updateCircle();
  fakeMillis+=ENTRY_HOLD_MS; freshData(); updateCircle();
  fakeMillis+=LEG_DURATION_MS; freshData(); updateCircle();
  assert(circleState==CircleState::EXIT_HOLD);
  fakeMillis+=EXIT_HOLD_MS; freshData(); updateCircle();
  assert(circleState==CircleState::WAIT_ALT_HOLD && completedLegs==0 && activeLeg==0);
  ready(); flightPattern=FlightPattern::CIRCLE; startFlightCircle();
  fcCustomMode=COPTER_MODE_GUIDED; ++heartbeatSequence; updateCircle();
  fakeMillis+=ENTRY_HOLD_MS; freshData(); updateCircle();
  fakeMillis+=LEG_DURATION_MS; freshData(); Serial1.writes.clear(); updateCircle();
  assert(Serial1.writes.size()==1); // no stray left-circle target at boundary
  mavlink_message_t decoded{}; mavlink_status_t status{};
  for(auto byte:Serial1.writes[0]) mavlink_parse_char(MAVLINK_COMM_1,byte,&decoded,&status);
  mavlink_set_position_target_local_ned_t target;
  mavlink_msg_set_position_target_local_ned_decode(&decoded,&target);
  assert(target.type_mask==2496 && std::abs(target.x-startX)<1e-5 && std::abs(target.y-startY)<1e-5);
  ready(); txChar.writes.clear();
  for(int i=0;i<60;++i) { fakeMillis+=8; freshData(); pumpBleTelemetry(); }
  assert(!txChar.writes.empty());
  if(argc>1) {
    std::ofstream out(argv[1]);
    for(auto &packet:txChar.writes) {
      assert(packet.size()<=20);
      for(auto byte:packet) out << std::hex << (int)(byte>>4) << (int)(byte&15);
      out << '\n';
    }
  }
  std::cout << "Flight state, geometry, admission, source filter, AGL and BLE packet tests passed\n";
}
