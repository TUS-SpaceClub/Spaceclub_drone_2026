#pragma once
#include "Arduino.h"
#define BLENotify 1
#define BLEWrite 2
#define BLEWriteWithoutResponse 4
struct BLECharacteristic {
  std::vector<std::vector<uint8_t>> writes;
  bool subscribedValue = true;
  BLECharacteristic(const char *, int, int) {}
  bool subscribed() { return subscribedValue; }
  int writeValue(const uint8_t *p, int n) { writes.emplace_back(p,p+n); return 1; }
};
struct BLEStringCharacteristic {
  BLEStringCharacteristic(const char *, int, int) {}
  bool written() { return false; }
  String value() { return ""; }
};
struct BLEService {
  BLEService(const char *) {}
  template<class T> void addCharacteristic(T&) {}
};
struct FakeBLE {
  bool begin() { return true; }
  void poll() {}
  void setLocalName(const char *) {}
  void setAdvertisedService(BLEService &) {}
  void addService(BLEService &) {}
  void advertise() {}
};
extern FakeBLE BLE;
