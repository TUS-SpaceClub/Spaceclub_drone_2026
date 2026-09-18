#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
#include <algorithm>
using std::isfinite;
#define D0 0
extern uint32_t fakeMillis;
inline uint32_t millis() { return fakeMillis; }
class String {
  std::string text;
public:
  String(const char *s = "") : text(s) {}
  String(const std::string &s) : text(s) {}
  String(unsigned char n) : text(std::to_string(n)) {}
  const char *c_str() const { return text.c_str(); }
  size_t length() const { return text.size(); }
  int indexOf(char c) const { auto i=text.find(c); return i==std::string::npos ? -1 : (int)i; }
  String substring(int a) const { return text.substr(a); }
  String substring(int a, int b) const { return text.substr(a,b-a); }
  bool operator==(const char *s) const { return text==s; }
  bool operator!=(const char *s) const { return text!=s; }
  friend String operator+(const char *a, const String &b) { return std::string(a)+b.text; }
};
struct FakeSerial {
  std::vector<std::vector<uint8_t>> writes;
  void begin(unsigned long) {}
  operator bool() const { return true; }
  template<class... T> void print(T...) {}
  template<class... T> void println(T...) {}
  int available() { return 0; }
  int read() { return -1; }
  size_t write(const uint8_t *p, size_t n) { writes.emplace_back(p,p+n); return n; }
};
extern FakeSerial Serial, Serial1;
