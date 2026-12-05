// Host (PC) stand-ins for the Arduino core + Servo library, used ONLY by
// tools/test_firmware_host.py to compile and exercise the real firmware logic with g++.
// Serial input comes from stdin, Serial output goes to stdout, servo writes to stderr.
#pragma once
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <chrono>
#include <unistd.h>
#include <fcntl.h>
#define F(x) (x)

inline unsigned long millis() {
  using namespace std::chrono;
  static auto t0 = steady_clock::now();
  return (unsigned long)duration_cast<milliseconds>(steady_clock::now() - t0).count();
}

struct HostSerial {
  int pending = -1;
  bool eof = false;
  void begin(long) { fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK); }
  int available() {
    if (pending >= 0) return 1;
    unsigned char c;
    ssize_t n = ::read(0, &c, 1);
    if (n == 1) { pending = c; return 1; }
    if (n == 0) eof = true;
    return 0;
  }
  int read() { int c = pending; pending = -1; return c; }
  template <typename T> void print(T v) { printv(v); fflush(stdout); }
  template <typename T> void println(T v) { printv(v); std::printf("\n"); fflush(stdout); }
  void printv(const char *s) { std::printf("%s", s); }
  void printv(char c) { std::printf("%c", c); }
  void printv(int v) { std::printf("%d", v); }
  void printv(long v) { std::printf("%ld", v); }
};
static HostSerial Serial;

class Servo {
 public:
  void attach(int pin) { pin_ = pin; }
  void write(int deg) { std::fprintf(stderr, "SERVO D%d %d\n", pin_, deg); fflush(stderr); }
 private:
  int pin_ = -1;
};
