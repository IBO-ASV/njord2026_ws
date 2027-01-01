#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2
extern int mock_pin_state[64];
inline unsigned long millis() {return 100;}
inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int value) {mock_pin_state[pin] = value;}
inline int digitalRead(int pin) {return mock_pin_state[pin];}
inline bool ledcAttach(int, int, int) {return true;}
inline bool ledcWrite(int, unsigned) {return true;}
inline bool ledcDetach(int) {return true;}
struct MockSerial
{
  std::vector < uint8_t > sent;
  void begin(int) {}
  int available() {return 0;}
  int read() {return -1;}
  size_t write(const uint8_t * bytes, size_t count)
  {
    sent.insert(sent.end(), bytes, bytes + count);
    return count;
  }
};
extern MockSerial Serial;
