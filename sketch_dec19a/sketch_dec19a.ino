#include <Arduino.h>

#ifndef RGB_BUILTIN
  #define RGB_BUILTIN 48 // Change to 38 or 21 if your board uses another pin
#endif

static const uint8_t BRIGHTNESS = 30; // 0..255

void setup() {
  pinMode(RGB_BUILTIN, OUTPUT);
}

void loop() {
  // Green 1s
  neopixelWrite(RGB_BUILTIN, 0, BRIGHTNESS, 0);
  delay(1000);

  // Off 1s
  neopixelWrite(RGB_BUILTIN, 0, 0, 0);
  delay(1000);

  // Red 1s
  neopixelWrite(RGB_BUILTIN, BRIGHTNESS, 0, 0);
  delay(1000);

  // Off 1s
  neopixelWrite(RGB_BUILTIN, 0, 0, 0);
  delay(1000);
}