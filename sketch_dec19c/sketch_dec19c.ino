#include <Arduino.h>
#include <math.h>

// Change to 38 or 21 if your specific ESP32-S3 board wires its onboard RGB LED there.
#ifndef RGB_BUILTIN
  #define RGB_BUILTIN 48
#endif

static const uint8_t MAX_BRIGHTNESS = 70; // 0..255 (keep <= 90 to avoid washing out colors)

struct RGB {
  float r, g, b;
};

// Siri-inspired palette: Cyan -> Cobalt -> Violet -> Magenta -> Coral/Amber
static const RGB PALETTE[] = {
  {  0.0f, 210.0f, 255.0f }, // Cyan
  { 45.0f,  95.0f, 255.0f }, // Cobalt blue
  {155.0f,  55.0f, 255.0f }, // Violet
  {255.0f,  45.0f, 185.0f }, // Magenta
  {255.0f, 125.0f,  65.0f }  // Warm coral/amber
};
static const int PALETTE_COUNT = sizeof(PALETTE) / sizeof(PALETTE[0]);

static float smoothstep01(float x) {
  if (x < 0.0f) x = 0.0f;
  if (x > 1.0f) x = 1.0f;
  return x * x * (3.0f - 2.0f * x);
}

static RGB samplePalette(float pos) {
  while (pos < 0.0f) pos += PALETTE_COUNT;
  while (pos >= PALETTE_COUNT) pos -= PALETTE_COUNT;

  int i0 = (int)pos;
  int i1 = (i0 + 1) % PALETTE_COUNT;
  float t = smoothstep01(pos - i0);

  RGB out;
  out.r = PALETTE[i0].r + (PALETTE[i1].r - PALETTE[i0].r) * t;
  out.g = PALETTE[i0].g + (PALETTE[i1].g - PALETTE[i0].g) * t;
  out.b = PALETTE[i0].b + (PALETTE[i1].b - PALETTE[i0].b) * t;
  return out;
}

void setup() {
  pinMode(RGB_BUILTIN, OUTPUT);
}

void loop() {
  float t = millis() * 0.001f; // seconds

  // 1. Continuous color drift + secondary harmonic wave (simulates overlapping Siri ribbons)
  float palettePos = t * 0.42f + 0.35f * sinf(t * 1.15f);
  RGB base = samplePalette(palettePos);

  // 2. Organic breathing envelope (listening/thinking pulse)
  float breathA = 0.5f + 0.5f * sinf(t * 2.1f);
  float breathB = 0.5f + 0.5f * sinf(t * 3.7f + 1.2f);
  float shimmer = 0.5f + 0.5f * sinf(t * 9.5f);

  float envelope = 0.28f + 0.54f * (0.7f * breathA + 0.3f * breathB) + 0.10f * shimmer;
  if (envelope > 1.0f) envelope = 1.0f;

  // 3. Subtle gamma-ish curve so low-end transitions stay smooth
  float scale = powf(envelope, 1.4f) * (MAX_BRIGHTNESS / 255.0f);

  uint8_t r = (uint8_t)constrain(base.r * scale, 0.0f, 255.0f);
  uint8_t g = (uint8_t)constrain(base.g * scale, 0.0f, 255.0f);
  uint8_t b = (uint8_t)constrain(base.b * scale, 0.0f, 255.0f);

  neopixelWrite(RGB_BUILTIN, r, g, b); // ESP32-S3 RGB driver expects R, G, B order
  delay(16); // ~60 FPS
}