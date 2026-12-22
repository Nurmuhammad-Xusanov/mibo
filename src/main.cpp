// Mibo - ESP32-S3 Super Mini virtual pet keychain
//
// Board: esp32-s3-devkitc-1 (compatible with ESP32-S3 Super Mini)
//
//   WOKWI_SIM: 128x64 I2C SSD1306 (SDA=8, SCL=9) + pushbutton on GPIO 4
//   real HW (Super Mini): 128x64 SPI SH1106 on the right row of the board:
//              GND=GND, VCC=3V3, CLK=13, MOSI=12, RES=11, DC=10, CS=9
//              + capacitive touch on GPIO 4 (left row)
//
//   MPU6050 (GY-521): Wokwi SDA=8, SCL=9; real HW SDA=1, SCL=2 (left row).
//   Sampled at about 100 Hz.
//
// Build: pio run -e wokwi  |  pio run -e esp32s3_real

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <math.h>

#include <Adafruit_GFX.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

#ifdef WOKWI_SIM
  #include <Adafruit_SSD1306.h>
  #include <driver/gpio.h>
#else
  #include <Adafruit_SH110X.h>
#endif

#include <esp_sleep.h>

// RoboEyes also defines DEFAULT (for the center eye position), while the
// Arduino core defines DEFAULT for pin modes. Drop the core value first.
#undef DEFAULT
#include <FluxGarage_RoboEyes.h>

// ---------------- Pins ----------------
#ifdef WOKWI_SIM
static constexpr int PIN_I2C_SDA = 8;
static constexpr int PIN_I2C_SCL = 9;
static constexpr int PIN_PET     = 4;  // pushbutton to GND
#else
// ESP32-S3 Super Mini, USB-C at the top, front side:
//   left row : TX, RX, 1, 2, 3, 4, 5, 6, 7
//   right row: 5V, GND, 3V3, 13, 12, 11, 10, 9, 8
//
// The display uses the 7 right-row pins from GND to 9, in the same order
// as the 7-pin SH1106 SPI module (GND, VCC, CLK, MOSI, RES, DC, CS).
static constexpr int PIN_OLED_CLK  = 13;
static constexpr int PIN_OLED_MOSI = 12;
static constexpr int PIN_OLED_RST  = 11;
static constexpr int PIN_OLED_DC   = 10;
static constexpr int PIN_OLED_CS   = 9;

static constexpr int PIN_I2C_SDA = 1;  // left row, MPU6050
static constexpr int PIN_I2C_SCL = 2;
static constexpr int PIN_PET     = 4;  // left row, TOUCH4
#endif

// ---------------- Display ----------------
static constexpr int SCREEN_W = 128;
static constexpr int SCREEN_H = 64;

#ifdef WOKWI_SIM
  static constexpr uint8_t OLED_ADDR = 0x3C;
  Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1);
  using DisplayClass = Adafruit_SSD1306;
#else
  Adafruit_SH1106G display(SCREEN_W, SCREEN_H, &SPI,
                           PIN_OLED_DC, PIN_OLED_RST, PIN_OLED_CS);
  using DisplayClass = Adafruit_SH1106G;
#endif

// RoboEyes draws through the Adafruit GFX display object.
RoboEyes<DisplayClass> roboEyes(display);

// ---------------- IMU ----------------
Adafruit_MPU6050 mpu;
static bool mpuOk = false;

// ---------------- Pet state ----------------
static float filtAx = 0.0f;
static float filtAy = 0.0f;
static float filtG  = 1.0f;

static uint32_t lastSampleMs = 0;
static uint32_t lastActivityMs = 0;  // last motion or touch

static bool pettingActive = false;
static uint32_t pettingUntilMs = 0;

static bool angryActive = false;
static uint32_t angryUntilMs = 0;
static uint8_t angerCount = 0;
static uint32_t lastHitMs = 0;

static bool confusedActive = false;
static uint32_t confusedUntilMs = 0;

static bool tiredMode = false;
static bool displaySleeping = false;

// Touch auto-calibration (real hardware only)
#ifndef WOKWI_SIM
static bool touchEnabled = false;
static uint32_t touchBaseline = 0;
static uint32_t touchThreshold = 0;  // touched when touchRead() < threshold
#endif

// ---------------- Display helpers ----------------
static void drawHeart(int x, int y, int s) {
  // Small pixel heart. s = half width, drawn in white (color 1).
  const uint16_t color = 1;
  display.fillCircle(x - s / 2, y, max(1, s / 2), color);
  display.fillCircle(x + s / 2, y, max(1, s / 2), color);
  display.fillTriangle(x - s, y, x + s, y, x, y + s + 1, color);
}

static void drawHeartsOverlay() {
  drawHeart(18, 10, 4);
  drawHeart(110, 11, 4);
  drawHeart(32, 5, 2);
  drawHeart(96, 5, 2);
  display.display();  // push the hearts on top of the RoboEyes frame
}

static bool readPetInput() {
#ifdef WOKWI_SIM
  // Pushbutton to GND, active low.
  return digitalRead(PIN_PET) == LOW;
#else
  // Capacitive touch: value drops below the calibrated threshold when touched.
  if (!touchEnabled) return false;
  uint32_t v = (uint32_t)touchRead(PIN_PET);
  return v < touchThreshold;
#endif
}

static void wakeDisplay() {
  if (!displaySleeping) return;
  displaySleeping = false;
#ifdef WOKWI_SIM
  display.ssd1306_command(SSD1306_DISPLAYON);
#else
  display.oled_command(SH110X_DISPLAYON);
#endif
}

static void sleepDisplay() {
  if (displaySleeping) return;

  // Show one sleepy frame before switching the panel off.
  roboEyes.setMood(TIRED);
  roboEyes.setPosition(DEFAULT);
  roboEyes.update();
  delay(50);

#ifdef WOKWI_SIM
  display.ssd1306_command(SSD1306_DISPLAYOFF);
#else
  display.oled_command(SH110X_DISPLAYOFF);
#endif
  displaySleeping = true;
}

// ---------------- Tilt tracking ----------------
static void applyTilt(float ax, float ay) {
  // Deadzone stops the eyes from jittering when the device is level.
  // Swap the signs here if the MPU6050 is mounted rotated on your board.
  const float dz = 1.8f;  // m/s^2, about 10 degrees of tilt

  const bool left  = ax < -dz;
  const bool right = ax > dz;
  const bool up    = ay < -dz;
  const bool down  = ay > dz;

  uint8_t pos = DEFAULT;
  if (up && left)        pos = NW;
  else if (up && right)  pos = NE;
  else if (down && left) pos = SW;
  else if (down && right) pos = SE;
  else if (up)           pos = N;
  else if (down)         pos = S;
  else if (left)         pos = W;
  else if (right)        pos = E;

  roboEyes.setPosition(pos);
}

// ---------------- Power saving ----------------
static float readTotalG() {
  if (!mpuOk) return 1.0f;
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  return sqrtf(a.acceleration.x * a.acceleration.x +
               a.acceleration.y * a.acceleration.y +
               a.acceleration.z * a.acceleration.z) / 9.80665f;
}

static void enterLightSleep() {
  sleepDisplay();
  Serial.println("POWER: light sleep");

  for (;;) {
#ifdef WOKWI_SIM
    // In Wokwi the button wakes the chip directly through GPIO wakeup.
    gpio_wakeup_enable((gpio_num_t)PIN_PET, GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();
#endif
    // Periodic timer wake lets the real board poll the touch pad.
    esp_sleep_enable_timer_wakeup(500ULL * 1000ULL);  // 500 ms

    esp_light_sleep_start();

#ifdef WOKWI_SIM
    uint32_t causes = esp_sleep_get_wakeup_causes();
    gpio_wakeup_disable((gpio_num_t)PIN_PET);
    if (causes & (1UL << ESP_SLEEP_WAKEUP_GPIO)) {
      break;  // button press, even if it was released quickly
    }
#endif
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);

    if (readPetInput()) break;              // touch / button held
    if (fabsf(readTotalG() - 1.0f) >= 0.12f) break;  // moved
    // Otherwise stay asleep and wait for the next timer tick.
    delay(5);  // keeps the loop gentle if a simulator skips light sleep
  }

  wakeDisplay();
  Serial.println("POWER: wake");
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(115200);
  delay(200);

  // Lower CPU frequency to save battery on the keychain.
  setCpuFrequencyMhz(80);

  // I2C bus: MPU6050 in both modes, SSD1306 in Wokwi.
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);

#ifdef WOKWI_SIM
  pinMode(PIN_PET, INPUT_PULLUP);

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("SSD1306 init failed");
    for (;;) delay(1000);
  }
#else
  // SPI display: SH1106 (1.3" 128x64, 4-wire SPI).
  SPI.begin(PIN_OLED_CLK, -1, PIN_OLED_MOSI, PIN_OLED_CS);
  delay(50);
  if (!display.begin(0, true)) {  // address is ignored in SPI mode
    Serial.println("SH1106 init failed");
    for (;;) delay(1000);
  }

  // Capacitive touch calibration: read the pad while it is untouched.
  uint32_t sum = 0;
  const int samples = 16;
  for (int i = 0; i < samples; i++) {
    sum += (uint32_t)touchRead(PIN_PET);
    delay(10);
  }
  touchBaseline = sum / samples;

  if (touchBaseline >= 5) {
    touchThreshold = (touchBaseline * 65) / 100;
    touchEnabled = touchThreshold > 0;
  }
  Serial.printf("Touch baseline=%lu threshold=%lu enabled=%d\n",
                (unsigned long)touchBaseline,
                (unsigned long)touchThreshold,
                touchEnabled ? 1 : 0);
#endif

  display.clearDisplay();
  display.display();

  // MPU6050 init (GY-521 is normally at 0x68).
  mpuOk = mpu.begin(0x68, &Wire);
  if (!mpuOk) {
    Serial.println("MPU6050 not found at 0x68, trying 0x69...");
    mpuOk = mpu.begin(0x69, &Wire);
  }
  if (mpuOk) {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    Serial.println("MPU6050 OK");
  } else {
    Serial.println("MPU6050 init failed (continuing without motion)");
  }

  // RoboEyes init.
  roboEyes.begin(SCREEN_W, SCREEN_H, 60);
  roboEyes.setAutoblinker(ON, 3, 2);
  roboEyes.setIdleMode(ON, 2, 2);
  roboEyes.setMood(DEFAULT);
  roboEyes.setPosition(DEFAULT);

  lastSampleMs = millis();
  lastActivityMs = millis();

  Serial.println("Mibo booted.");
}

// ---------------- Loop ----------------
void loop() {
  const uint32_t now = millis();

  // 100 Hz sensor tick. Between ticks, keep the eyes and hearts smooth.
  if (now - lastSampleMs < 10) {
    roboEyes.update();
    if (pettingActive) drawHeartsOverlay();
    delay(1);
    return;
  }
  lastSampleMs = now;

  // --- Petting input ---
  if (readPetInput()) {
    lastActivityMs = now;

    if (!pettingActive) {
      pettingActive = true;
      pettingUntilMs = now + 2500;
      angryActive = false;
      angerCount = 0;
      confusedActive = false;
      tiredMode = false;
      roboEyes.setMood(HAPPY);
      roboEyes.anim_laugh();
      Serial.println("PET: happy + laugh");
    }
  }

  // --- Read MPU6050 ---
  float ax = 0.0f;
  float ay = 0.0f;
  float az = 9.80665f;
  if (mpuOk) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    ax = a.acceleration.x;
    ay = a.acceleration.y;
    az = a.acceleration.z;
  }

  const float totalG = sqrtf(ax * ax + ay * ay + az * az) / 9.80665f;
  filtG = filtG * 0.85f + totalG * 0.15f;

  // Any movement above the "still" band counts as activity.
  if (fabsf(filtG - 1.0f) >= 0.12f) {
    lastActivityMs = now;
    if (tiredMode && !angryActive && !pettingActive && !confusedActive) {
      tiredMode = false;
      roboEyes.setMood(DEFAULT);
    }
  }

  // --- Shake / impact detection ---
  const uint32_t impactDebounceMs = 600;

  if (totalG > 2.3f && (now - lastHitMs > impactDebounceMs)) {
    // Hit or drop: angry for 3 seconds, or 6 seconds from the 3rd hit.
    lastHitMs = now;
    angerCount++;
    angryActive = true;
    angryUntilMs = now + ((angerCount >= 3) ? 6000UL : 3000UL);
    confusedActive = false;
    pettingActive = false;
    tiredMode = false;
    roboEyes.setMood(ANGRY);
    Serial.printf("HIT: %.2fG, count=%u, angry for %lu ms\n",
                  totalG, angerCount,
                  (unsigned long)((angerCount >= 3) ? 6000UL : 3000UL));
  } else if (totalG > 1.6f && totalG <= 2.3f &&
             (now - lastHitMs > impactDebounceMs) && !angryActive) {
    // Shake: confused, then recover to TIRED/DEFAULT.
    lastHitMs = now;
    confusedActive = true;
    confusedUntilMs = now + 1200;
    pettingActive = false;
    roboEyes.setMood(TIRED);
    roboEyes.anim_confused();
    Serial.printf("SHAKE: %.2fG, confused\n", totalG);
  }

  // --- State timeouts ---
  if (pettingActive && (int32_t)(now - pettingUntilMs) >= 0) {
    pettingActive = false;
    roboEyes.setMood(tiredMode ? TIRED : DEFAULT);
  }

  if (confusedActive && (int32_t)(now - confusedUntilMs) >= 0) {
    confusedActive = false;
    if (!angryActive && !pettingActive) {
      roboEyes.setMood(tiredMode ? TIRED : DEFAULT);
    }
  } else if (confusedActive && !roboEyes.confused) {
    // RoboEyes' confused animation is a 0.5 s one-shot; repeat it while confused.
    roboEyes.anim_confused();
  }

  if (angryActive && (int32_t)(now - angryUntilMs) >= 0) {
    angryActive = false;
    if (!pettingActive) {
      roboEyes.setMood(tiredMode ? TIRED : DEFAULT);
    }
  }

  // Slow anger decay: 60 s without a hit resets the hit count.
  if (angerCount > 0 && !angryActive && (now - lastHitMs > 60000UL)) {
    angerCount = 0;
  }

  // Keep laughing for the whole 2.5 s petting window (the library anim is 0.5 s).
  if (pettingActive && !roboEyes.laugh) {
    roboEyes.anim_laugh();
  }

  // --- Tilt tracking (smoothed) ---
  filtAx = filtAx * 0.80f + ax * 0.20f;
  filtAy = filtAy * 0.80f + ay * 0.20f;

  if (!confusedActive) {
    applyTilt(filtAx, filtAy);
  }

  // --- Power saving ---
  const uint32_t idleMs = now - lastActivityMs;

  if (!tiredMode && idleMs >= 20000UL &&
      !angryActive && !pettingActive && !confusedActive) {
    tiredMode = true;
    roboEyes.setMood(TIRED);
    Serial.println("POWER: tired mode");
  }

  if (idleMs >= 35000UL &&
      !angryActive && !pettingActive && !confusedActive) {
    enterLightSleep();
    // After a wake, start a fresh idle period and show the default face.
    lastActivityMs = millis();
    lastSampleMs = millis();
    tiredMode = false;
    roboEyes.setMood(DEFAULT);
    return;
  }

  // --- Render ---
  roboEyes.update();
  if (pettingActive) {
    drawHeartsOverlay();
  }
}
