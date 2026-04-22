#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
Adafruit_MPU6050 mpu;
bool mpuOK = false;

const int  PIN[5]   = {1, 2, 6, 7, 5};
const char LABEL[5] = {'A','B','C','D','E'};

const int BEND_DELTA = 120;

int base[5] = {};

const float        WAVE_THR   = 1.2f;
const int          WAVE_PEAKS = 2;
const unsigned long WAVE_WIN  = 1400;
const unsigned long WAVE_DEB  = 120;
const unsigned long HI_HOLD   = 2000;

bool           gyroHigh  = false;
int            peakCount = 0;
unsigned long winStart   = 0;
unsigned long lastPeak   = 0;
bool           showHi     = false;
unsigned long hiAt       = 0;

char showing = '\0';

void drawBig(const char* txt) {
  if (txt[0] == showing) return;
  showing = txt[0];
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  int len = strlen(txt);
  int sz  = (len == 1) ? 8 : 5;
  oled.setTextSize(sz);
  oled.setCursor(max((128 - 6*sz*len) / 2, 0), max((64 - 8*sz) / 2, 0));
  oled.print(txt);
  oled.display();
}

void blank() {
  if (showing == '\0') return;
  showing = '\0';
  oled.clearDisplay();
  oled.display();
}

void drawBars(int dev[5]) {
  oled.clearDisplay();

  const int BAR_W    = 20;
  const int GAP      = 5;
  const int TOTAL_W  = 5 * BAR_W + 4 * GAP;
  const int LEFT     = (128 - TOTAL_W) / 2;
  const int MAX_H    = 44;
  const int BASE_Y   = 54;
  const int MAX_DEV  = BEND_DELTA * 2;

  int thrY = BASE_Y - (int)((float)BEND_DELTA / MAX_DEV * MAX_H);
  oled.drawFastHLine(LEFT, thrY, TOTAL_W, SSD1306_WHITE);

  for (int i = 0; i < 5; i++) {
    int x   = LEFT + i * (BAR_W + GAP);
    int h   = min((int)((float)dev[i] / MAX_DEV * MAX_H), MAX_H);
    if (h > 0) oled.fillRect(x, BASE_Y - h, BAR_W, h, SSD1306_WHITE);
    oled.drawRect(x, BASE_Y - MAX_H, BAR_W, MAX_H, SSD1306_WHITE);

    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(x + 6, BASE_Y + 2);
    oled.print(LABEL[i]);
  }
  oled.display();
  showing = '\0';
}

void calibrate() {
  oled.clearDisplay();
  oled.setTextSize(2);
  oled.setCursor(4, 20);
  oled.print("Open hand");
  oled.display();
  delay(1000);

  for (int i = 0; i < 5; i++) {
    long s = 0;
    for (int n = 0; n < 50; n++) { s += analogRead(PIN[i]); delay(5); }
    base[i] = s / 50;
    Serial.printf("base[%c]=%d\n", LABEL[i], base[i]);
  }
  oled.clearDisplay();
  oled.display();
  Serial.printf("Calibration done. Bend threshold: +/-%d\n", BEND_DELTA);
}

bool checkWave() {
  if (!mpuOK) return false;
  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);

  float gMax = max({fabsf(g.gyro.x), fabsf(g.gyro.y), fabsf(g.gyro.z)});
  bool  high = gMax > WAVE_THR;
  unsigned long now = millis();

  if (peakCount > 0 && (now - winStart) > WAVE_WIN) peakCount = 0;

  if (high && !gyroHigh && (now - lastPeak) > WAVE_DEB) {
    lastPeak = now;
    if (peakCount == 0) winStart = now;
    Serial.printf("[wave] peak %d  gMax=%.2f\n", ++peakCount, gMax);
    if (peakCount >= WAVE_PEAKS) { peakCount = 0; gyroHigh = high; return true; }
  }
  gyroHigh = high;
  return false;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(8, 9);
  analogReadResolution(12);

  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED fail"); for(;;) delay(1000);
  }

  if (mpu.begin()) {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    mpuOK = true;
  }

  calibrate();
}

void loop() {
  unsigned long now = millis();

  if (!showHi && checkWave()) {
    showHi = true; hiAt = now;
    showing = '\0';
    drawBig("Hi");
  }
  if (showHi) {
    if (now - hiAt < HI_HOLD) return;
    showHi = false;
    blank();
  }

  int dev[5];
  int bestDev = 0, bestIdx = -1;

  for (int i = 0; i < 5; i++) {
    dev[i] = abs(analogRead(PIN[i]) - base[i]);
    if (dev[i] > bestDev) { bestDev = dev[i]; bestIdx = i; }
  }

  if (bestDev >= BEND_DELTA) {
    char buf[2] = {LABEL[bestIdx], '\0'};
    drawBig(buf);
  } else {
    drawBars(dev);
  }

  static unsigned long dbg = 0;
  if (now - dbg > 400) {
    dbg = now;
    Serial.printf("DEV A:%4d B:%4d C:%4d D:%4d E:%4d (>=%d)\n",
      dev[0], dev[1], dev[2], dev[3], dev[4], BEND_DELTA);
  }
}