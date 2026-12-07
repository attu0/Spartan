#include <Arduino_RouterBridge.h>
#include <Wire.h>
#include <MadgwickAHRS.h>

#define MPU 0x68
#define MAG 0x2C
const float MAG_SCALE = 3750.0;     // LSB/G at ±8 G
const uint32_t LOOP_MS = 20;        // 50 Hz
const float RAD2DEG = 57.29578f;

Madgwick filter;

float gbias[3] = {0, 0, 0};
float mmin[3] = {1e9, 1e9, 1e9}, mmax[3] = {-1e9, -1e9, -1e9};
float moff[3] = {0, 0, 0}, msc[3] = {1, 1, 1};
float mraw[3] = {0, 0, 0};

void writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

int16_t s16be(uint8_t h, uint8_t l) { return (int16_t)((h << 8) | l); }
int16_t s16le(uint8_t l, uint8_t h) { return (int16_t)((h << 8) | l); }

float wrap360(float a) { while (a < 0) a += 360; while (a >= 360) a -= 360; return a; }

bool readIMU(float a[3], float g[3]) {
  uint8_t b[14];
  if (!readRegs(MPU, 0x3B, b, 14)) return false;
  for (int i = 0; i < 3; i++) {
    a[i] = s16be(b[2 * i], b[2 * i + 1]) / 16384.0;     // g
    g[i] = s16be(b[8 + 2 * i], b[9 + 2 * i]) / 131.0;   // deg/s
  }
  return true;
}

bool readMag() {                        // updates mraw only when new data is ready
  uint8_t st, m[6];
  if (!readRegs(MAG, 0x09, &st, 1) || !(st & 0x01)) return false;
  if (!readRegs(MAG, 0x01, m, 6)) return false;
  for (int i = 0; i < 3; i++) mraw[i] = s16le(m[2 * i], m[2 * i + 1]) / MAG_SCALE;
  return true;
}

void calibratedMag(float &cx, float &cy, float &cz) {
  cx = (mraw[0] - moff[0]) * msc[0];
  cy = (mraw[1] - moff[1]) * msc[1];
  cz = (mraw[2] - moff[2]) * msc[2];
}

void setup() {
  Bridge.begin();
  Monitor.begin();
  Wire.begin();
  Wire.setClock(400000);
  delay(2000);

  writeReg(MPU, 0x6B, 0x00);           // wake
  writeReg(MPU, 0x6A, 0x00);           // master mode off
  writeReg(MPU, 0x37, 0x02);           // bypass so the mag is visible
  delay(10);
  writeReg(MAG, 0x0B, 0x08);           // ±8 G
  writeReg(MAG, 0x0A, 0xCF);           // continuous mode
  delay(50);

  // 1) gyro bias: keep the board still
  Monitor.println("Keep the board STILL for 2 s (gyro bias)...");
  float a[3], g[3], sum[3] = {0, 0, 0};
  for (int i = 0; i < 100; i++) {
    if (readIMU(a, g)) for (int k = 0; k < 3; k++) sum[k] += g[k];
    delay(20);
  }
  for (int k = 0; k < 3; k++) gbias[k] = sum[k] / 100.0;

  // 2) mag calibration: rotate through all orientations
  Monitor.println("ROTATE the board in ALL directions for 15 s (mag calibration)...");
  uint32_t t0 = millis();
  while (millis() - t0 < 15000) {
    if (readMag()) {
      for (int k = 0; k < 3; k++) {
        if (mraw[k] < mmin[k]) mmin[k] = mraw[k];
        if (mraw[k] > mmax[k]) mmax[k] = mraw[k];
      }
    }
    delay(10);
  }
  float r[3], avg = 0;
  for (int k = 0; k < 3; k++) {
    moff[k] = (mmax[k] + mmin[k]) / 2;
    r[k] = (mmax[k] - mmin[k]) / 2;
    avg += r[k] / 3;
  }
  for (int k = 0; k < 3; k++) msc[k] = (r[k] > 0.01) ? avg / r[k] : 1.0;

  Monitor.print("mag offset: ");
  Monitor.print(moff[0], 3); Monitor.print(' ');
  Monitor.print(moff[1], 3); Monitor.print(' ');
  Monitor.println(moff[2], 3);

  // 3) Madgwick warm-up: hold still so it converges to the current orientation
  Monitor.println("Hold the board STILL again for 2 s (filter warm-up)...");
  filter.begin(1000.0 / LOOP_MS);
  delay(1500);
  readIMU(a, g);
  readMag();
  float wx, wy, wz;
  calibratedMag(wx, wy, wz);
  for (int i = 0; i < 3000; i++)
    filter.update(0, 0, 0, a[0], a[1], a[2], wx, wy, wz);

  Monitor.println("Running. Attitude is sent to main.py.");
}

void loop() {
  static uint32_t next = millis();
  static uint32_t n = 0;
  next += LOOP_MS;

  float a[3], g[3];
  if (readIMU(a, g)) {
    readMag();
    float cx, cy, cz;
    calibratedMag(cx, cy, cz);

    // gyro in deg/s, accel in g, mag normalized internally by the filter
    filter.update(g[0] - gbias[0], g[1] - gbias[1], g[2] - gbias[2],
                  a[0], a[1], a[2], cx, cy, cz);

    if (++n % 3 == 0) {                // ~16 Hz to Python
      float yaw   = wrap360(filter.getYawRadians() * RAD2DEG);
      float roll  = filter.getRollRadians() * RAD2DEG;
      float pitch = filter.getPitchRadians() * RAD2DEG;
      Bridge.notify("att", yaw, roll, pitch);
    }
  }

  int32_t wait = (int32_t)(next - millis());
  if (wait > 0) delay(wait);
  else if (wait < -(int32_t)LOOP_MS) next = millis();   // fell behind: resync
}