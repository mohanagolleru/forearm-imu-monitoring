#include <Wire.h>
#include <math.h>

const uint8_t  MPU_ADDR   = 0x68;
const long     BAUD       = 250000;
const uint32_t I2C_HZ     = 100000;

const float GYRO_LSB = 65.5f;
const float ACC_LSB  = 8192.0f;

const float   W_MOVE    = 10.0f;
const float   W_QUIET   = 5.0f;
const float   ACC_TOL   = 0.05f;
const float   TILT_HOLD = 12.0f;
const uint8_t N_MOVE    = 10;
const uint8_t N_HOLD    = 15;
const uint8_t N_REST    = 50;

const uint8_t R_SMPLRT_DIV  = 0x19;
const uint8_t R_CONFIG      = 0x1A;
const uint8_t R_GYRO_CFG    = 0x1B;
const uint8_t R_ACCEL_CFG   = 0x1C;
const uint8_t R_INT_PIN_CFG = 0x37;
const uint8_t R_INT_ENABLE  = 0x38;
const uint8_t R_INT_STATUS  = 0x3A;
const uint8_t R_DATA        = 0x3B;
const uint8_t R_PWR_MGMT_1  = 0x6B;
const uint8_t R_WHO_AM_I    = 0x75;

enum { ST_REST = 0, ST_REACH = 1, ST_HOLD = 2, ST_RETURN = 3 };

struct Raw { int16_t ax, ay, az, t, gx, gy, gz; };

float    gBias[3] = {0, 0, 0};
float    restVec[3] = {0, 0, 1};
bool     restSet = false;
float    accF[3] = {0, 0, 0};
bool     accFInit = false;

float    wBuf[5] = {0, 0, 0, 0, 0};
uint8_t  wIdx = 0;

uint32_t seq = 0;
uint8_t  state = ST_REST;
uint16_t trial = 0;
uint8_t  cond = 1;
bool     plotter = false;

uint8_t  moveCount = 0, stillCount = 0;
uint32_t lastQuietT = 0, stillStartT = 0, onsetT = 0, holdT = 0;
uint16_t peak10 = 0;
uint32_t cycOut = 0, reachOut = 0;
uint16_t pkOut = 0;
bool     lastNoHold = false;

bool     errPending = false;
uint8_t  consecErr = 0;
uint32_t errTotal = 0;

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, n) != n) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool setupMPU() {
  if (!writeReg(R_PWR_MGMT_1, 0x80)) return false;
  delay(100);
  bool ok = true;
  ok &= writeReg(R_PWR_MGMT_1, 0x01);
  delay(10);
  ok &= writeReg(R_SMPLRT_DIV, 9);
  ok &= writeReg(R_CONFIG, 0x04);
  ok &= writeReg(R_GYRO_CFG, 0x08);
  ok &= writeReg(R_ACCEL_CFG, 0x08);
  ok &= writeReg(R_INT_PIN_CFG, 0x00);
  ok &= writeReg(R_INT_ENABLE, 0x01);
  uint8_t who = 0;
  ok &= readRegs(R_WHO_AM_I, &who, 1);
  Serial.print(F("#WHO_AM_I,0x")); Serial.println(who, HEX);
  return ok;
}

int8_t readSample(Raw &s) {
  uint8_t st;
  if (!readRegs(R_INT_STATUS, &st, 1)) return -1;
  if (!(st & 0x01)) return 0;
  uint8_t b[14];
  if (!readRegs(R_DATA, b, 14)) return -1;
  s.ax = (int16_t)((b[0]  << 8) | b[1]);
  s.ay = (int16_t)((b[2]  << 8) | b[3]);
  s.az = (int16_t)((b[4]  << 8) | b[5]);
  s.t  = (int16_t)((b[6]  << 8) | b[7]);
  s.gx = (int16_t)((b[8]  << 8) | b[9]);
  s.gy = (int16_t)((b[10] << 8) | b[11]);
  s.gz = (int16_t)((b[12] << 8) | b[13]);
  return 1;
}

bool nextSample(Raw &s) {
  uint32_t t0 = millis();
  while (millis() - t0 < 100) {
    int8_t r = readSample(s);
    if (r == 1) return true;
    if (r < 0) { errTotal++; delay(2); }
  }
  return false;
}

void calibrateGyro() {
  Serial.println(F("#CAL_START keep the sensor still"));
  const uint16_t N = 200;
  float sum[3] = {0, 0, 0}, sq[3] = {0, 0, 0}, tsum = 0;
  uint16_t got = 0;
  Raw s;
  for (uint16_t i = 0; i < N; i++) {
    if (!nextSample(s)) continue;
    float g[3] = {(float)s.gx, (float)s.gy, (float)s.gz};
    for (uint8_t k = 0; k < 3; k++) { sum[k] += g[k]; sq[k] += g[k] * g[k]; }
    tsum += s.t;
    got++;
  }
  if (got < N / 2) { Serial.println(F("#CAL_FAIL no data")); return; }
  float noise = 0;
  for (uint8_t k = 0; k < 3; k++) {
    gBias[k] = sum[k] / got;
    float var = sq[k] / got - gBias[k] * gBias[k];
    noise += (var > 0 ? var : 0);
  }
  noise = sqrt(noise) / GYRO_LSB;
  Serial.print(F("#CAL,"));
  Serial.print(gBias[0] / GYRO_LSB, 3); Serial.print(',');
  Serial.print(gBias[1] / GYRO_LSB, 3); Serial.print(',');
  Serial.print(gBias[2] / GYRO_LSB, 3); Serial.print(',');
  Serial.print(noise, 3); Serial.print(',');
  Serial.println(tsum / got / 340.0f + 36.53f, 2);
  if (noise > 1.0f) Serial.println(F("#CAL_WARN sensor moved during calibration, send c again"));
}

void storeRest() {
  const uint8_t N = 50;
  float sum[3] = {0, 0, 0};
  uint8_t got = 0;
  Raw s;
  for (uint8_t i = 0; i < N; i++) {
    if (!nextSample(s)) continue;
    sum[0] += s.ax; sum[1] += s.ay; sum[2] += s.az;
    got++;
  }
  if (got < N / 2) { Serial.println(F("#REST_FAIL no data")); return; }
  for (uint8_t k = 0; k < 3; k++) restVec[k] = sum[k] / got;
  restSet = true;
  Serial.print(F("#REST,"));
  Serial.print(restVec[0] / ACC_LSB, 3); Serial.print(',');
  Serial.print(restVec[1] / ACC_LSB, 3); Serial.print(',');
  Serial.println(restVec[2] / ACC_LSB, 3);
}

void endTrial(bool hadHold) {
  cycOut   = stillStartT - onsetT;
  reachOut = hadHold ? (holdT - onsetT) : 0;
  pkOut    = peak10;
  lastNoHold = !hadHold;
  state = ST_REST;
  Serial.print(F("#TRIAL,")); Serial.print(trial);
  Serial.print(','); Serial.print(cond);
  Serial.print(','); Serial.print(cycOut);
  Serial.print(','); Serial.print(reachOut);
  Serial.print(','); Serial.print(pkOut / 10.0f, 1);
  Serial.print(','); Serial.println(hadHold ? 1 : 0);
}

void updatePhase(float w, uint16_t w10, float amag, float tilt, uint32_t t) {
  bool quiet = w < W_QUIET;
  bool still = quiet && fabs(amag - 1.0f) < ACC_TOL;
  if (quiet) lastQuietT = t;
  if (still) { if (stillCount == 0) stillStartT = t; if (stillCount < 255) stillCount++; }
  else stillCount = 0;
  if (w > W_MOVE) { if (moveCount < 255) moveCount++; } else moveCount = 0;
  if (state != ST_REST && w10 > peak10) peak10 = w10;

  switch (state) {
    case ST_REST:
      if (moveCount >= N_MOVE) {
        state = ST_REACH; trial++;
        onsetT = lastQuietT;
        peak10 = w10; holdT = 0;
      }
      break;
    case ST_REACH:
      if (stillCount >= N_HOLD && tilt >= TILT_HOLD) { state = ST_HOLD; holdT = stillStartT; }
      else if (stillCount >= N_REST && tilt < TILT_HOLD) endTrial(false);
      break;
    case ST_HOLD:
      if (moveCount >= N_MOVE) state = ST_RETURN;
      break;
    case ST_RETURN:
      if (stillCount >= N_REST && tilt < TILT_HOLD) endTrial(true);
      else if (stillCount >= N_HOLD && tilt >= TILT_HOLD) state = ST_HOLD;
      break;
  }
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'c': calibrateGyro(); break;
      case 'r': storeRest(); break;
      case '1': case '2': case '3': cond = c - '0'; Serial.print(F("#COND,")); Serial.println(cond); break;
      case 'n': trial = 0; cycOut = reachOut = 0; pkOut = 0; lastNoHold = false; state = ST_REST;
                Serial.println(F("#RESET")); break;
      case 'p': plotter = !plotter; break;
      default: break;
    }
  }
}

void setup() {
  Serial.begin(BAUD);
  Wire.begin();
  Wire.setClock(I2C_HZ);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif
  Serial.println(F("#BOOT forearm_imu_logger"));
  while (!setupMPU()) {
    Serial.println(F("#NO_MPU check wiring (VCC 5V, GND, SCL A5, SDA A4)"));
    delay(1000);
  }
  delay(200);
  calibrateGyro();
  Serial.println(F("#READY strap on, rest at start mark, then send r"));
}

void loop() {
  handleSerial();

  Raw s;
  int8_t r = readSample(s);
  if (r == 0) return;
  if (r < 0) {
    errPending = true; errTotal++;
    if (++consecErr >= 5) {
      Serial.print(F("#REINIT,")); Serial.println(errTotal);
      setupMPU(); consecErr = 0;
    }
    return;
  }
  consecErr = 0;

  uint32_t t = millis();
  seq++;

  float gx = s.gx - gBias[0], gy = s.gy - gBias[1], gz = s.gz - gBias[2];
  float wNow = sqrt(gx * gx + gy * gy + gz * gz) / GYRO_LSB;
  wBuf[wIdx] = wNow; wIdx = (wIdx + 1) % 5;
  float w = (wBuf[0] + wBuf[1] + wBuf[2] + wBuf[3] + wBuf[4]) / 5.0f;
  uint16_t w10 = (uint16_t)(w * 10.0f + 0.5f);

  float a[3] = {(float)s.ax, (float)s.ay, (float)s.az};
  if (!accFInit) { for (uint8_t k = 0; k < 3; k++) accF[k] = a[k]; accFInit = true; }
  for (uint8_t k = 0; k < 3; k++) accF[k] += 0.2f * (a[k] - accF[k]);
  float amag = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]) / ACC_LSB;

  float tilt = 0;
  if (restSet) {
    float dot = accF[0] * restVec[0] + accF[1] * restVec[1] + accF[2] * restVec[2];
    float n1 = sqrt(accF[0] * accF[0] + accF[1] * accF[1] + accF[2] * accF[2]);
    float n2 = sqrt(restVec[0] * restVec[0] + restVec[1] * restVec[1] + restVec[2] * restVec[2]);
    float c = (n1 > 0 && n2 > 0) ? dot / (n1 * n2) : 1.0f;
    if (c > 1.0f) c = 1.0f;
    if (c < -1.0f) c = -1.0f;
    tilt = acos(c) * 57.29578f;
    updatePhase(w, w10, amag, tilt, t);
  }

  uint8_t flag = 0;
  if (errPending) flag |= 1;
  if (s.gx > 32700 || s.gx < -32700 || s.gy > 32700 || s.gy < -32700 || s.gz > 32700 || s.gz < -32700) flag |= 2;
  if (s.ax > 32700 || s.ax < -32700 || s.ay > 32700 || s.ay < -32700 || s.az > 32700 || s.az < -32700) flag |= 4;
  if (lastNoHold) flag |= 8;
  errPending = false;

  if (plotter) {
    Serial.print(F("w:"));      Serial.print(w, 1);
    Serial.print(F(",tilt:"));  Serial.print(tilt, 1);
    Serial.print(F(",phase_x20:")); Serial.println(state * 20);
    return;
  }

  char buf[128];
  snprintf(buf, sizeof(buf),
           "$%lu,%lu,%d,%d,%d,%ld,%ld,%ld,%d,%u,%u,%u,%u,%u,%u,%lu,%lu,%u\n",
           (unsigned long)seq, (unsigned long)t,
           s.ax, s.ay, s.az,
           (long)(gx >= 0 ? gx + 0.5f : gx - 0.5f),
           (long)(gy >= 0 ? gy + 0.5f : gy - 0.5f),
           (long)(gz >= 0 ? gz + 0.5f : gz - 0.5f),
           s.t, w10, (unsigned)(tilt + 0.5f), (unsigned)state, (unsigned)trial,
           (unsigned)cond, (unsigned)flag, (unsigned long)cycOut, (unsigned long)reachOut, (unsigned)pkOut);
  Serial.write(buf);
}
