/*
  Arduino Nano  -  MPU6050 + GY-271 magnetometer (QMC5883L or HMC5883L)
  EMF rejection tuning for the user's reported +/-20 degree compass deflection.
  Calibrated, filtered ROLL / PITCH / YAW for the Raspberry Pi script 13_decV1.py

  Wiring (both sensors on the same I2C bus):
      SDA -> A4      SCL -> A5      VCC -> 5V (or 3.3V, check your modules)   GND -> GND

  Libraries: EEPROM (Arduino core) and Servo (for the eight ESC signal outputs).
  I2C is done in software on A4/A5 (see the I2C section for why).

  Eight-thruster control:
    ESC1..ESC8 -> D2..D9 (T1..T8 order)
    Host sends DOF,surge,sway,heave,roll,pitch,yaw at least every 500 ms.
    Each DOF input is normalized to [-1,+1]. STOP or serial timeout -> neutral.
    Zero yaw input enables compass heading hold; nonzero yaw input is manual yaw.
    All outputs use the exact 6x8 sign matrix supplied for this AUV.

  What this sketch does
    Calibration:
      - first firmware start: 45 s 3D magnetometer sweep, then 10-15 s stationary gyro calibration
      - gyro calibration is rejected and retried if noise / drift / motion is detected
      - magnetometer hard/soft-iron offsets are saved in EEPROM and reused on later boots
      - send 'm' to redo the 45 s magnetometer sweep and stationary gyro calibration
      - level reference: startup roll/pitch become 0 (LEVEL_ON_STARTUP)
    Filtering:
      - MPU6050 hardware low-pass filter (44 Hz)
      - gyro dead-band (removes tiny drift when still)
      - low-pass filter on accelerometer and magnetometer
      - complementary filter: gyro (short term) + accelerometer (long term)
        for roll/pitch, ignoring the accelerometer when it sees > 0.15 g of motion
      - tilt-compensated compass heading fused with the gyro for yaw
      - filter starts from the measured angles, so the very first row is already settled
    Reliability:
      - I2C timeout, so a glitch on the bus cannot freeze the Nano
      - a magnetometer that stops updating is detected and re-initialised
      - a missing / lost magnetometer is searched for again every 2 s
      - if the compass turns the opposite way to the gyro (wrong MAG_SIGN),
        it is ignored for yaw and a warning is printed
      - all I2C addresses found are listed at startup (for troubleshooting)
      - hardware watchdog: if the Nano ever freezes (e.g. an I2C glitch inside the
        Wire library) it resets itself within 1 s and RESUMES with the same gyro
        bias, angles and row numbers (kept in RAM that survives a reset), so the
        output just continues after a short gap - no recalibration, no jump
      - a reset from the serial port (Raspberry Pi reconnecting) resumes the same way;
        a power-on, or the 'c' command, does a fresh calibration

  Serial commands (115200 baud):
      m      -> magnetometer calibration (45 s 3D sweep) + stationary gyro calibration
      c      -> redo 10-15 s gyro / level calibration (keep still)
      PING   -> reply PONG,NANO_8DOF
      STATUS -> print yaw/compass/failsafe status
      STOP   -> immediately set all ESC outputs to neutral
      DOF,surge,sway,heave,roll,pitch,yaw -> 6-axis mixer command, each -1..+1

  Output (10 rows/s):
      NO | ROLL | PITCH | FUSED_YAW | MAG_X | MAG_Y | MAG_Z | RAW_HEADING | FILTERED_HEADING | MPU_ERR | MAG_ERR | MAG_VALID | MAG_TRUSTED | YAW_RATE | ESC_FAILSAFE
*/

#include <EEPROM.h>
#include <math.h>
#include <avr/wdt.h>
#include <Servo.h>

// ============================== SETTINGS ===================================

const long     SERIAL_BAUD        = 115200;

// =========================== 8-THRUSTER OUTPUT ==============================
// ESC1..ESC8 are attached to Nano pins D2..D9 in T1..T8 matrix order.
// These values assume reversible PWM ESCs with 1500 us neutral.
// VERIFY the neutral/min/max pulse range in your ESC manual before powering motors.
const uint8_t  ESC_COUNT           = 8;
const uint8_t  ESC_PINS[ESC_COUNT] = {2, 3, 4, 5, 6, 7, 8, 9};
// Set an entry to -1 only if that physical thruster runs opposite to the
// required direction; leave +1 for normal polarity.
const int8_t   THRUSTER_POLARITY[ESC_COUNT] = {1, 1, 1, 1, 1, 1, 1, 1};
const int      ESC_MIN_US          = 1000;
const int      ESC_NEUTRAL_US      = 1500;
const int      ESC_MAX_US          = 2000;
const uint16_t ESC_UPDATE_MS       = 20;    // 50 Hz ESC command refresh
const uint16_t ESC_FAILSAFE_MS     = 500;   // no DOF command -> neutral all motors
const float    MIX_DEADBAND        = 0.015f;

// Normalized 6-DOF inputs: [-1.0, +1.0].
// Serial command: DOF,surge,sway,heave,roll,pitch,yaw\n
// Conservative heading-hold PD gains. Tune in a safe test tank, not in open water.
const float    YAW_HOLD_KP         = 0.012f;  // normalized output per degree of heading error
const float    YAW_HOLD_KD         = 0.025f;  // normalized output per deg/s yaw rate
const float    YAW_HOLD_MAX        = 0.35f;   // reserve authority for translation/other axes
const float    YAW_HOLD_DEADBAND   = 1.0f;    // degrees
const float    YAW_RATE_DEADBAND   = 0.5f;    // deg/s
const float    YAW_MANUAL_THRESHOLD= 0.04f;   // above this, yaw command is manual rotation
const float    YAW_GYRO_DAMPING    = 0.015f;  // rate damping while compass is unavailable
const float    YAW_GYRO_DAMP_MAX   = 0.15f;
// I2C is done in software on A4 (SDA) / A5 (SCL). The Nano's hardware I2C + Wire library
// froze for good on this hardware (a bus glitch after reading the QMC5883P left the Wire
// interrupt waiting forever with interrupts off). Software I2C has no interrupts and a
// timeout on every wait, so a glitch can only fail one read, never freeze the Nano.
#ifndef I2C_HALF_US
#define I2C_HALF_US 5           // half clock period in us (5 -> roughly 70-80 kHz)
#endif

const bool     LEVEL_ON_STARTUP   = true;     // startup roll/pitch are reported as 0
const bool     USE_MAG_FOR_YAW    = true;     // false = gyro-only yaw (drifts slowly)
const float    DECLINATION_DEG    = 0.0;      // magnetic declination (India ~ 0 to -1)

const uint16_t CAL_SAMPLES        = 1500;     // about 10-15 s of stationary gyro samples
const float    GYRO_STILL_STD     = 0.30f;    // maximum per-axis gyro standard deviation (deg/s)
const float    GYRO_HALF_MEAN_DIFF = 0.15f;   // first-half vs second-half bias stability (deg/s)
const float    ACC_HALF_DIFF_G     = 0.025f;  // accel vector drift between calibration halves (g)
const float    GYRO_DEADBAND      = 0.05;     // deg/s; smaller rates are treated as 0

const float    TAU_TILT           = 0.5;      // s; complementary time constant roll/pitch
const float    TAU_YAW            = 2.0;      // s; how fast the compass corrects gyro yaw
const float    ACC_LPF            = 0.30;     // 0..1, accelerometer low-pass (smaller = smoother)
const float    MAG_LPF            = 0.12;     // stronger vector smoothing for motor/ESC noise
const float    MAG_NORM_DISTURBANCE = 0.10;   // reject >10% field-strength change from clean baseline
const float    MAG_INNOVATION_ACTIVE = 8.0;   // degrees: strict compass/gyro disagreement while thrusters active
const float    MAG_INNOVATION_IDLE = 12.0;   // degrees: also catch EMF while ESCs are powered at neutral
const uint8_t  MAG_DISTURB_BAD_NEEDED = 2;    // two consecutive bad samples (~40 ms at 50 Hz)
const uint8_t  MAG_DISTURB_GOOD_NEEDED = 100; // 2 s clean samples to recover
const float    ACC_MOTION_LIMIT   = 0.15;     // g; ignore accel for tilt beyond this
const float    MAG_MAX_TURN_RATE  = 20.0;     // deg/s; no compass correction while turning faster
// Plausible |B| in raw counts (Earth's field is 0.25-0.65 G). Outside this window the
// chip is not measuring properly - e.g. this QMC5883P sometimes returns 63/3/-315 after
// a reset when the real field reads about 1300/-800/450 - so the sample is thrown away.
//                                 HMC5883L (1.3 G)  QMC5883L (8 G)  QMC5883P (8 G)
const float    MAG_MIN_NORM[]   = {   120.0,           400.0,          700.0 };
const float    MAG_MAX_NORM[]   = {  2000.0,          7000.0,         8000.0 };
const uint32_t COMPASS_SNAP_AFTER_MS = 3000; // compass back after a longer gap = jump yaw to it
const float    BIAS_STILL_RATE  = 0.35f;     // only adapt bias when residual rate is very small
const float    BIAS_LEARN_TAU   = 10.0f;     // s; slow temperature compensation while confirmed still
const float    STATIONARY_YAW_RATE_CUTOFF = 0.18f; // deg/s; suppress only tiny stationary residual yaw
const uint8_t  MAG_GOOD_NEEDED  = 50;         // good samples in a row (1 s) before the
                                              // compass is used for yaw again

#ifndef LOOP_US
#define LOOP_US 10000               // 100 Hz filter update (keeps the slow bus half idle)
#endif
const uint16_t LOOP_INTERVAL_US   = LOOP_US;  // filter update period
const uint16_t MAG_INTERVAL_MS    = 20;       // 50 Hz magnetometer read
const uint16_t PRINT_INTERVAL_MS  = 100;      // 10 rows per second

// Magnetometer axes -> MPU6050 axes. Change only if yaw goes the wrong way
// when the compass is used (RAW_HEADING should rise when turning clockwise
// seen from above, same as FUSED_YAW).
const uint8_t  MAG_AXIS[3] = {0, 1, 2};       // which raw mag axis is MPU x, y, z
const int8_t   MAG_SIGN[3] = {1, 1, 1};       // sign for each

// ============================================================================

const uint8_t  MPU_ADDR_A = 0x68, MPU_ADDR_B = 0x69;
const uint8_t  HMC_ADDR   = 0x1E;             // HMC5883L (GY-271 / GY-273 / GY-87)
const uint8_t  QMC_ADDR   = 0x0D;             // QMC5883L (most newer GY-271 boards)
// QMC5883P ("5883P" / "HP5883" boards). Normally 0x2C, but on this hardware it has
// also been seen answering at 0x3C, so it is found by its chip ID (0x80 in register 0x00).
const uint8_t  QMCP_ADDRS[] = {0x2C, 0x3C};
uint8_t        qmcpAddr   = 0x2C;             // address currently in use

const float    ACC_LSB_PER_G   = 16384.0;     // +-2 g
const float    GYRO_LSB_PER_DPS = 65.5;       // +-500 deg/s
const float    RAD2DEG = 57.2957795, DEG2RAD = 0.0174532925;

enum MagType { MAG_NONE, MAG_HMC, MAG_QMC, MAG_QMCP };

struct MagCal {
  uint32_t magic;
  float offset[3];
  float scale[3];
};
const uint32_t MAG_CAL_MAGIC = 0x4D414732;    // "MAG2": force recalibration with longer procedure

// ---------------------------------------------------------------- state ---
uint8_t  mpuAddr = 0;
MagType  magType = MAG_NONE;
MagCal   magCal;

float gyroBias[3] = {0, 0, 0};
float levelRoll = 0, levelPitch = 0;

float acc[3]   = {0, 0, 1};                   // filtered accel, g
float magRaw[3] = {0, 0, 0};                  // calibrated, unfiltered
float magF[3]  = {0, 0, 0};                   // calibrated, filtered
bool  magValid = false;
float magNormAvg = 0;                         // clean-field magnitude reference; learned only with motors idle
uint8_t magRejectRun = 0;
bool magNormDisturbed = false;                // field magnitude changed: likely motor/current field
bool magInnovationDisturbed = false;          // compass heading disagrees with gyro prediction
uint8_t magNormBadRun = 0, magNormGoodRun = 0;
uint8_t magInnovationBadRun = 0, magInnovationGoodRun = 0;

float roll = 0, pitch = 0, yaw = 0;           // degrees (true angles)
float rawHeading = 0, filtHeading = 0;
bool gyroStillForYaw = false;                  // true only after the still detector confirms 2 s

uint32_t mpuErr = 0, magErr = 0;
uint8_t  mpuFailRun = 0;
int16_t  lastMagSample[3] = {0, 0, 0};
uint16_t magSameCount = 0;
uint8_t  magWeakCount = 0;                    // consecutive implausible samples
uint8_t  magGoodRun = 0;                      // consecutive plausible samples
uint8_t  magBusRun = 0;                       // consecutive failed magnetometer reads
uint16_t magStuckInits = 0;                   // re-inits in a row that gave no good data
uint32_t lastMagUpdateMs = 0;

uint32_t lastMagRetryMs = 0;

// compass-vs-gyro direction check
bool     magTrusted = true;
int8_t   magVotes = 0;
float    gyroTurn = 0;                        // gyro yaw change since last check, deg
float    headingAtCheck = 0;
uint32_t lastDirCheckMs = 0;

uint32_t rowNo = 0;
uint32_t lastLoopUs = 0, lastMagMs = 0, lastPrintMs = 0;

// State kept in RAM that is NOT cleared by a reset (watchdog or serial-port reset),
// so the Nano can resume exactly where it was. Power-on leaves garbage -> checksum fails.
struct SavedState {
  uint32_t magic;
  float    gyroBias[3];
  float    levelRoll, levelPitch;
  float    roll, pitch, yaw;
  uint32_t rowNo;
  uint16_t resets;
  uint16_t sum;
};
const uint32_t SAVED_MAGIC = 0x494D5505;      // force one clean calibration after this firmware update
SavedState saved __attribute__((section(".noinit")));
uint16_t resumeCount = 0;

// -------------------------- thruster / control state ------------------------
Servo esc[ESC_COUNT];
float dofCommand[6] = {0, 0, 0, 0, 0, 0}; // surge,sway,heave,roll,pitch,yaw
int escPulse[ESC_COUNT] = {
  ESC_NEUTRAL_US, ESC_NEUTRAL_US, ESC_NEUTRAL_US, ESC_NEUTRAL_US,
  ESC_NEUTRAL_US, ESC_NEUTRAL_US, ESC_NEUTRAL_US, ESC_NEUTRAL_US
};
bool haveDofCommand = false;
bool escFailsafeActive = true;
bool motorOutputActive = false;
uint32_t lastDofCommandMs = 0;
uint32_t lastEscUpdateMs = 0;
float yawRateDps = 0.0f;
float yawHoldTarget = 0.0f;
bool yawHoldActive = false;

// ------------------------------------------------------------------ I2C ---
// Open-drain emulation: "low" = drive the pin low, "high" = release it (pull-ups pull it up).
#define SDA_BIT 4                             // PC4 = A4
#define SCL_BIT 5                             // PC5 = A5
static inline void sdaLow()  { PORTC &= ~_BV(SDA_BIT); DDRC |= _BV(SDA_BIT); }
static inline void sdaHigh() { DDRC &= ~_BV(SDA_BIT); PORTC |= _BV(SDA_BIT); }
static inline void sclLow()  { PORTC &= ~_BV(SCL_BIT); DDRC |= _BV(SCL_BIT); }
static inline bool sdaIn()   { return PINC & _BV(SDA_BIT); }
static inline void half()    { delayMicroseconds(I2C_HALF_US); }

// release SCL and wait (max ~1 ms) for it to really go high (a slave may hold it low)
static bool sclHigh() {
  DDRC &= ~_BV(SCL_BIT); PORTC |= _BV(SCL_BIT);
  for (uint16_t n = 0; !(PINC & _BV(SCL_BIT)); n++) {
    if (n > 1000) return false;
    delayMicroseconds(1);
  }
  return true;
}

static bool swStart() {                       // also used as repeated start
  sdaHigh(); half();
  if (!sclHigh()) return false;
  half();
  if (!sdaIn()) return false;                 // SDA held low by someone: bus not free
  sdaLow(); half();
  sclLow(); half();
  return true;
}

static void swStop() {
  sdaLow(); half();
  sclHigh(); half();
  sdaHigh(); half();
}

static bool swWrite(uint8_t b) {              // true = slave acknowledged
  for (uint8_t i = 0; i < 8; i++) {
    if (b & 0x80) sdaHigh(); else sdaLow();
    b <<= 1;
    half();
    if (!sclHigh()) return false;
    half();
    sclLow();
  }
  sdaHigh(); half();
  if (!sclHigh()) return false;
  bool ack = !sdaIn();
  half();
  sclLow();
  return ack;
}

static bool swRead(uint8_t *out, bool ack) {
  uint8_t b = 0;
  sdaHigh();
  for (uint8_t i = 0; i < 8; i++) {
    half();
    if (!sclHigh()) return false;
    b = (b << 1) | (sdaIn() ? 1 : 0);
    half();
    sclLow();
  }
  if (ack) sdaLow(); else sdaHigh();
  half();
  if (!sclHigh()) return false;
  half();
  sclLow();
  sdaHigh();
  *out = b;
  return true;
}

bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  wdt_reset();
  bool ok = swStart() && swWrite(addr << 1) && swWrite(reg) && swWrite(val);
  swStop();
  return ok;
}

bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  wdt_reset();
  bool ok = swStart() && swWrite(addr << 1) && swWrite(reg) &&
            swStart() && swWrite((addr << 1) | 1);
  for (uint8_t i = 0; ok && i < n; i++) ok = swRead(&buf[i], i + 1 < n);
  swStop();
  return ok;
}

bool i2cPresent(uint8_t addr) {
  wdt_reset();
  bool ok = swStart() && swWrite(addr << 1);
  swStop();
  return ok;
}

void i2cScan() {
  Serial.print(F("I2C DEVICES:"));
  uint8_t found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (i2cPresent(a)) {
      Serial.print(F(" 0x"));
      if (a < 16) Serial.print('0');
      Serial.print(a, HEX);
      found++;
    }
  }
  Serial.println(found ? F("") : F(" NONE - CHECK SDA=A4, SCL=A5, VCC, GND"));
}

// Bus recovery: clock until the sensor holding SDA low lets go (normally <= 9 pulses),
// then a long SCL-low pulse if it still has not, then STOP. Returns true if the bus is free.
bool i2cBusClear() {
  sdaHigh();
  sclHigh();
  for (uint16_t i = 0; i < 300 && !sdaIn(); i++) {
    sclLow(); delayMicroseconds(10);
    sclHigh(); delayMicroseconds(10);
  }
  if (!sdaIn()) {
    sclLow(); delay(30);
    sclHigh(); delayMicroseconds(50);
  }
  swStop();
  return sdaIn() && (PINC & _BV(SCL_BIT));
}

void printBusState() {
  Serial.print(F(" [SDA=")); Serial.print(sdaIn() ? F("high") : F("LOW-stuck"));
  Serial.print(F(" SCL=")); Serial.print((PINC & _BV(SCL_BIT)) ? F("high") : F("LOW-stuck"));
  Serial.print(']');
}

void i2cBegin() {
  i2cBusClear();
}

// ---------------------------------------------------- resume after reset ---
uint16_t savedChecksum() {
  const uint8_t *p = (const uint8_t *)&saved;
  uint16_t s = 0x5A5A;
  for (uint8_t i = 0; i < offsetof(SavedState, sum); i++) s = (s << 1 | s >> 15) ^ p[i];
  return s;
}

void saveState() {
  saved.magic = SAVED_MAGIC;
  for (uint8_t i = 0; i < 3; i++) saved.gyroBias[i] = gyroBias[i];
  saved.levelRoll = levelRoll; saved.levelPitch = levelPitch;
  saved.roll = roll; saved.pitch = pitch; saved.yaw = yaw;
  saved.rowNo = rowNo;
  saved.resets = resumeCount;
  saved.sum = savedChecksum();
}

bool restoreState() {
  if (saved.magic != SAVED_MAGIC || saved.sum != savedChecksum()) return false;
  if (isnan(saved.roll) || isnan(saved.pitch) || isnan(saved.yaw)) return false;
  for (uint8_t i = 0; i < 3; i++) gyroBias[i] = saved.gyroBias[i];
  levelRoll = saved.levelRoll; levelPitch = saved.levelPitch;
  roll = saved.roll; pitch = saved.pitch; yaw = saved.yaw;
  rowNo = saved.rowNo;
  resumeCount = saved.resets + 1;
  return true;
}

void invalidateState() { saved.magic = 0; }

// -------------------------------------------------------------- helpers ---
float wrap180(float a) {
  while (a >= 180.0) a -= 360.0;
  while (a < -180.0) a += 360.0;
  return a;
}

float wrap360(float a) {
  while (a >= 360.0) a -= 360.0;
  while (a < 0.0) a += 360.0;
  return a;
}

// --------------------------------------------------------------- MPU6050 ---
bool mpuInit() {
  if (i2cPresent(MPU_ADDR_A)) mpuAddr = MPU_ADDR_A;
  else if (i2cPresent(MPU_ADDR_B)) mpuAddr = MPU_ADDR_B;
  else { mpuAddr = 0; return false; }

  i2cWrite(mpuAddr, 0x6B, 0x80);              // device reset
  delay(100);
  bool ok = true;
  ok &= i2cWrite(mpuAddr, 0x6B, 0x01);        // wake, clock = PLL gyro X
  ok &= i2cWrite(mpuAddr, 0x19, 0x04);        // sample rate 1 kHz / (1+4) = 200 Hz
  ok &= i2cWrite(mpuAddr, 0x1A, 0x03);        // DLPF 44 Hz (hardware filter)
  ok &= i2cWrite(mpuAddr, 0x1B, 0x08);        // gyro +-500 deg/s
  ok &= i2cWrite(mpuAddr, 0x1C, 0x00);        // accel +-2 g
  ok &= i2cWrite(mpuAddr, 0x6A, 0x00);        // I2C master off
  ok &= i2cWrite(mpuAddr, 0x37, 0x02);        // bypass on (lets the Nano see a GY-87 compass)
  delay(50);
  return ok;
}

// raw accel in g, gyro in deg/s (bias NOT removed)
bool mpuRead(float a[3], float g[3]) {
  uint8_t b[14];
  if (!mpuAddr || !i2cRead(mpuAddr, 0x3B, b, 14)) {
    mpuErr++;
    if (++mpuFailRun >= 20) {                 // bus stuck: restart I2C + sensor
      i2cBegin();
      mpuInit();
      mpuFailRun = 0;
    }
    return false;
  }
  mpuFailRun = 0;
  for (uint8_t i = 0; i < 3; i++) {
    a[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]) / ACC_LSB_PER_G;
    g[i] = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]) / GYRO_LSB_PER_DPS;
  }
  return true;
}

// ---------------------------------------------------------- magnetometer ---
bool regIs(uint8_t addr, uint8_t reg, uint8_t want) {
  uint8_t v;
  return i2cRead(addr, reg, &v, 1) && v == want;
}

bool magInit() {
  if (i2cPresent(HMC_ADDR)) {
    magType = MAG_HMC;
    bool ok = true;
    ok &= i2cWrite(HMC_ADDR, 0x00, 0x78);     // 8-sample average, 75 Hz
    ok &= i2cWrite(HMC_ADDR, 0x01, 0x20);     // +-1.3 Ga
    ok &= i2cWrite(HMC_ADDR, 0x02, 0x00);     // continuous mode
    return ok;
  }
  if (i2cPresent(QMC_ADDR)) {
    magType = MAG_QMC;
    i2cWrite(QMC_ADDR, 0x0A, 0x80);           // soft reset
    delay(10);
    for (uint8_t tries = 0; tries < 3; tries++) {
      i2cWrite(QMC_ADDR, 0x0B, 0x01);         // set/reset period
      i2cWrite(QMC_ADDR, 0x09, 0x1D);         // continuous, 200 Hz, 8 G, OSR 512
      if (regIs(QMC_ADDR, 0x09, 0x1D)) return true;
      delay(5);
    }
    return false;
  }
  uint8_t a = findQmcp();
  if (a) {
    qmcpAddr = a;
    magType = MAG_QMCP;                       // init sequence from the QMC5883P datasheet
    // Standby first, then configure. Every write is read back: on this module a write is
    // sometimes ignored, which leaves the chip not measuring.
    // If plain re-configuring keeps failing (chip stuck, status 0x18 with no data), every
    // 3rd attempt does a full soft reset and alternates normal / continuous mode. The soft
    // reset can make the chip hold SDA low for a while, so it is only the last resort.
    bool hard = magStuckInits > 0 && magStuckInits % 3 == 0;
    uint8_t mode = ((magStuckInits / 3) % 2) ? 0xCF : 0xCD;   // continuous / normal, 200 Hz
    if (hard) {
      i2cWrite(qmcpAddr, 0x0B, 0x80);         // soft reset
      for (uint8_t i = 0; i < 5; i++) { wdt_reset(); delay(10); }
      if (!sdaIn() || !(PINC & _BV(SCL_BIT))) i2cBusClear();
      Serial.print(F("MAG CHIP SOFT RESET, MODE 0x")); Serial.println(mode, HEX);
    }
    for (uint8_t tries = 0; tries < 3; tries++) {
      i2cWrite(qmcpAddr, 0x0A, 0x00);
      delay(5);
      i2cWrite(qmcpAddr, 0x29, 0x06);         // axis sign definition
      i2cWrite(qmcpAddr, 0x0B, 0x08);         // set/reset on, 8 G
      i2cWrite(qmcpAddr, 0x0A, mode);
      if (regIs(qmcpAddr, 0x29, 0x06) && regIs(qmcpAddr, 0x0B, 0x08) && regIs(qmcpAddr, 0x0A, mode))
        return true;
      delay(5);
    }
    return false;
  }
  magType = MAG_NONE;
  return false;
}

// QMC5883P = chip ID 0x80 in register 0x00. Try the known addresses, then the whole bus.
uint8_t findQmcp() {
  uint8_t id;
  for (uint8_t i = 0; i < sizeof(QMCP_ADDRS); i++) {
    uint8_t a = QMCP_ADDRS[i];
    if (i2cPresent(a) && i2cRead(a, 0x00, &id, 1) && id == 0x80) return a;
  }
  for (uint8_t a = 0x08; a < 0x78; a++) {
    if (a == MPU_ADDR_A || a == MPU_ADDR_B || a == HMC_ADDR || a == QMC_ADDR) continue;
    if (i2cPresent(a) && i2cRead(a, 0x00, &id, 1) && id == 0x80) return a;
  }
  return 0;
}

void printMagName() {
  switch (magType) {
    case MAG_HMC:  Serial.print(F("HMC5883L (0x1E)")); break;
    case MAG_QMC:  Serial.print(F("QMC5883L (0x0D)")); break;
    case MAG_QMCP: Serial.print(F("QMC5883P (0x")); Serial.print(qmcpAddr, HEX); Serial.print(')'); break;
    default:       Serial.print(F("NONE"));
  }
}

// Reads one raw sample, mapped to MPU axes. Returns 1 = new data, 0 = not ready,
// negative = problem (one of the MAG_RD_ codes)
const int8_t MAG_RD_BUS = -1, MAG_RD_STUCK = -2, MAG_RD_BAD_FIELD = -3, MAG_RD_OVERFLOW = -4;
uint8_t magLastStatus = 0;                    // last status register read (for diagnostics)
uint8_t magOverflowRun = 0;
int8_t magReadRaw(float out[3]) {
  uint8_t st, b[6];
  int16_t r[3];

  if (magType == MAG_HMC) {
    if (!i2cRead(HMC_ADDR, 0x09, &st, 1)) return MAG_RD_BUS;
    magLastStatus = st;
    if (!(st & 0x01)) return 0;
    if (!i2cRead(HMC_ADDR, 0x03, b, 6)) return MAG_RD_BUS;
    r[0] = (int16_t)((b[0] << 8) | b[1]);     // X
    r[2] = (int16_t)((b[2] << 8) | b[3]);     // Z  (HMC order is X, Z, Y)
    r[1] = (int16_t)((b[4] << 8) | b[5]);     // Y
    if (r[0] == -4096 || r[1] == -4096 || r[2] == -4096)              // overflow
      return (++magOverflowRun >= 20) ? MAG_RD_OVERFLOW : 0;
    magOverflowRun = 0;
  } else if (magType == MAG_QMC || magType == MAG_QMCP) {
    uint8_t addr    = (magType == MAG_QMC) ? QMC_ADDR : qmcpAddr;
    uint8_t stReg   = (magType == MAG_QMC) ? 0x06 : 0x09;
    uint8_t dataReg = (magType == MAG_QMC) ? 0x00 : 0x01;
    if (!i2cRead(addr, stReg, &st, 1)) return MAG_RD_BUS;
    magLastStatus = st;
    if (!(st & 0x01)) return 0;               // no new data yet
    if (!i2cRead(addr, dataReg, b, 6)) return MAG_RD_BUS;
    if (st & 0x02)                            // overflow: discard this sample
      return (++magOverflowRun >= 20) ? MAG_RD_OVERFLOW : 0;
    magOverflowRun = 0;
    r[0] = (int16_t)((b[1] << 8) | b[0]);
    r[1] = (int16_t)((b[3] << 8) | b[2]);
    r[2] = (int16_t)((b[5] << 8) | b[4]);
  } else {
    return -1;
  }

  // frozen-sensor detection: real sensors always have some noise
  if (r[0] == lastMagSample[0] && r[1] == lastMagSample[1] && r[2] == lastMagSample[2]) {
    if (++magSameCount >= 100) return MAG_RD_STUCK;
  } else {
    magSameCount = 0;
    lastMagSample[0] = r[0]; lastMagSample[1] = r[1]; lastMagSample[2] = r[2];
  }

  // implausible field = chip not measuring properly. Never use such samples;
  // 20 in a row (0.4 s) = re-initialise the chip.
  float rawNorm = sqrt((float)r[0] * r[0] + (float)r[1] * r[1] + (float)r[2] * r[2]);
  uint8_t t = (uint8_t)magType - 1;           // MAG_HMC=0, MAG_QMC=1, MAG_QMCP=2
  if (rawNorm < MAG_MIN_NORM[t] || rawNorm > MAG_MAX_NORM[t]) {
    magGoodRun = 0;
    if (++magWeakCount >= 20) { magWeakCount = 0; return MAG_RD_BAD_FIELD; }
    return 0;
  }
  magWeakCount = 0;

  for (uint8_t i = 0; i < 3; i++) out[i] = MAG_SIGN[i] * (float)r[MAG_AXIS[i]];
  return 1;
}

void magRecover(const __FlashStringHelper *why) {
  magErr++;
  Serial.print(F("MAG REINIT ")); Serial.print(magErr); Serial.print(F(": ")); Serial.print(why);
  Serial.print(F(" (status 0x")); Serial.print(magLastStatus, HEX); Serial.println(')');
  magOverflowRun = 0;
  magValid = false;
  magSameCount = 0;
  magGoodRun = 0;
  magWeakCount = 0;
  magBusRun = 0;
  magStuckInits++;
  // clearing a healthy bus is not needed (and disturbs the MPU6050): only do it if stuck
  if (!sdaIn() || !(PINC & _BV(SCL_BIT))) i2cBegin();
  if (mpuAddr) i2cWrite(mpuAddr, 0x37, 0x02); // keep bypass on after bus reset
  magInit();
  lastMagUpdateMs = millis();
  lastMagRetryMs = millis();
}

// called from loop(): look for a missing magnetometer every 2 s
void magRetry() {
  if (magType != MAG_NONE || millis() - lastMagRetryMs < 2000) return;
  lastMagRetryMs = millis();
  if (mpuAddr) i2cWrite(mpuAddr, 0x37, 0x02);
  if (magInit()) {
    Serial.print(F("MAGNETOMETER FOUND: ")); printMagName(); Serial.println();
    lastMagUpdateMs = millis();
    magSameCount = 0;
  }
}

// Compass and gyro must turn the same way. If MAG_SIGN / MAG_AXIS are wrong for
// this board the compass would drag yaw backwards during every turn, so stop
// using it (and say so) until it agrees again.
void magDirectionCheck() {
  if (millis() - lastDirCheckMs < 250) return;
  lastDirCheckMs = millis();

  if (magValid && fabs(gyroTurn) > 1.5f) {  // check meaningful turns from ~6 deg/s over 0.25 s
    float dHead = wrap180(filtHeading - headingAtCheck);
    bool agree = dHead * gyroTurn > 0 &&
                 fabs(dHead) > 0.20f * fabs(gyroTurn) && fabs(dHead) < 3.0f * fabs(gyroTurn);
    magVotes = constrain(magVotes + (agree ? 1 : -1), -5, 5);

    if (magTrusted && magVotes <= -2) {
      magTrusted = false;
      Serial.println(F("WARNING: COMPASS TURNS OPPOSITE TO GYRO - COMPASS IGNORED FOR YAW (fix MAG_SIGN / MAG_AXIS)"));
    } else if (!magTrusted && magVotes >= 2) {
      magTrusted = true;
      Serial.println(F("COMPASS AGREES WITH GYRO AGAIN - COMPASS USED FOR YAW"));
    }
  }
  headingAtCheck = filtHeading;
  gyroTurn = 0;
}

// tilt-compensated heading (deg, 0..360, clockwise from magnetic north)
float tiltHeading(const float m[3], float rollDeg, float pitchDeg) {
  float r = rollDeg * DEG2RAD, p = pitchDeg * DEG2RAD;
  float xh = m[0] * cos(p) + m[1] * sin(r) * sin(p) + m[2] * cos(r) * sin(p);
  float yh = m[1] * cos(r) - m[2] * sin(r);
  return wrap360(atan2(yh, xh) * RAD2DEG + DECLINATION_DEG);
}

void magUpdate() {
  if (magType == MAG_NONE) return;
  float raw[3];
  int8_t res = magReadRaw(raw);

  // a single failed read is a bus glitch: ignore it (keep using the compass)
  if (res == MAG_RD_BUS && ++magBusRun < 5 && millis() - lastMagUpdateMs <= 1000) return;
  if (res >= 0) magBusRun = 0;

  if (res < 0 || millis() - lastMagUpdateMs > 1000) {
    magValid = false;                         // stop using the compass straight away
    magGoodRun = 0;
    if (millis() - lastMagRetryMs >= 1000) {  // re-init at most once a second
      if      (res == MAG_RD_BUS)       magRecover(F("5 failed reads in a row"));
      else if (res == MAG_RD_STUCK)     magRecover(F("values stuck"));
      else if (res == MAG_RD_BAD_FIELD) magRecover(F("implausible field strength"));
      else if (res == MAG_RD_OVERFLOW)  magRecover(F("OVERFLOW - field too strong: keep magnets, motors, steel and power wires away from the compass"));
      else                              magRecover(F("no new data for 1 s - chip is not measuring"));
    }
    return;
  }
  if (res == 0) return;

  lastMagUpdateMs = millis();
  float m[3];
  for (uint8_t i = 0; i < 3; i++) m[i] = (raw[i] - magCal.offset[i]) * magCal.scale[i];

  // Magnetic-interference detector. Earth's field magnitude should not change
  // substantially just because the vehicle rotates. Freeze the reference while
  // thrusters are commanded so ESC/motor fields cannot become the new baseline.
  float norm = sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
  bool normBad = (magNormAvg > 1.0f) &&
                 (fabs(norm - magNormAvg) > MAG_NORM_DISTURBANCE * magNormAvg);
  if (normBad) {
    if (magNormBadRun < 255) magNormBadRun++;
    magNormGoodRun = 0;
    if (magNormBadRun >= MAG_DISTURB_BAD_NEEDED) magNormDisturbed = true;
    // Do not feed the disturbed vector into the heading filter.
    // Reject even the first abnormal sample; the counter only decides when
    // the compass is formally marked untrusted in telemetry.
    return;
  } else {
    magNormBadRun = 0;
    if (magNormDisturbed) {
      if (magNormGoodRun < 255) magNormGoodRun++;
      if (magNormGoodRun >= MAG_DISTURB_GOOD_NEEDED) {
        magNormDisturbed = false;
        magNormGoodRun = 0;
      } else return;
    }
  }

  // Keep the clean baseline slowly tracking temperature / environment changes,
  // but ONLY with thrusters idle. Never learn a motor-generated field as normal.
  bool primed = magGoodRun > 0;               // magF already holds good samples
  if (magNormAvg <= 1.0f) magNormAvg = norm;
  else if (!motorOutputActive && !normBad)
    magNormAvg += 0.002f * (norm - magNormAvg);
  magRejectRun = 0;

  for (uint8_t i = 0; i < 3; i++) {
    magRaw[i] = m[i];
    magF[i] = primed ? magF[i] + MAG_LPF * (magRaw[i] - magF[i]) : magRaw[i];
  }
  if (magGoodRun < 255) magGoodRun++;
  if (magGoodRun >= MAG_GOOD_NEEDED) magStuckInits = 0;
  magValid = magGoodRun >= MAG_GOOD_NEEDED;   // only a steady run of good samples counts
  rawHeading  = tiltHeading(magRaw, roll, pitch);
  filtHeading = tiltHeading(magF, roll, pitch);
}

void loadMagCal() {
  EEPROM.get(0, magCal);
  bool ok = magCal.magic == MAG_CAL_MAGIC;
  for (uint8_t i = 0; ok && i < 3; i++)
    ok = !isnan(magCal.offset[i]) && magCal.scale[i] > 0.2 && magCal.scale[i] < 5.0;
  if (!ok) {
    for (uint8_t i = 0; i < 3; i++) { magCal.offset[i] = 0; magCal.scale[i] = 1; }
    magCal.magic = 0;
  }
}

void calibrateMag() {
  if (magType == MAG_NONE) {
    Serial.println(F("MAG CAL SKIPPED: NO MAGNETOMETER FOUND"));
    return;
  }

  // Calibration must be done with the compass in its final installed position.
  // Rotate through all 3 axes so each sensor axis sees both positive and negative field.
  const uint32_t CAL_TIME_MS = 45000UL;
  Serial.println();
  Serial.println(F("================================================"));
  Serial.println(F("45-SECOND 3D MAGNETOMETER CALIBRATION"));
  Serial.println(F("KEEP ALL THRUSTERS STOPPED / ESCs NEUTRAL."));
  Serial.println(F("Rotate the IMU slowly through ALL orientations."));
  Serial.println(F("Roll, pitch, yaw, and point each of the 6 faces up."));
  Serial.println(F("Do not keep rotating only flat on the table."));
  Serial.println(F("================================================"));

  float mn[3] = { 1e9f,  1e9f,  1e9f};
  float mx[3] = {-1e9f, -1e9f, -1e9f};
  uint32_t start = millis(), lastSec = 0;
  uint32_t n = 0;

  while ((uint32_t)(millis() - start) < CAL_TIME_MS) {
    wdt_reset();
    float raw[3];
    int8_t res = magReadRaw(raw);
    if (res < 0) {
      magRecover(F("during 3D calibration"));
      if (magType == MAG_NONE) {
        Serial.println(F("MAG CAL ABORTED: SENSOR LOST - CHECK I2C / POWER"));
        return;
      }
      delay(10);
      continue;
    }
    if (res == 1) {
      ++n;
      for (uint8_t i = 0; i < 3; i++) {
        if (raw[i] < mn[i]) mn[i] = raw[i];
        if (raw[i] > mx[i]) mx[i] = raw[i];
      }
    }

    uint32_t sec = (millis() - start) / 1000UL;
    if (sec >= lastSec + 5) {
      lastSec = sec;
      Serial.print(F("MAG CAL PROGRESS: "));
      Serial.print(sec);
      Serial.print(F(" / 45 s | valid samples="));
      Serial.println(n);
    }
    delay(5);
  }

  float rad[3], avg = 0.0f;
  float minRad = 1e9f, maxRad = 0.0f;
  for (uint8_t i = 0; i < 3; i++) {
    rad[i] = (mx[i] - mn[i]) * 0.5f;
    if (rad[i] < minRad) minRad = rad[i];
    if (rad[i] > maxRad) maxRad = rad[i];
    avg += rad[i] / 3.0f;
  }

  // Reject an incomplete 3D sweep. A poor calibration is worse than using the
  // previous saved calibration (if one exists) or declaring compass unavailable.
  bool qualityOK = (n >= 1000UL && minRad >= 80.0f && maxRad / minRad <= 4.0f);
  float newOffset[3], newScale[3];
  for (uint8_t i = 0; i < 3; i++) {
    newOffset[i] = (mx[i] + mn[i]) * 0.5f;
    newScale[i] = (rad[i] > 0.0f) ? avg / rad[i] : 0.0f;
    if (newScale[i] < 0.35f || newScale[i] > 2.8f) qualityOK = false;
  }

  Serial.print(F("MAG CAL SAMPLES: ")); Serial.println(n);
  Serial.print(F("MAG FIELD RADII X/Y/Z: "));
  Serial.print(rad[0], 1); Serial.print(' ');
  Serial.print(rad[1], 1); Serial.print(' ');
  Serial.println(rad[2], 1);

  if (!qualityOK) {
    Serial.println(F("MAG CAL QUALITY FAILED: INCOMPLETE / UNEVEN 3D ROTATION."));
    Serial.println(F("Repeat with all six faces and all three axes moving."));
    Serial.println(magCal.magic == MAG_CAL_MAGIC
      ? F("KEEPING PREVIOUS SAVED MAG CALIBRATION.")
      : F("NO VALID SAVED MAG CALIBRATION - COMPASS YAW WILL BE DISABLED."));
    return;
  }

  for (uint8_t i = 0; i < 3; i++) {
    magCal.offset[i] = newOffset[i];
    magCal.scale[i] = newScale[i];
  }
  magCal.magic = MAG_CAL_MAGIC;
  EEPROM.put(0, magCal);

  Serial.print(F("MAG OFFSET X/Y/Z: "));
  Serial.print(magCal.offset[0], 2); Serial.print(' ');
  Serial.print(magCal.offset[1], 2); Serial.print(' ');
  Serial.println(magCal.offset[2], 2);
  Serial.print(F("MAG SCALE X/Y/Z: "));
  Serial.print(magCal.scale[0], 3); Serial.print(' ');
  Serial.print(magCal.scale[1], 3); Serial.print(' ');
  Serial.println(magCal.scale[2], 3);
  Serial.println(F("MAG CAL QUALITY: PASSED - SAVED TO EEPROM"));

  // Reset compass filters so no samples from the old calibration leak into yaw.
  magValid = false;
  magGoodRun = 0;
  magNormAvg = 0.0f;
  magRejectRun = 0;
  magNormDisturbed = magInnovationDisturbed = false;
  magNormBadRun = magNormGoodRun = 0;
  magInnovationBadRun = magInnovationGoodRun = 0;
  magSameCount = 0;
  magTrusted = true;
  magVotes = 0;
  gyroTurn = 0.0f;
  headingAtCheck = 0.0f;
  rawHeading = filtHeading = 0.0f;
  for (uint8_t i = 0; i < 3; i++) magF[i] = 0.0f;
  lastMagUpdateMs = millis();
}

// ----------------------------------------------------------- calibration ---
void calibrateImu() {
  float a[3], g[3];
  invalidateState();

  uint8_t attempt = 0;
  while (true) {
    ++attempt;
    float gSum[3] = {0, 0, 0}, gSq[3] = {0, 0, 0};
    float gFirst[3] = {0, 0, 0}, gSecond[3] = {0, 0, 0};
    float aFirst[3] = {0, 0, 0}, aSecond[3] = {0, 0, 0};
    float aSum[3] = {0, 0, 0};
    uint16_t n = 0, fails = 0;
    const uint16_t halfSamples = CAL_SAMPLES / 2;

    Serial.println();
    Serial.print(F("GYRO CALIBRATION ATTEMPT ")); Serial.println(attempt);
    Serial.println(F("PLACE IMU ON A SOLID SURFACE - DO NOT TOUCH OR ROTATE IT."));
    Serial.print(F("Collecting ")); Serial.print(CAL_SAMPLES);
    Serial.println(F(" samples (approximately 10-15 seconds)..."));

    while (n < CAL_SAMPLES) {
      wdt_reset();
      if (!mpuRead(a, g)) {
        ++fails;
        if ((fails % 100) == 0) Serial.println(F("MPU READ ERRORS DURING GYRO CALIBRATION"));
      } else {
        for (uint8_t i = 0; i < 3; i++) {
          gSum[i] += g[i];
          gSq[i] += g[i] * g[i];
          aSum[i] += a[i];
          if (n < halfSamples) {
            gFirst[i] += g[i];
            aFirst[i] += a[i];
          } else {
            gSecond[i] += g[i];
            aSecond[i] += a[i];
          }
        }
        ++n;
        if ((n % 300) == 0) {
          Serial.print(F("GYRO CAL: ")); Serial.print(n);
          Serial.print('/'); Serial.print(CAL_SAMPLES);
          Serial.print(F(" | I2C errors=")); Serial.println(fails);
        }
      }
      delay(4);
    }

    float worstStd = 0.0f;
    float worstHalfDiff = 0.0f;
    for (uint8_t i = 0; i < 3; i++) {
      float mean = gSum[i] / (float)n;
      float variance = gSq[i] / (float)n - mean * mean;
      if (variance < 0.0f) variance = 0.0f;
      float sigma = sqrtf(variance);
      float firstMean = gFirst[i] / (float)halfSamples;
      float secondMean = gSecond[i] / (float)(n - halfSamples);
      float halfDiff = fabsf(firstMean - secondMean);
      if (sigma > worstStd) worstStd = sigma;
      if (halfDiff > worstHalfDiff) worstHalfDiff = halfDiff;
    }

    float accelHalfDiff = 0.0f;
    for (uint8_t i = 0; i < 3; i++) {
      float d = (aFirst[i] / (float)halfSamples) -
                (aSecond[i] / (float)(n - halfSamples));
      accelHalfDiff += d * d;
    }
    accelHalfDiff = sqrtf(accelHalfDiff);

    Serial.print(F("GYRO CAL QUALITY | max sigma=")); Serial.print(worstStd, 3);
    Serial.print(F(" deg/s | half drift=")); Serial.print(worstHalfDiff, 3);
    Serial.print(F(" deg/s | accel shift=")); Serial.print(accelHalfDiff, 4);
    Serial.println(F(" g"));

    bool stable = (worstStd <= GYRO_STILL_STD &&
                   worstHalfDiff <= GYRO_HALF_MEAN_DIFF &&
                   accelHalfDiff <= ACC_HALF_DIFF_G && fails < 20);
    if (!stable) {
      Serial.println(F("GYRO CALIBRATION REJECTED: MOVEMENT / VIBRATION / NOISY POWER."));
      Serial.println(F("Keep the IMU completely still. ESCs must remain neutral."));
      delay(1000);
      continue;
    }

    for (uint8_t i = 0; i < 3; i++) {
      gyroBias[i] = gSum[i] / (float)n;
      acc[i] = aSum[i] / (float)n;
    }
    Serial.println(F("GYRO CALIBRATION PASSED - STABLE BIAS SAVED"));
    break;
  }

  // Start the attitude filter from the measured level; no arbitrary roll/pitch transient.
  roll  = atan2(acc[1], acc[2]) * RAD2DEG;
  pitch = atan2(-acc[0], sqrt(acc[1] * acc[1] + acc[2] * acc[2])) * RAD2DEG;
  levelRoll  = LEVEL_ON_STARTUP ? roll : 0;
  levelPitch = LEVEL_ON_STARTUP ? pitch : 0;

  // Prime the compass for 2 seconds after the gyro calibration. The averaged
  // filtered vector avoids the 0/360-degree arithmetic discontinuity.
  yaw = 0.0f;
  magValid = false;
  magGoodRun = 0;
  if (magType != MAG_NONE && magCal.magic == MAG_CAL_MAGIC && USE_MAG_FOR_YAW) {
    lastMagUpdateMs = millis();
    for (uint8_t i = 0; i < 100; i++) {
      wdt_reset();
      magUpdate();
      delay(MAG_INTERVAL_MS);
    }
    if (magValid && magTrusted) yaw = filtHeading;
    else Serial.println(F("WARNING: COMPASS DID NOT PASS STARTUP VALIDATION - GYRO YAW ONLY"));
    headingAtCheck = filtHeading;
    gyroTurn = 0.0f;
  } else {
    Serial.println(F("WARNING: NO VALID MAG CALIBRATION - ABSOLUTE YAW HOLD UNAVAILABLE"));
  }

  rowNo = 0;
  saveState();
  Serial.println(F("GYROSCOPE CALIBRATION COMPLETE"));
  Serial.print(F("BIAS X: ")); Serial.println(gyroBias[0], 5);
  Serial.print(F("BIAS Y: ")); Serial.println(gyroBias[1], 5);
  Serial.print(F("BIAS Z: ")); Serial.println(gyroBias[2], 5);
  Serial.print(F("LEVEL ROLL: ")); Serial.println(levelRoll, 2);
  Serial.print(F("LEVEL PITCH: ")); Serial.println(levelPitch, 2);
  Serial.print(F("MAG: "));
  printMagName();
  Serial.println(magCal.magic == MAG_CAL_MAGIC ? F(" (3D calibrated)") : F(" (NOT CALIBRATED - SEND 'm')"));
}

void printHeader() {
  Serial.println(F("NO | ROLL | PITCH | FUSED_YAW | MAG_X | MAG_Y | MAG_Z | RAW_HEADING | FILTERED_HEADING | MPU_ERR | MAG_ERR | MAG_VALID | MAG_TRUSTED | YAW_RATE | ESC_FAILSAFE"));
  Serial.println(F("-----------------------------------------------------------------------------------------------"));
}

// --------------------------------------------------------------- filter ---
void filterUpdate(float dt) {
  float a[3], g[3];
  if (!mpuRead(a, g)) return;

  for (uint8_t i = 0; i < 3; i++) acc[i] += ACC_LPF * (a[i] - acc[i]);
  learnGyroBias(g, dt);

  for (uint8_t i = 0; i < 3; i++) {
    g[i] -= gyroBias[i];
    if (fabs(g[i]) < GYRO_DEADBAND) g[i] = 0;
  }

  // gyro: body rates -> Euler angle rates
  float sr = sin(roll * DEG2RAD), cr = cos(roll * DEG2RAD);
  float cp = cos(pitch * DEG2RAD);
  if (fabs(cp) < 0.05) cp = (cp < 0) ? -0.05 : 0.05;
  float tp = sin(pitch * DEG2RAD) / cp;

  float rollRate  = g[0] + (g[1] * sr + g[2] * cr) * tp;
  float pitchRate = g[1] * cr - g[2] * sr;
  float yawRate   = -(g[1] * sr + g[2] * cr) / cp;   // compass direction (clockwise +)
  yawRateDps = yawRate;
  // If the IMU has been confirmed stationary for 2 s, suppress tiny residual yaw drift.
  // Larger rates are never suppressed, so normal turns remain visible.
  if (gyroStillForYaw && fabs(yawRate) <= STATIONARY_YAW_RATE_CUTOFF) yawRate = 0;

  roll  = wrap180(roll + rollRate * dt);
  pitch = pitch + pitchRate * dt;
  yaw   = wrap360(yaw + yawRate * dt);
  gyroTurn += yawRate * dt;

  // accelerometer correction, only when not accelerating
  float aMag = sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  if (fabs(aMag - 1.0) < ACC_MOTION_LIMIT) {
    float k = dt / (TAU_TILT + dt);
    float accRoll  = atan2(acc[1], acc[2]) * RAD2DEG;
    float accPitch = atan2(-acc[0], sqrt(acc[1] * acc[1] + acc[2] * acc[2])) * RAD2DEG;
    roll  = wrap180(roll + k * wrap180(accRoll - roll));
    pitch = pitch + k * (accPitch - pitch);
  }

  // compass correction of yaw
  // (not while turning fast: the gyro is far more accurate over a few seconds)
  // After a long time without a usable compass the gyro yaw may be degrees off: jump
  // straight to the compass instead of creeping there for ~10 s (which looks like drift).
  static bool compassWasUsable = false, compassEverUsable = false;
  static uint32_t compassLostMs = 0;
  // Cross-check compass against gyro-integrated yaw. A motor-induced compass
  // heading jump must not pull the fused yaw away from the gyro prediction.
  // Latch a disturbance after several consecutive disagreements; require a
  // sustained clean interval before allowing compass correction again.
  float magInnovation = magValid ? fabs(wrap180(filtHeading - yaw)) : 0.0f;
  float innovationLimit = motorOutputActive ? MAG_INNOVATION_ACTIVE : MAG_INNOVATION_IDLE;
  if (magValid && magTrusted) {
    if (magInnovation > innovationLimit) {
      if (magInnovationBadRun < 255) magInnovationBadRun++;
      magInnovationGoodRun = 0;
      if (magInnovationBadRun >= MAG_DISTURB_BAD_NEEDED) magInnovationDisturbed = true;
    } else if (magInnovationDisturbed) {
      if (magInnovationGoodRun < 255) magInnovationGoodRun++;
      if (magInnovationGoodRun >= MAG_DISTURB_GOOD_NEEDED) {
        magInnovationDisturbed = false;
        magInnovationBadRun = magInnovationGoodRun = 0;
      }
    } else {
      magInnovationBadRun = 0;
    }
  }
  bool usable = USE_MAG_FOR_YAW && magValid && magTrusted &&
                !magNormDisturbed && !magInnovationDisturbed;
  if (usable && !compassWasUsable &&
      (!compassEverUsable || millis() - compassLostMs > COMPASS_SNAP_AFTER_MS)) {
    yaw = filtHeading;
    compassEverUsable = true;
  }
  if (!usable && compassWasUsable) compassLostMs = millis();
  compassWasUsable = usable;

  if (usable && fabs(yawRate) < MAG_MAX_TURN_RATE) {
    float k = dt / (TAU_YAW + dt);
    yaw = wrap360(yaw + k * wrap180(filtHeading - yaw));
  }
}

// Gyro bias changes with temperature, and after a watchdog/serial reset the saved bias
// may be stale. Whenever the sensor is clearly still for 2 s, slowly pull the bias
// towards what the gyro reads (time constant BIAS_LEARN_TAU). Turns slower than
// BIAS_STILL_RATE that last many seconds would be partly learned away - acceptable here,
// and the compass corrects yaw whenever it works.
void learnGyroBias(const float g[3], float dt) {
  gyroStillForYaw = false;
  static uint16_t stillSamples = 0;
  static float aMagAvg = 1.0;
  static float gAvg[3] = {0, 0, 0}, gFast[3] = {0, 0, 0};    // 1 s and 0.1 s averages
  static bool gAvgInit = false;
  // Do not adapt gyro bias while thrusters are driving the vehicle: slow real yaw
  // motion must not be learned away as sensor bias.
  if (motorOutputActive) { stillSamples = 0; gyroStillForYaw = false; return; }
  if (!gAvgInit) { for (uint8_t i = 0; i < 3; i++) gAvg[i] = gFast[i] = g[i]; gAvgInit = true; }
  for (uint8_t i = 0; i < 3; i++) {
    gAvg[i]  += (dt / (1.0 + dt)) * (g[i] - gAvg[i]);
    gFast[i] += (dt / (0.1 + dt)) * (g[i] - gFast[i]);
  }
  // An uncalibrated MPU6050 often reads 1.05-1.10 g at rest, so "still" means the
  // acceleration is STEADY (close to its own 1 s average), not that it equals 1.00 g.
  float aMag = sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  aMagAvg += (dt / (1.0 + dt)) * (aMag - aMagAvg);
  bool still = aMag > 0.7 && aMag < 1.3 && fabs(aMag - aMagAvg) < 0.02;
  // still = gyro reading steady (noise only) and within BIAS_STILL_RATE of the bias,
  // so a stale bias (off by up to that much) is still corrected
  for (uint8_t i = 0; i < 3 && still; i++)
    still = fabs(gFast[i] - gAvg[i]) < 0.12f && fabs(gAvg[i] - gyroBias[i]) < BIAS_STILL_RATE;
  if (!still) { stillSamples = 0; return; }
  if (stillSamples < 300) { stillSamples++; return; }        // 3 s at 100 Hz
  gyroStillForYaw = true;
  float k = dt / (BIAS_LEARN_TAU + dt);
  for (uint8_t i = 0; i < 3; i++) gyroBias[i] += k * (gAvg[i] - gyroBias[i]);
}

// The bias saved before a reset can be stale (temperature changes it), which makes
// gyro-only yaw drift. After every reset, remeasure over a 10-12 s stable window.
void remeasureGyroBias() {
  const uint16_t RECHECK_SAMPLES = 1200;   // approximately 10-12 seconds
  const uint16_t HALF = RECHECK_SAMPLES / 2;
  float sum[3] = {0, 0, 0}, sumSq[3] = {0, 0, 0};
  float first[3] = {0, 0, 0}, second[3] = {0, 0, 0};
  float aFirst[3] = {0, 0, 0}, aSecond[3] = {0, 0, 0};
  float a[3], g[3];
  uint16_t n = 0, fails = 0;

  Serial.println(F("RECHECKING GYRO BIAS: KEEP THE IMU COMPLETELY STILL FOR 10-12 s"));
  while (n < RECHECK_SAMPLES) {
    wdt_reset();
    if (mpuRead(a, g)) {
      for (uint8_t k = 0; k < 3; k++) {
        sum[k] += g[k];
        sumSq[k] += g[k] * g[k];
        if (n < HALF) {
          first[k] += g[k];
          aFirst[k] += a[k];
        } else {
          second[k] += g[k];
          aSecond[k] += a[k];
        }
      }
      ++n;
      if ((n % 300) == 0) {
        Serial.print(F("GYRO BIAS RECHECK: "));
        Serial.print(n); Serial.print('/'); Serial.println(RECHECK_SAMPLES);
      }
    } else {
      ++fails;
    }
    delay(4);
  }

  float worstStd = 0.0f, worstHalfDiff = 0.0f, accelHalfDiff = 0.0f;
  float candidate[3];
  for (uint8_t k = 0; k < 3; k++) {
    candidate[k] = sum[k] / (float)n;
    float variance = sumSq[k] / (float)n - candidate[k] * candidate[k];
    if (variance < 0.0f) variance = 0.0f;
    float sigma = sqrtf(variance);
    float diff = fabsf(first[k] / (float)HALF - second[k] / (float)(n - HALF));
    if (sigma > worstStd) worstStd = sigma;
    if (diff > worstHalfDiff) worstHalfDiff = diff;
    float ad = aFirst[k] / (float)HALF - aSecond[k] / (float)(n - HALF);
    accelHalfDiff += ad * ad;
  }
  accelHalfDiff = sqrtf(accelHalfDiff);

  bool stable = (n >= 1100 && fails < 20 &&
                 worstStd <= GYRO_STILL_STD &&
                 worstHalfDiff <= GYRO_HALF_MEAN_DIFF &&
                 accelHalfDiff <= ACC_HALF_DIFF_G);
  Serial.print(F("GYRO RECHECK QUALITY | sigma=")); Serial.print(worstStd, 3);
  Serial.print(F(" | half drift=")); Serial.print(worstHalfDiff, 3);
  Serial.print(F(" | accel shift=")); Serial.println(accelHalfDiff, 4);

  if (!stable) {
    Serial.println(F("GYRO BIAS RECHECK REJECTED - SENSOR MOVING / UNSTABLE; KEPT SAVED BIAS"));
    return;
  }

  Serial.print(F("GYRO BIAS UPDATED (old -> new deg/s):"));
  for (uint8_t k = 0; k < 3; k++) {
    Serial.print(' '); Serial.print(gyroBias[k], 4);
    Serial.print(F("->")); Serial.print(candidate[k], 4);
    gyroBias[k] = candidate[k];
  }
  Serial.println();
}

// --------------------------- 8-THRUSTER MIXER -------------------------------
float clampFloat(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

void writeAllEscNeutral() {
  for (uint8_t i = 0; i < ESC_COUNT; ++i) {
    escPulse[i] = ESC_NEUTRAL_US;
    esc[i].writeMicroseconds(ESC_NEUTRAL_US);
  }
  motorOutputActive = false;
}

void attachEscs() {
  for (uint8_t i = 0; i < ESC_COUNT; ++i) {
    esc[i].attach(ESC_PINS[i], ESC_MIN_US, ESC_MAX_US);
    esc[i].writeMicroseconds(ESC_NEUTRAL_US);
    escPulse[i] = ESC_NEUTRAL_US;
  }
  Serial.println(F("ESC OUTPUTS READY: T1..T8 -> D2..D9; neutral pulse sent"));
}

float calculateYawHoldEffort() {
  float manualYaw = dofCommand[5];
  bool compassUsable = USE_MAG_FOR_YAW && magValid && magTrusted &&
                       !magNormDisturbed && !magInnovationDisturbed;
  static bool compassWasUsable = false;

  // Manual yaw input directly controls yaw torque. On release, capture the
  // current heading so heading hold resumes without a setpoint jump.
  if (fabs(manualYaw) >= YAW_MANUAL_THRESHOLD) {
    yawHoldActive = false;
    compassWasUsable = compassUsable;
    return manualYaw;
  }

  if (!yawHoldActive) {
    yawHoldTarget = yaw;
    yawHoldActive = true;
  }

  // If the compass returns after being unavailable, re-capture current yaw.
  // This avoids a sudden motor kick from a compass re-acquisition jump.
  if (compassUsable && !compassWasUsable) yawHoldTarget = yaw;
  compassWasUsable = compassUsable;

  if (compassUsable) {
    float error = wrap180(yawHoldTarget - yaw);
    float rate = yawRateDps;
    if (fabs(error) <= YAW_HOLD_DEADBAND && fabs(rate) <= YAW_RATE_DEADBAND)
      return 0.0f;

    float effort = YAW_HOLD_KP * error - YAW_HOLD_KD * rate;
    return clampFloat(effort, -YAW_HOLD_MAX, YAW_HOLD_MAX);
  }

  // Compass unavailable: do not pretend gyro-only yaw is an absolute heading.
  // Apply only limited rate damping to oppose rotation; no angle-hold integral.
  return clampFloat(-YAW_GYRO_DAMPING * yawRateDps,
                    -YAW_GYRO_DAMP_MAX, YAW_GYRO_DAMP_MAX);
}

void updateThrusters() {
  uint32_t now = millis();
  bool commandTimedOut = !haveDofCommand || (uint32_t)(now - lastDofCommandMs) > ESC_FAILSAFE_MS;

  if (commandTimedOut) {
    bool needsNeutralWrite = !escFailsafeActive || motorOutputActive;
    if (!escFailsafeActive)
      Serial.println(F("ESC FAILSAFE: DOF command timeout -> all thrusters NEUTRAL"));
    escFailsafeActive = true;
    haveDofCommand = false;
    yawHoldActive = false;
    for (uint8_t i = 0; i < 6; ++i) dofCommand[i] = 0.0f;
    if (needsNeutralWrite) writeAllEscNeutral();
    lastEscUpdateMs = now;
    return;
  }

  escFailsafeActive = false;
  if ((uint32_t)(now - lastEscUpdateMs) < ESC_UPDATE_MS) return;
  lastEscUpdateMs = now;

  // Apply heading hold when operator yaw command is zero; otherwise use manual yaw.
  float surge = dofCommand[0];
  float sway  = dofCommand[1];
  float heave = dofCommand[2];
  float rollCmd  = dofCommand[3];
  float pitchCmd = dofCommand[4];
  float yawCmd   = calculateYawHoldEffort();

  // EXACT sign matrix supplied by the user. T1..T8 correspond to ESC1..ESC8.
  float mix[ESC_COUNT] = {
    +surge - sway - heave - rollCmd - pitchCmd - yawCmd, // T1
    +surge + sway - heave + rollCmd - pitchCmd + yawCmd, // T2
    +surge + sway + heave - rollCmd + pitchCmd + yawCmd, // T3
    +surge - sway + heave + rollCmd + pitchCmd - yawCmd, // T4
    -surge - sway - heave - rollCmd + pitchCmd + yawCmd, // T5
    -surge + sway - heave + rollCmd + pitchCmd - yawCmd, // T6
    -surge + sway + heave - rollCmd - pitchCmd + yawCmd, // T7
    -surge - sway + heave + rollCmd - pitchCmd - yawCmd  // T8
  };

  // Apply per-motor polarity correction without changing the user-supplied DOF matrix.
  for (uint8_t i = 0; i < ESC_COUNT; ++i)
    mix[i] *= (float)THRUSTER_POLARITY[i];

  // Normalize together to preserve the requested force/torque direction while
  // preventing any one motor command from exceeding the ESC range.
  float largest = 1.0f;
  for (uint8_t i = 0; i < ESC_COUNT; ++i) {
    float a = fabs(mix[i]);
    if (a > largest) largest = a;
  }

  motorOutputActive = false;
  for (uint8_t i = 0; i < ESC_COUNT; ++i) {
    float command = clampFloat(mix[i] / largest, -1.0f, 1.0f);
    if (fabs(command) < MIX_DEADBAND) command = 0.0f;

    int pulse;
    if (command >= 0.0f) {
      pulse = ESC_NEUTRAL_US + (int)lroundf(command * (ESC_MAX_US - ESC_NEUTRAL_US));
    } else {
      pulse = ESC_NEUTRAL_US + (int)lroundf(command * (ESC_NEUTRAL_US - ESC_MIN_US));
    }
    pulse = constrain(pulse, ESC_MIN_US, ESC_MAX_US);
    escPulse[i] = pulse;
    esc[i].writeMicroseconds(pulse);
    if (fabs(command) >= MIX_DEADBAND) motorOutputActive = true;
  }
}

bool parseDofLine(char *line) {
  char *token = strtok(line, ",");
  if (!token || strcmp(token, "DOF") != 0) return false;

  float values[6];
  for (uint8_t i = 0; i < 6; ++i) {
    token = strtok(NULL, ",");
    if (!token || !*token) return false;
    char *endPtr = NULL;
    double parsed = strtod(token, &endPtr);
    if (endPtr == token || *endPtr != '\0' || isnan(parsed) || isinf(parsed)) return false;
    if (parsed < -1.0 || parsed > 1.0) return false;
    values[i] = (float)parsed;
  }
  if (strtok(NULL, ",") != NULL) return false;

  for (uint8_t i = 0; i < 6; ++i) dofCommand[i] = values[i];
  haveDofCommand = true;
  escFailsafeActive = false;
  lastDofCommandMs = millis();
  return true;
}

void handleSerialLine(char *line) {
  // Trim leading spaces.
  while (*line == ' ' || *line == '\t') ++line;
  if (!*line) return;

  if (strcmp(line, "m") == 0 || strcmp(line, "M") == 0) {
    writeAllEscNeutral(); haveDofCommand = false; yawHoldActive = false; escFailsafeActive = true;
    calibrateMag(); calibrateImu(); printHeader();
    return;
  }
  if (strcmp(line, "c") == 0 || strcmp(line, "C") == 0) {
    writeAllEscNeutral(); haveDofCommand = false; yawHoldActive = false; escFailsafeActive = true;
    calibrateImu(); printHeader();
    return;
  }
  if (strcmp(line, "STOP") == 0) {
    haveDofCommand = false;
    yawHoldActive = false;
    for (uint8_t i = 0; i < 6; ++i) dofCommand[i] = 0.0f;
    writeAllEscNeutral();
    escFailsafeActive = true;
    Serial.println(F("ACK,STOPPED,8"));
    return;
  }
  if (strcmp(line, "PING") == 0) {
    Serial.println(F("PONG,NANO_8DOF"));
    return;
  }
  if (strcmp(line, "STATUS") == 0) {
    Serial.print(F("STATUS,ESC_FAILSAFE=")); Serial.print(escFailsafeActive ? 1 : 0);
    Serial.print(F(",MAG_VALID=")); Serial.print(magValid ? 1 : 0);
    Serial.print(F(",MAG_TRUSTED=")); Serial.print((magTrusted && !magNormDisturbed && !magInnovationDisturbed) ? 1 : 0);
    Serial.print(F(",YAW=")); Serial.print(yaw, 2);
    Serial.print(F(",YAW_RATE=")); Serial.println(yawRateDps, 3);
    return;
  }
  if (strncmp(line, "DOF,", 4) == 0) {
    if (parseDofLine(line)) {
      static bool firstDofAckSent = false;
      if (!firstDofAckSent) {
        Serial.println(F("ACK,DOF,8"));
        firstDofAckSent = true;
      }
    } else {
      Serial.println(F("ERROR,BAD_DOF_COMMAND,FORMAT=DOF,surge,sway,heave,roll,pitch,yaw,RANGE=-1..1"));
    }
    return;
  }
  Serial.print(F("UNKNOWN_COMMAND,")); Serial.println(line);
}

void serviceSerialCommands() {
  static char lineBuffer[80];
  static uint8_t lineLength = 0;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    // Preserve the convenient single-character Serial Monitor commands without
    // requiring a newline; DOF commands always begin with the text "DOF,".
    if (lineLength == 0 && (c == 'm' || c == 'M' || c == 'c' || c == 'C')) {
      lineBuffer[0] = c;
      lineBuffer[1] = '\0';
      handleSerialLine(lineBuffer);
      continue;
    }
    if (c == '\n') {
      lineBuffer[lineLength] = '\0';
      handleSerialLine(lineBuffer);
      lineLength = 0;
    } else if (lineLength < sizeof(lineBuffer) - 1) {
      lineBuffer[lineLength++] = c;
    } else {
      lineLength = 0;
      Serial.println(F("ERROR,SERIAL_COMMAND_TOO_LONG"));
    }
  }
}

// ----------------------------------------------------------------- main ---
void setup() {
  wdt_disable();
  Serial.begin(SERIAL_BAUD);
  attachEscs();                 // send neutral to all ESCs before IMU calibration
  bool resumed = restoreState();
  if (!resumed) delay(200);
  Serial.println(resumed ? F("NANO IMU RESUMING") : F("NANO IMU START"));
  wdt_enable(WDTO_1S);

  i2cBegin();
  if (!resumed) i2cScan();
  for (uint16_t tries = 0; !mpuInit(); tries++) {
    if (tries % 5 == 0) {                     // print once a second, retry every 200 ms
      Serial.print(F("MPU6050 NOT FOUND - CHECK SDA=A4, SCL=A5, VCC, GND"));
      printBusState();
      Serial.println();
    }
    for (uint8_t i = 0; i < 2; i++) { wdt_reset(); delay(100); }
    i2cBegin();
  }
  Serial.print(F("MPU6050 FOUND AT 0x")); Serial.println(mpuAddr, HEX);

  if (magInit()) {
    Serial.print(F("MAGNETOMETER FOUND: ")); printMagName(); Serial.println();
  } else {
    Serial.println(F("NO MAGNETOMETER FOUND - YAW GYRO ONLY (will keep looking)"));
  }
  lastMagRetryMs = millis();
  loadMagCal();

  if (resumed) {
    // fresh accelerometer / compass state; angles, bias and row numbers come from before the reset
    float a[3], g[3];
    for (uint8_t i = 0; i < 20; i++) {
      if (mpuRead(a, g)) for (uint8_t k = 0; k < 3; k++) acc[k] = (i == 0) ? a[k] : acc[k] + 0.3 * (a[k] - acc[k]);
      delay(5);
    }
    if (magType != MAG_NONE) {
      lastMagUpdateMs = millis();
      for (uint8_t i = 0; i < 10; i++) { magUpdate(); delay(MAG_INTERVAL_MS); }
    }
    headingAtCheck = filtHeading;
    gyroTurn = 0;
    remeasureGyroBias();
    Serial.print(F("RESUMED AFTER RESET #")); Serial.print(resumeCount);
    Serial.print(F(" (watchdog or serial-port reset) - KEPT CALIBRATION, ANGLES AND ROW NUMBERS (MAG: "));
    printMagName(); Serial.println(F(")"));
    saveState();
  } else {
    resumeCount = 0;
    // A new MAG_CAL_MAGIC invalidates the old, short calibration once. After a
    // successful 3D sweep it is stored in EEPROM and reused on later boots.
    if (magType != MAG_NONE && magCal.magic != MAG_CAL_MAGIC) {
      calibrateMag();
    } else if (magCal.magic == MAG_CAL_MAGIC) {
      Serial.println(F("USING VALID 3D MAG CALIBRATION FROM EEPROM"));
    }
    Serial.println(F("NEXT: KEEP THE IMU FIXED AND STILL FOR GYRO CALIBRATION."));
    calibrateImu();
  }
  printHeader();
  Serial.println(F("THRUSTER MIXER: user 6-DOF matrix | order T1..T8 | command DOF,surge,sway,heave,roll,pitch,yaw"));
  Serial.println(F("YAW CONTROL: manual yaw when |yaw input| >= 0.04; otherwise compass heading hold"));
  Serial.println(F("CALIBRATION: 45 s 3D MAG (first calibration only), then 1500 stable gyro samples"));
  Serial.println(F("EMI GUARD: clean-field baseline frozen while thrusters active; compass/gyro innovation gate enabled"));
  Serial.println(F("SEND DOF COMMAND AT LEAST EVERY 500 ms; STOP OR TIMEOUT SENDS NEUTRAL"));

  lastLoopUs = micros();
  lastMagMs = lastPrintMs = millis();
}

void loop() {
  wdt_reset();

  // Line-based host commands: DOF,... / STOP / PING / STATUS / m / c.
  serviceSerialCommands();

  uint32_t nowUs = micros();
  if (nowUs - lastLoopUs >= LOOP_INTERVAL_US) {
    float dt = (nowUs - lastLoopUs) * 1e-6;
    lastLoopUs = nowUs;
    if (dt > 0.05) dt = 0.05;
    filterUpdate(dt);
  }

  uint32_t nowMs = millis();
  if (nowMs - lastMagMs >= MAG_INTERVAL_MS) {
    lastMagMs = nowMs;
    magUpdate();
  }
  magRetry();
  magDirectionCheck();
  updateThrusters();

  if (nowMs - lastPrintMs >= PRINT_INTERVAL_MS) {
    lastPrintMs = nowMs;
    rowNo++;
    Serial.print(rowNo);                               Serial.print(F(" | "));
    Serial.print(wrap180(roll - levelRoll), 2);        Serial.print(F(" | "));
    Serial.print(pitch - levelPitch, 2);               Serial.print(F(" | "));
    Serial.print(yaw, 2);                              Serial.print(F(" | "));
    Serial.print((long)lround(magF[0]));               Serial.print(F(" | "));
    Serial.print((long)lround(magF[1]));               Serial.print(F(" | "));
    Serial.print((long)lround(magF[2]));               Serial.print(F(" | "));
    Serial.print(magValid ? rawHeading : 0.0, 2);      Serial.print(F(" | "));
    Serial.print(magValid ? filtHeading : 0.0, 2);     Serial.print(F(" | "));
    Serial.print(mpuErr);                              Serial.print(F(" | "));
    Serial.print(magErr);                              Serial.print(F(" | "));
    Serial.print(magValid ? 1 : 0);                    Serial.print(F(" | "));
    Serial.print((magTrusted && !magNormDisturbed && !magInnovationDisturbed) ? 1 : 0); Serial.print(F(" | "));
    Serial.print(yawRateDps, 3);                        Serial.print(F(" | "));
    Serial.println(escFailsafeActive ? 1 : 0);
    saveState();
  }
}
