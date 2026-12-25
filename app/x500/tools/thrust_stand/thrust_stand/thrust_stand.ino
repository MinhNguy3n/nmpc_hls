// Thrust stand: one 2216 motor + BLHeli_S ESC (PWM) + YZC-131 load cell on an HX711.
// Board: Arduino Uno or Nano (ATmega328P, 16 MHz, 5 V).
//
// Wiring
//   D9  -> ESC signal (white/yellow). ESC signal ground (black) -> Arduino GND.
//          PWM at 400 Hz, 1000-2000 us, as PX4 drives the ESCs on the X500.
//   D4  <- HX711 DOUT,  D5 -> HX711 SCK,  HX711 VCC 5 V, GND.
//          Whadda WPSE471 board: DT -> D4, SCK -> D5, VCC -> 5V, GND -> GND (not the manual's
//          D2/D3: here they are the kill button and the rpm input). Cell on E+ red, E- black,
//          A- white, A+ green; B+/B- unused. Load cell: YZC-131, 20 kg rated.
//          HX711 RATE pin must be HIGH for 80 samples/s (many boards tie it LOW = 10 SPS);
//          the WPSE471 does not bring RATE out: check the rate from hx_seq in the log.
//   D3  <- rpm sensor, digital out (IR reflective module on a strip of white tape on the bell),
//          one falling edge per revolution (PULSES_PER_REV). After an accepted edge, edges are
//          ignored for 37.5 % of the last period: the LM393 also fires at the tape's trailing edge
//          (seen at 26 % of a turn on 2026-12-15, which doubled the reading). A second mark beyond
//          27 % of a turn (check_17: 40 %) still doubles it: one clean mark is the real fix.
//          After every edge the pin's interrupt is masked for RPM_HOLDOFF_US and loop() unmasks
//          it: a chattering comparator can no longer starve the serial receiver (check_17).
//   D2  <- kill button to GND (normally open). Pressing it forces 1000 us at once: the
//          emergency stop. Every other way down (x, a test's end or idle step, an abort, a reject,
//          the watchdog, a lower limit) ramps at RAMP_DOWN_MS_PER_US: an abrupt cut lets the ESC's
//          active braking twist the self-locking prop off its thread (2026-12-15, check_17 and
//          check_18: the prop came off at a cut from 2760 rpm). Going up is immediate.
//   A0  <- battery voltage through a divider (optional),  A1 <- current sensor (optional).
//   A4 (SDA), A5 (SCL) <-> INA228 power monitor (Adafruit #5832, I2C address 0x40: A0/A1 pads open),
//          header VIN -> 5V, GND -> GND, SCL -> A5, SDA -> A4 (I2C at 100 kHz, board pull-ups 10 kOhm).
//          Current, high side, through the screw terminal only: Vin+ to the battery +, Vin- on
//          towards the ESC + (through the Fluke in series, set-up A). The board's own 15 mOhm
//          shunt (2 W, 1 % per the board file): set-up A only, to 1800 us (about 8 A, spec; the
//          terminal is rated about 10 A, the ADC clips at 10.9 A). Above 1800 us (set-up B) the
//          board is taken out of the current path and the Fluke alone reads the current.
//          ESC-input voltage (2026-12-21): solder jumper SJ1 stays OPEN (as shipped). A sense wire
//          runs from the terminal's middle screw (VBUS) to the ESC's + input, at the ESC end of
//          its power lead, through 1 kOhm (>= 0.5 W) at that end. VBUS then reads the voltage the
//          ESC gets, after the shunt, the Fluke's burden and the leads, in set-ups A and B. It is
//          referred to this board's GND = Arduino GND = the ESC's signal ground, so to the ESC's
//          own ground. VBUS input impedance 0.8-1.2 MOhm: the 1 kOhm reads 0.1 % low
//          (analyse_sweep.py --vbus-series-ohm 1000 corrects it). Closing SJ1 would read the
//          battery side instead, up to about 0.5 V high at 1800 us.
//          The firmware logs raw ADC counts; the shunt's resistance is applied on the PC
//          (analyse_sweep.py --shunt-mohm). Without the board the sketch runs as v3.3 and the two
//          INA columns stay empty.
//
// Serial 500000 baud (exact on a 16 MHz AVR and on the CH340; 230400 is 3.5 % off on the AVR and
// garbled the commands on 2026-12-15). Commands are lines "<payload>*<CRC-8 hex>" (protocol.h),
// sent by stand_log.py. A line that fails the CRC or the format is treated as a stop (#REJECT).
//   S            throttle sweep (procedure 5.1): 0..100 % in 5 % steps, 2.5 % steps in 30..60 %, 3 s each,
//                back to 1000 us for 3 s before each level and after the last, so every level
//                has its own zero: catches load-cell creep (about 2 g after a load, check_15) and
//                anything that changes on the stand mid-sweep (check_17: the prop worked loose,
//                and the zero moved 12 g, about the prop's mass)
//   T            step test (5.3): 30 % -> 60 % -> 30 % ..., 5 up and 5 down steps, 2 s each; its
//                down-steps are abrupt on purpose (motor_tau_down): tighten the prop firmly first
//   M1150        hold 1150 us (manual), clamped to the limit
//   L1600        set the upper limit (1000..2000 us; default 1600, so a first sweep stops at 60 %)
//   Z<text>      write a marker line, e.g. "Z tare" or "Z 500 g"
//   R            clear a kill (only with the kill button released)
//   ESCCAL_HIGH  ESC throttle calibration, 2000 us (PROPS OFF);  ESCCAL_LOW  back to 1000 us
//   K            keep-alive, sent by the PC every 0.2 s
//   x            stop: 1000 us at once
// During a test, any line except K stops it. Watchdog: with the throttle above 1000 us or a
// test running, no valid line for 1 s -> stop (#WATCHDOG): the PC or the cable is gone.
//
// AVR hardware watchdog (v3.4): if loop() stops running for 250 ms (a stuck I2C bus, anything), the
// chip resets; D9 then carries no pulses and the ESC cuts the motor (an abrupt stop, like the kill).
//
// Output, every 5 ms (200 Hz):  D,t_us,cmd_us,hx_seq,hx_raw,rpm,pulses,a0,a1,ina_vsh,ina_vbus
//   cmd_us is the pulse width the ESC gets now (during a ramp, the ramp's value).
//   ina_vsh, ina_vbus: the INA228's latest shunt and bus voltage, raw 20-bit counts (signed):
//   shunt 312.5 nV/count (ADCRANGE 0, +-163.84 mV), bus 195.3125 uV/count. Each conversion averages
//   4 x (bus 150 us + shunt 1052 us), so a new value every 4.8 ms; a row repeats it until then.
//   Both empty when the board is missing or a read failed.
//   hx_seq counts HX711 samples (10 or 80/s); a row repeats hx_raw until hx_seq changes.
//   rpm is from the last pulse period; pulses is the running count of accepted pulses, for
//   rpm averaged over a whole step in the analysis.
//   Lines starting with '#' are events (test steps, markers, '#KILL button', ...).
#include <Arduino.h>
#include <Wire.h>
#include <avr/wdt.h>
#include "protocol.h"

const uint8_t PIN_KILL = 2, PIN_RPM = 3, PIN_HX_DOUT = 4, PIN_HX_SCK = 5;  // ESC on D9 (OC1A)
const uint16_t US_MIN = 1000, US_MAX = 2000;
const uint8_t PULSES_PER_REV = 1;
const uint32_t LOG_PERIOD_US = 5000;
const uint32_t RPM_TIMEOUT_US = 300000;   // no pulse for 0.3 s -> 0 rpm
const uint32_t RPM_DEBOUNCE_US = 500;     // ignores edges closer than 0.5 ms (120 000 rpm at 1 pulse/rev)
const uint32_t RPM_HOLDOFF_US = 500;      // INT1 masked this long after each edge (chatter guard)
const uint16_t IDLE_HOLD_MS = 3000;       // sweep: 1000 us between levels, for the zero
const uint32_t WATCHDOG_MS = 1000;        // no valid line for this long while running -> stop

volatile bool killed = false;
bool killReported = false;   // '#KILL button' printed once per kill
volatile uint32_t lastPulseUs = 0, pulsePeriodUs = 0, pulseCount = 0;
volatile uint32_t rpmMaskUs = 0;
volatile bool rpmMasked = false;
uint16_t usLimit = 1600;
uint16_t cmdUs = US_MIN;     // target
uint16_t outUs = US_MIN;     // what the ESC gets; ramps down to cmdUs, jumps up
uint32_t lastSlewMs = 0;
const uint8_t RAMP_DOWN_MS_PER_US = 4;  // 250 us/s: 1450 -> 1000 in 1.8 s, 2000 -> 1000 in 4 s
uint32_t lastValidMs = 0;

// ---------------------------------------------------------------- ESC output (Timer1)
static void writeOcr(uint16_t us) {
  noInterrupts();
  OCR1A = 2 * us - 1;  // 0.5 us ticks
  interrupts();
}

static uint16_t clampUs(uint16_t us) {
  if (us < US_MIN) us = US_MIN;
  if (us > usLimit) us = usLimit;
  if (killed) us = US_MIN;
  return us;
}

// Set the target. Up: at once. Down: slewEsc() ramps the output.
void setEsc(uint16_t us) {
  cmdUs = clampUs(us);
  if (cmdUs >= outUs) { outUs = cmdUs; writeOcr(outUs); }
  lastSlewMs = millis();
}

// Set target and output at once, also down (step test, ESC calibration).
void setEscNow(uint16_t us) {
  cmdUs = outUs = clampUs(us);
  writeOcr(outUs);
}

void slewEsc() {
  if (killed) { cmdUs = outUs = US_MIN; writeOcr(US_MIN); return; }  // also undoes a ramp write that raced killIsr
  uint32_t now = millis();
  if (outUs <= cmdUs) { lastSlewMs = now; return; }
  uint32_t n = (now - lastSlewMs) / RAMP_DOWN_MS_PER_US;
  if (n == 0) return;
  lastSlewMs += n * RAMP_DOWN_MS_PER_US;
  outUs = (outUs - cmdUs > n) ? (uint16_t)(outUs - n) : cmdUs;
  writeOcr(outUs);
}

void killIsr() {
  OCR1A = 2 * US_MIN - 1;
  killed = true;
}

// ---------------------------------------------------------------- rpm
// PIN_RPM is D3 = INT1 on the ATmega328P: EIMSK/EIFR below use INT1.
void rpmIsr() {
  uint32_t now = micros();
  EIMSK &= ~_BV(INT1);  // holdoff: rpmUnmask() in loop() re-enables
  rpmMaskUs = now;
  rpmMasked = true;
  uint32_t dt = now - lastPulseUs;
  uint32_t window = RPM_DEBOUNCE_US;
  if (pulsePeriodUs != 0 && dt < RPM_TIMEOUT_US) {
    // 37.5 % of the last accepted period, by shifts: a 32-bit division here (v3) took about
    // 40 us on the AVR, long enough to overrun the UART receive buffer at 500 kbaud (#REJECT 2).
    uint32_t adaptive = (pulsePeriodUs >> 2) + (pulsePeriodUs >> 3);
    if (adaptive > window) window = adaptive;
  }
  if (dt >= window) {
    pulsePeriodUs = (dt < RPM_TIMEOUT_US) ? dt : 0;  // after a stop, the first edge gives no period
    lastPulseUs = now;
    pulseCount++;
  }
}

void rpmUnmask() {
  if (!rpmMasked) return;              // INT1 is masked, so the ISR cannot change rpmMaskUs now
  if (micros() - rpmMaskUs < RPM_HOLDOFF_US) return;
  rpmMasked = false;
  EIFR = _BV(INTF1);                   // drop an edge latched during the holdoff
  EIMSK |= _BV(INT1);
}

uint32_t pulsesNow() {
  noInterrupts();
  uint32_t c = pulseCount;
  interrupts();
  return c;
}

uint32_t rpmNow() {
  noInterrupts();
  uint32_t last = lastPulseUs, period = pulsePeriodUs;
  interrupts();
  if (period == 0 || micros() - last > RPM_TIMEOUT_US) return 0;
  return 60000000UL / (period * PULSES_PER_REV);
}

// ---------------------------------------------------------------- HX711 (channel A, gain 128)
long hxRaw = 0;
uint32_t hxSeq = 0;

bool hxReady() { return digitalRead(PIN_HX_DOUT) == LOW; }

// One SCK pulse. SCK high over 60 us powers the HX711 down mid-read: in v3 the 40 us rpm ISR
// stretched pulses that far, giving samples like 0xFFFFFF or a correct head with trailing ones.
// Interrupts are off for the high phase only (about 10 us, under one UART byte at 500 kbaud,
// which the 2-byte receive buffer absorbs); an rpm edge is time-stamped at most that late.
static uint8_t hxClock() {
  noInterrupts();
  digitalWrite(PIN_HX_SCK, HIGH);
  delayMicroseconds(1);
  uint8_t b = (digitalRead(PIN_HX_DOUT) == HIGH);
  digitalWrite(PIN_HX_SCK, LOW);
  interrupts();
  delayMicroseconds(1);
  return b;
}

long hxRead() {
  uint32_t v = 0;
  for (uint8_t i = 0; i < 24; i++) v = (v << 1) | hxClock();
  hxClock();  // 25th pulse: channel A, gain 128 next
  if (v & 0x800000UL) v |= 0xFF000000UL;  // sign-extend 24 -> 32 bit
  return (long)v;
}

// ---------------------------------------------------------------- INA228 (I2C)
// Registers (TI SBOSA20): CONFIG 0x00, ADC_CONFIG 0x01, VSHUNT 0x04 and VBUS 0x05 (24 bit, the
// value in bits 23..4, two's complement), MANUFACTURER_ID 0x3E (0x5449 "TI"), DEVICE_ID 0x3F
// (bits 15..4 = 0x228). Only raw counts leave the board: the shunt value lives in the analysis.
const uint8_t INA_ADDR = 0x40;
const uint8_t INA_CONFIG = 0x00, INA_ADC_CONFIG = 0x01, INA_VSHUNT = 0x04, INA_VBUS = 0x05;
const uint8_t INA_MFR_ID = 0x3E, INA_DEV_ID = 0x3F;
// MODE 0xB continuous shunt + bus, VBUSCT 150 us (2), VSHCT 1052 us (5), VTCT 50 us (0), AVG 4 (1)
const uint16_t INA_ADC_CONFIG_VALUE = (0xBu << 12) | (2u << 9) | (5u << 6) | (0u << 3) | 1u;  // 0xB541
const uint32_t INA_I2C_TIMEOUT_US = 2000;   // a stuck bus gives up and resets the TWI, never hangs loop()

bool inaOk = false;
uint32_t inaErrors = 0, inaErrorsReported = 0, inaReportMs = 0;

static bool inaWrite16(uint8_t reg, uint16_t v) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(v >> 8));
  Wire.write((uint8_t)v);
  return Wire.endTransmission() == 0;
}

// n = 2 or 3 bytes, big-endian, into *v
static bool inaRead(uint8_t reg, uint8_t n, uint32_t *v) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;   // repeated start
  if (Wire.requestFrom(INA_ADDR, n) != n) return false;
  uint32_t x = 0;
  for (uint8_t i = 0; i < n; i++) x = (x << 8) | (uint8_t)Wire.read();
  *v = x;
  return true;
}

// 24-bit register -> signed 20-bit count
static int32_t ina20(uint32_t r24) {
  int32_t c = (int32_t)(r24 >> 4);
  if (c & 0x80000L) c -= 0x100000L;
  return c;
}

void inaInit() {
  Wire.begin();
  // 100 kHz: the board's 10 kOhm pull-ups (parallel with the AVR's internal ones) and breadboard
  // wiring of a few tens of pF miss the 300 ns rise time that 400 kHz needs (INA228 datasheet 6.6);
  // 100 kHz allows 1000 ns. Two reads then take about 1.2 ms of the 5 ms row period.
  Wire.setClock(100000);
  Wire.setWireTimeout(INA_I2C_TIMEOUT_US, true);
  uint32_t mfr = 0, dev = 0;
  if (!inaRead(INA_MFR_ID, 2, &mfr) || !inaRead(INA_DEV_ID, 2, &dev) || mfr != 0x5449 || (dev >> 4) != 0x228) {
    Serial.print(F("#INA228 not found at 0x")); Serial.print(INA_ADDR, HEX);
    Serial.print(F(" (mfr 0x")); Serial.print(mfr, HEX); Serial.print(F(" dev 0x")); Serial.print(dev, HEX);
    Serial.println(F("): ina_vsh and ina_vbus stay empty"));
    return;
  }
  inaWrite16(INA_CONFIG, 0x8000);   // RST: defaults (ADCRANGE 0 = +-163.84 mV)
  delay(2);
  uint32_t back = 0;
  if (!inaWrite16(INA_ADC_CONFIG, INA_ADC_CONFIG_VALUE) || !inaRead(INA_ADC_CONFIG, 2, &back) ||
      back != INA_ADC_CONFIG_VALUE) {
    Serial.print(F("#INA228 configuration failed, read back 0x")); Serial.println(back, HEX);
    return;
  }
  inaOk = true;
  Serial.print(F("#INA228 ok addr 0x")); Serial.print(INA_ADDR, HEX);
  Serial.print(F(" dev 0x")); Serial.print(dev, HEX);
  Serial.print(F(" adc_config 0x")); Serial.print(INA_ADC_CONFIG_VALUE, HEX);
  Serial.println(F(" vsh_nV_per_count 312.5 vbus_uV_per_count 195.3125"));
}

// Latest shunt and bus counts; false (and counted) if a read failed.
bool inaSample(int32_t *vsh, int32_t *vbus) {
  if (!inaOk) return false;
  uint32_t a, b;
  if (inaRead(INA_VSHUNT, 3, &a)) {
    rpmUnmask();
    if (inaRead(INA_VBUS, 3, &b)) {
      *vsh = ina20(a);
      *vbus = ina20(b);
      return true;
    }
  }
  inaErrors++;
  Wire.clearWireTimeoutFlag();
  return false;
}

// At most one '#INA228 read errors' line per second, while the count grows.
void inaReport() {
  if (inaErrors == inaErrorsReported || millis() - inaReportMs < 1000) return;
  inaReportMs = millis();
  inaErrorsReported = inaErrors;
  Serial.print(F("#INA228 read errors ")); Serial.println(inaErrors);
}

// ---------------------------------------------------------------- test sequences
const uint8_t MAX_STEPS = 64;
uint16_t seqUs[MAX_STEPS];
uint16_t seqHoldMs[MAX_STEPS];
uint8_t seqLen = 0, seqIdx = 0;
bool testRunning = false;
bool seqAbrupt = false;      // step test: level changes at once, also down
uint32_t stepStartMs = 0;
const char *testName = "";

void buildSweep() {
  seqLen = 0;
  seqAbrupt = false;
  // per-mille of throttle: 50..300 by 50, 325..600 by 25, 650..1000 by 50; each level is
  // preceded by 1000 us, and the sweep ends with 1000 us: idle, level, idle, level, ..., idle
  for (uint16_t pm = 50; pm <= 1000;) {
    uint16_t us = US_MIN + pm;  // 1000 + 1 us per per-mille
    if (us <= usLimit && seqLen + 3 <= MAX_STEPS) {
      seqUs[seqLen] = US_MIN; seqHoldMs[seqLen++] = IDLE_HOLD_MS;
      seqUs[seqLen] = us;     seqHoldMs[seqLen++] = 3000;
    }
    pm += (pm >= 300 && pm < 600) ? 25 : 50;
  }
  if (seqLen > 0) { seqUs[seqLen] = US_MIN; seqHoldMs[seqLen++] = IDLE_HOLD_MS; }
}

void buildSteps() {
  seqLen = 0;
  seqAbrupt = true;
  const uint16_t lo = US_MIN + 300, hi = US_MIN + 600;
  seqUs[seqLen] = lo; seqHoldMs[seqLen++] = 3000;  // settle at 30 %
  for (uint8_t k = 0; k < 5; k++) {
    seqUs[seqLen] = hi; seqHoldMs[seqLen++] = 2000;
    seqUs[seqLen] = lo; seqHoldMs[seqLen++] = 2000;
  }
}

void startTest(const char *name) {
  if (killed) { Serial.println(F("#REFUSED killed; release the button and send R")); return; }
  if (seqLen == 0) { Serial.println(F("#REFUSED no step under the limit")); return; }
  for (uint8_t i = 0; i < seqLen; i++) {
    if (seqUs[i] > usLimit) { Serial.print(F("#REFUSED step above limit L")); Serial.println(usLimit); return; }
  }
  testName = name;
  testRunning = true;
  seqIdx = 0;
  stepStartMs = millis();
  if (seqAbrupt) setEscNow(seqUs[0]); else setEsc(seqUs[0]);
  Serial.print(F("#BEGIN ")); Serial.print(testName); Serial.print(F(" limit_us=")); Serial.println(usLimit);
  Serial.print(F("#STEP ")); Serial.println(seqUs[0]);
}

void stopTest(const __FlashStringHelper *why) {
  setEsc(US_MIN);
  if (testRunning) { Serial.print(F("#ABORT ")); Serial.print(testName); Serial.print(' '); Serial.println(why); }
  testRunning = false;
}

void runTest() {
  if (!testRunning) return;
  if (killed) { stopTest(F("kill")); return; }
  if (outUs != cmdUs) { stepStartMs = millis(); return; }  // a step's hold starts when the ramp is done
  if (millis() - stepStartMs < seqHoldMs[seqIdx]) return;
  seqIdx++;
  if (seqIdx >= seqLen) {
    setEsc(US_MIN);
    testRunning = false;
    Serial.print(F("#END ")); Serial.println(testName);
    return;
  }
  stepStartMs = millis();
  if (seqAbrupt) setEscNow(seqUs[seqIdx]); else setEsc(seqUs[seqIdx]);
  Serial.print(F("#STEP ")); Serial.println(seqUs[seqIdx]);
}

// ---------------------------------------------------------------- commands
char line[40];
uint8_t lineLen = 0;
bool lineOverflow = false;

void reject(ParseErr e) {
  bool wasRunning = outUs > US_MIN || testRunning;
  if (testRunning) stopTest(F("reject"));
  setEsc(US_MIN);
  Serial.print(F("#REJECT ")); Serial.print((int)e);
  Serial.print(wasRunning ? F(" -> stop") : F(""));
  Serial.print(F(" len=")); Serial.print(lineLen);
  Serial.print(F(" hex="));  // the bytes received, to tell dropped bytes from corrupted ones
  for (uint8_t i = 0; i < lineLen; i++) {
    uint8_t b = (uint8_t)line[i];
    if (b < 16) Serial.print('0');
    Serial.print(b, HEX);
  }
  Serial.println();
}

void handleLine() {
  line[lineLen] = 0;
  if (lineOverflow) { reject(ERR_FORMAT); return; }
  Cmd c;
  ParseErr e = parseLine(line, &c);
  if (e != PARSE_OK) { reject(e); return; }
  lastValidMs = millis();
  if (c.type == CMD_KEEPALIVE) return;
  if (testRunning) { stopTest(F("command")); return; }  // any other line stops a test
  switch (c.type) {
    case CMD_SWEEP: buildSweep(); startTest("sweep"); break;
    case CMD_STEPS: buildSteps(); startTest("steps"); break;
    case CMD_MANUAL:
      if (killed) { Serial.println(F("#REFUSED killed")); break; }
      setEsc(c.value);
      Serial.print(F("#MANUAL ")); Serial.println(cmdUs);
      break;
    case CMD_LIMIT:
      usLimit = c.value;
      if (cmdUs > usLimit) setEsc(usLimit);
      Serial.print(F("#LIMIT ")); Serial.println(usLimit);
      break;
    case CMD_MARK: Serial.print(F("#MARK ")); Serial.println(c.text); break;
    case CMD_RESET:
      if (digitalRead(PIN_KILL) == LOW) { Serial.println(F("#REFUSED kill button still pressed")); break; }
      killed = false; killReported = false; setEsc(US_MIN); Serial.println(F("#RESET")); break;
    case CMD_ESCCAL_HIGH:
      if (killed) { Serial.println(F("#REFUSED killed")); break; }
      writeOcr(US_MAX); cmdUs = outUs = US_MAX;  // bypasses the limit on purpose: calibration only
      Serial.println(F("#ESCCAL HIGH 2000 us: PROPS OFF. Power the ESC now, wait for the calibration beeps, then send ESCCAL_LOW"));
      break;
    case CMD_ESCCAL_LOW: setEscNow(US_MIN); Serial.println(F("#ESCCAL LOW 1000 us: wait for the confirmation beeps")); break;
    case CMD_STOP: default: setEsc(US_MIN); Serial.println(F("#STOP")); break;
  }
}

void pollSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (lineLen > 0 || lineOverflow) handleLine();
      lineLen = 0;
      lineOverflow = false;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = ch;
    } else {
      lineOverflow = true;
    }
  }
}

void watchdog() {
  if ((cmdUs > US_MIN || testRunning) && millis() - lastValidMs > WATCHDOG_MS) {
    if (testRunning) stopTest(F("watchdog"));
    setEsc(US_MIN);
    Serial.println(F("#WATCHDOG no valid line for 1 s -> stop"));
  }
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  MCUSR = 0;        // after a watchdog reset the watchdog stays on: off until setup() is done
  wdt_disable();
  // ESC output first, at 1000 us, so the ESC only ever sees "stop" from boot.
  pinMode(9, OUTPUT);
  TCCR1A = _BV(COM1A1) | _BV(WGM11);               // fast PWM, TOP = ICR1, non-inverting OC1A
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);    // prescaler 8 -> 0.5 us ticks
  ICR1 = 4999;                                     // 2500 us period = 400 Hz
  OCR1A = 2 * US_MIN - 1;

  pinMode(PIN_KILL, INPUT_PULLUP);
  pinMode(PIN_RPM, INPUT_PULLUP);
  pinMode(PIN_HX_DOUT, INPUT);
  pinMode(PIN_HX_SCK, OUTPUT);
  digitalWrite(PIN_HX_SCK, LOW);
  attachInterrupt(digitalPinToInterrupt(PIN_KILL), killIsr, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_RPM), rpmIsr, FALLING);

  Serial.begin(500000);
  Serial.println(F("#thrust_stand v3.4: D,t_us,cmd_us,hx_seq,hx_raw,rpm,pulses,a0,a1,ina_vsh,ina_vbus"));
  inaInit();
  Serial.print(F("#LIMIT ")); Serial.println(usLimit);
  wdt_enable(WDTO_250MS);
}

void loop() {
  static uint32_t nextLogUs = micros();
  wdt_reset();
  if (digitalRead(PIN_KILL) == LOW) killIsr();
  if (killed && !killReported) { Serial.println(F("#KILL button")); killReported = true; }
  rpmUnmask();
  if (hxReady()) { hxRaw = hxRead(); hxSeq++; }
  rpmUnmask();
  pollSerial();
  watchdog();
  runTest();
  slewEsc();
  inaReport();

  uint32_t now = micros();
  if ((int32_t)(now - nextLogUs) >= 0) {
    nextLogUs += LOG_PERIOD_US;
    if ((int32_t)(now - nextLogUs) > (int32_t)LOG_PERIOD_US) nextLogUs = now + LOG_PERIOD_US;  // fell behind
    Serial.print(F("D,")); Serial.print(now);
    Serial.print(','); Serial.print(killed ? US_MIN : outUs);
    Serial.print(','); Serial.print(hxSeq);
    Serial.print(','); Serial.print(hxRaw);
    Serial.print(','); Serial.print(rpmNow());
    Serial.print(','); Serial.print(pulsesNow());
    rpmUnmask();
    Serial.print(','); Serial.print(analogRead(A0));
    Serial.print(','); Serial.print(analogRead(A1));
    int32_t vsh, vbus;
    bool ina = inaSample(&vsh, &vbus);
    rpmUnmask();
    Serial.print(',');
    if (ina) Serial.print(vsh);
    Serial.print(',');
    if (ina) Serial.print(vbus);
    Serial.println();
  }
}
