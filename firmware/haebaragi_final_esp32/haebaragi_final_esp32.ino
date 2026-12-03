/*
 * 해바라기 | ESP32-WROOM-32D | Arduino-ESP32 4.0.0 | Serial 115200
 * A 고정 P&O / B 추적 P&O / C 고정 Hybrid / D 추적 Hybrid (전원 투입 기본값)
 * S 현재 자세에서 41점 P–V 스윕 / X 현재 자세 유지·탐색 정지 / L LDR / ? 도움말
 *
 * PWM은 GPIO25 -> RC -> XL4015 FB 명령이다. pwm_cmd는 0..1 단위의 명령값이다.
 * X의 높은 듀티가 저출력 측이라는 가정과 AZ_DIR/EL_DIR은 실물에서 확인한다.
 * motor_moving은 마지막 서보 명령 후의 대기 상태이며 각도 피드백은 없다.
 * 각 후보의 eval_p_W는 안정화 뒤 유효한 새 PV 샘플들의 mean(V*I)이다.
 */
#include <Arduino.h>
#include <Wire.h>

namespace Config {
// 2026-12-03 실물 배선. 같은 0x40 주소의 두 센서는 서로 다른 버스에 있다.
constexpr int PIN_PV_SDA = 21, PIN_PV_SCL = 22;
constexpr int PIN_OUT_SDA = 16, PIN_OUT_SCL = 17;
constexpr int PIN_SERVO_SDA = 26, PIN_SERVO_SCL = 27;
constexpr uint8_t INA_PV_ADDR = 0x40, INA_OUT_ADDR = 0x40, INA_SERVO_ADDR = 0x44;
constexpr int PIN_LDR_TOP = 32, PIN_LDR_BOTTOM = 34;
constexpr int PIN_LDR_MOTOR = 35, PIN_LDR_OPPOSITE = 33;
constexpr int PIN_SERVO_AZ = 18, PIN_SERVO_EL = 19, PIN_CONVERTER_PWM = 25;
constexpr int SERVO_AZ_CH = 0, SERVO_EL_CH = 1, CONVERTER_CH = 8;
constexpr uint32_t SERVO_HZ = 50, CONVERTER_HZ = 10000;

constexpr int AZ_CENTER_US = 1500, EL_CENTER_US = 1500;
constexpr int AZ_MIN_US = 1475, AZ_MAX_US = 1525, EL_MIN_US = 1475, EL_MAX_US = 1525;
constexpr int AZ_DIR = +1, EL_DIR = +1, TRACK_STEP_US = 5;
constexpr uint32_t TRACK_DECIDE_MS = 350, TRACK_POST_MOVE_GUARD_MS = 500;
constexpr int LDR_DEADBAND_START = 70, LDR_DEADBAND_STOP = 35;
constexpr float LDR_FILTER_ALPHA = 0.30f;

constexpr float PWM_CMD_MIN = 0.05f, PWM_CMD_MAX = 0.95f, PWM_CMD_START = 0.90f;
constexpr float PWM_CMD_STOP = PWM_CMD_MAX;  // FB polarity assumption; X is not a disconnect.
constexpr float OUT_I_MAX = 0.805f;
constexpr uint32_t SENSOR_FAST_MS = 20, SENSOR_SERVO_MS = 100, LDR_SAMPLE_MS = 50, CSV_LOG_MS = 100;
constexpr uint32_t MPPT_SETTLE_MS = 300, MPPT_AVG_MS = 120;
constexpr float PO_STEP = 0.02f, PO_FINE_STEP = 0.01f;
constexpr int PSO_PARTICLES = 5, PSO_ITERATIONS = 8;
constexpr float PSO_W = 0.40f, PSO_C1 = 1.20f, PSO_C2 = 1.60f, PSO_SPREAD = 0.03f;
constexpr unsigned long PSO_SEED = 22601;   // same swarm sequence for repeated A–D experiments
constexpr float RESEARCH_DROP_RATIO = 0.20f, RESEARCH_MIN_REF_W = 0.30f;
constexpr float RESEARCH_REF_DECAY = 0.998f; // per valid fine P&O evaluation
constexpr int RESEARCH_CONFIRM_EVALS = 3, SWEEP_POINTS = 41;
constexpr uint32_t RESEARCH_COOLDOWN_MS = 8000;
static_assert(PWM_CMD_MIN >= 0 && PWM_CMD_MIN < PWM_CMD_MAX && PWM_CMD_MAX < 1, "PWM search bounds");
static_assert(PWM_CMD_START >= PWM_CMD_MIN && PWM_CMD_START <= PWM_CMD_MAX, "P&O starting duty");
static_assert(SWEEP_POINTS >= 2 && MPPT_AVG_MS >= 5 * SENSOR_FAST_MS, "Sampling window");
}  // namespace Config
namespace HW {
using namespace Config;

struct Reading {
  float v = NAN;
  float i = NAN;
  float p = NAN;
  uint32_t at = 0;
  bool ok = false;
};

Reading pv, out, servo;
int azUs = 0, elUs = 0;                 // last accepted command per axis; 0 = never written
uint32_t seq = 0;
float ldr[4] = {NAN, NAN, NAN, NAN};   // top, bottom, motor side, opposite side
constexpr uint8_t ldrPins[] = {PIN_LDR_TOP, PIN_LDR_BOTTOM, PIN_LDR_MOTOR, PIN_LDR_OPPOSITE};
constexpr uint32_t I2C_HZ = 100000;
constexpr uint16_t I2C_TIMEOUT_MS = 5;
constexpr uint8_t SERVO_BITS = 16, CONVERTER_BITS = 12;
bool pvBusStarted = false;
bool pvConfigured = false, outConfigured = false, servoConfigured = false;
int secondarySda = -1;                 // -1 = off, -2 = teardown must be retried

bool startPvBus() {
  if (!pvBusStarted) {
    pvBusStarted = Wire.begin(PIN_PV_SDA, PIN_PV_SCL, I2C_HZ);
  }
  return pvBusStarted;
}

bool selectSecondary(int sda, int scl) {
  if (secondarySda == sda) return true;
  if (secondarySda != -1 && !Wire1.end()) {
    secondarySda = -2;
    return false;
  }
  secondarySda = -1;
  if (!Wire1.begin(sda, scl, I2C_HZ)) return false;
  secondarySda = sda;
  return true;
}

bool readRegister(TwoWire &bus, uint8_t addr, uint8_t reg, uint16_t &word) {
  bus.beginTransmission(addr);
  bus.write(reg);
  if (bus.endTransmission(false) != 0 || bus.requestFrom(addr, size_t(2)) != 2) return false;
  const int high = bus.read();
  const int low = bus.read();
  if (high < 0 || low < 0) return false;
  word = uint16_t((high << 8) | low);
  return true;
}

bool startConversions(TwoWire &bus, uint8_t addr) {
  // INA226 register 00h = 4127h: one average, 1.1 ms per channel,
  // continuous shunt and bus conversions. Remapping Wire1 does not reset the sensor.
  bus.beginTransmission(addr);
  bus.write(uint8_t(0x00));
  bus.write(uint8_t(0x41));
  bus.write(uint8_t(0x27));
  return bus.endTransmission() == 0;
}

void sampleIna(TwoWire &bus, uint8_t addr, bool busReady, bool &configured, Reading &result) {
  result = Reading{};
  if (busReady && !configured) {
    configured = startConversions(bus, addr);
  } else if (busReady) {
    uint16_t status, busRaw, shuntRaw;
    // Reading 06h clears CVRF (bit 3). Do not reuse a previous ADC result.
    if (!readRegister(bus, addr, 0x06, status)) {
      configured = false;
    } else if (status & 0x08) {
      if (!readRegister(bus, addr, 0x02, busRaw) || !readRegister(bus, addr, 0x01, shuntRaw)) {
        configured = false;
      } else {
        const int32_t signedShunt = (shuntRaw & 0x8000) ? int32_t(shuntRaw) - 65536 : int32_t(shuntRaw);
        result.v = busRaw * 0.00125f;
        result.i = signedShunt * (2.5e-6f / 0.100f);  // signed shunt voltage / R100
        result.p = result.v * result.i;
        result.ok = busRaw <= 28800 && shuntRaw != 0x7fff && shuntRaw != 0x8000;
      }
    }
  }
  result.at = millis();
}

void sampleFast() {
  sampleIna(Wire, INA_PV_ADDR, startPvBus(), pvConfigured, pv);
  sampleIna(Wire1, INA_OUT_ADDR, selectSecondary(PIN_OUT_SDA, PIN_OUT_SCL), outConfigured, out);
  ++seq;
}

void sampleServo() {
  sampleIna(Wire1, INA_SERVO_ADDR, selectSecondary(PIN_SERVO_SDA, PIN_SERVO_SCL), servoConfigured, servo);
}

bool pairValid(uint32_t now) {
  constexpr uint32_t maxAge = 2 * SENSOR_FAST_MS;
  return pv.ok && out.ok && now - pv.at <= maxAge && now - out.at <= maxAge
      && pv.i >= 0.0f && fabsf(out.i) <= OUT_I_MAX;
}

void sampleLdr() {
  for (unsigned n = 0; n < 4; ++n) {
    const float adc = analogRead(ldrPins[n]);
    ldr[n] = isnan(ldr[n]) ? adc : ldr[n] + LDR_FILTER_ALPHA * (adc - ldr[n]);
  }
}

uint32_t servoTicks(int pulseUs) {
  const uint64_t scaled = uint64_t(pulseUs) * SERVO_HZ * (1UL << SERVO_BITS);
  return uint32_t((scaled + 500000) / 1000000);
}

bool writeServos(int azTarget, int elTarget) {
  if (azTarget < AZ_MIN_US || azTarget > AZ_MAX_US || elTarget < EL_MIN_US || elTarget > EL_MAX_US) return false;
  const bool azOk = ledcWrite(PIN_SERVO_AZ, servoTicks(azTarget));
  if (azOk) azUs = azTarget;
  const bool elOk = ledcWrite(PIN_SERVO_EL, servoTicks(elTarget));
  if (elOk) elUs = elTarget;
  return azOk && elOk;
}

bool writePwm(float normalized) {
  if (!(normalized >= 0.0f && normalized <= 1.0f)) return false;
  const uint32_t ticks = uint32_t(lroundf(normalized * (1UL << CONVERTER_BITS)));
  return ledcWrite(PIN_CONVERTER_PWM, ticks);
}

bool begin() {
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  Wire1.setTimeOut(I2C_TIMEOUT_MS);
  analogReadResolution(12);
  const bool az = ledcAttachChannel(PIN_SERVO_AZ, SERVO_HZ, SERVO_BITS, SERVO_AZ_CH);
  const bool el = ledcAttachChannel(PIN_SERVO_EL, SERVO_HZ, SERVO_BITS, SERVO_EL_CH);
  const bool pwm = ledcAttachChannel(PIN_CONVERTER_PWM, CONVERTER_HZ, CONVERTER_BITS, CONVERTER_CH);
  const bool centered = az && el && writeServos(AZ_CENTER_US, EL_CENTER_US);
  return pwm && centered;
}
}  // namespace HW
// One physical PWM command per evaluation. The acquisition service increments
// seq for every paired read, including failures, and timestamps both channels.
namespace Eval {
struct Result {
  bool valid;
  float v, i, p;
};

Result result{false, NAN, NAN, NAN};
// Snapshot the paired acquisition for a completed sweep row. Later bus activity
// cannot change the recorded point or the best-duty selection.
HW::Reading pointPv, pointOut;
uint32_t pointSequence = 0;
bool running = false;
uint32_t appliedAt = 0;
uint32_t seenSequence = 0;
uint32_t lastOffset = 0;
uint16_t count = 0;
float sumV = 0, sumI = 0, sumP = 0;
bool sawBoundarySample = false;
bool windowOK = true;

constexpr uint32_t END_MS = Config::MPPT_SETTLE_MS + Config::MPPT_AVG_MS;
// Allow one missed scheduling slot and modest I2C jitter. The same bound
// covers both ends of the averaging window as well as interior sample gaps.
constexpr uint32_t MAX_GAP_MS = 2 * Config::SENSOR_FAST_MS + Config::SENSOR_FAST_MS / 4;

void cancel() {
  running = false;
  result = {false, NAN, NAN, NAN};
}

void begin(uint32_t now) {
  cancel();
  appliedAt = now;
  seenSequence = HW::seq;
  pointPv = pointOut = HW::Reading{};
  pointSequence = HW::seq;
  lastOffset = 0;
  count = 0;
  sumV = sumI = sumP = 0;
  sawBoundarySample = false;
  windowOK = true;
  running = true;
}

bool active() {
  return running;
}

bool averaging(uint32_t now) {
  const uint32_t elapsed = now - appliedAt;
  return running && elapsed >= Config::MPPT_SETTLE_MS && elapsed <= END_MS;
}

void observe(uint32_t now) {
  if (HW::seq == seenSequence) return;
  const uint32_t advanced = HW::seq - seenSequence;
  seenSequence = HW::seq;
  const uint32_t pvAge = HW::pv.at - appliedAt;
  if (pvAge < Config::MPPT_SETTLE_MS || pvAge > END_MS) return;
  const uint32_t outAge = HW::out.at - appliedAt;
  if (outAge < Config::MPPT_SETTLE_MS || outAge > END_MS) return;

  pointPv = HW::pv;
  pointOut = HW::out;
  pointSequence = HW::seq;
  if (!HW::pairValid(now) || advanced > 1) windowOK = false;
  // A conversion already underway when settling ended may finish just
  // afterwards. Start accumulating with the next fresh conversion.
  if (!sawBoundarySample) {
    sawBoundarySample = true;
    return;
  }
  if (!windowOK) return;

  const uint32_t offset = pvAge - Config::MPPT_SETTLE_MS;
  if (offset - lastOffset > MAX_GAP_MS) windowOK = false;
  lastOffset = offset;
  ++count;
  sumV += HW::pv.v;
  sumI += HW::pv.i;
  sumP += HW::pv.p;  // Mean of each V*I pair, not product of the means.
}

bool tick(uint32_t now) {
  if (!running) return false;
  observe(now);
  if (now - appliedAt < END_MS) return false;

  if (windowOK && count >= 3 && Config::MPPT_AVG_MS - lastOffset <= MAX_GAP_MS) {
    result = {true, sumV / count, sumI / count, sumP / count};
  }
  running = false;
  return true;
}
} // namespace Eval
namespace Swarm {
struct Particle {
  float duty;
  float velocity;
  float bestDuty;
  float bestWatts;
  bool hasBest;
};

static_assert(Config::PSO_PARTICLES >= 2, "PSO needs at least two particles");
static_assert(Config::PSO_ITERATIONS >= 1, "PSO needs at least one iteration");
Particle particles[Config::PSO_PARTICLES];
int roundNumber;
int index;
bool finished;
bool foundBest;
float globalDuty;
float globalWatts;

float unitRandom() {
  return random(1000000L) / 1000000.0f;
}

void reset() {
  const float span = Config::PWM_CMD_MAX - Config::PWM_CMD_MIN;
  for (int i = 0; i < Config::PSO_PARTICLES; ++i) {
    const float fraction = static_cast<float>(i) / (Config::PSO_PARTICLES - 1);
    const float duty = (i == Config::PSO_PARTICLES - 1)
                       ? Config::PWM_CMD_MAX : Config::PWM_CMD_MIN + fraction * span;
    particles[i] = {duty, 0.0f, duty, 0.0f, false};
  }
  roundNumber = 1;
  index = 0;
  finished = false;
  foundBest = false;
  globalDuty = NAN;
  globalWatts = NAN;
}

float candidate() { return particles[index].duty; }
int iteration() { return roundNumber; }
int particle() { return index + 1; }
bool hasBest() { return foundBest; }
float bestDuty() { return globalDuty; }

float spread() {
  float low = particles[0].duty;
  float high = low;
  for (const Particle &p : particles) {
    if (p.duty < low) low = p.duty;
    if (p.duty > high) high = p.duty;
  }
  return high - low;
}

void advanceRound() {
  const float span = Config::PWM_CMD_MAX - Config::PWM_CMD_MIN;
  for (int i = 0; i < Config::PSO_PARTICLES; ++i) {
    Particle &p = particles[i];
    if (!foundBest) {
      // No valid fitness yet. Try a new point in each duty band.
      const float fraction = (i + unitRandom()) / Config::PSO_PARTICLES;
      p.duty = Config::PWM_CMD_MIN + fraction * span;
      p.velocity = 0.0f;
      continue;
    }

    const float personal = p.hasBest ? Config::PSO_C1 * unitRandom() * (p.bestDuty - p.duty) : 0.0f;
    const float social = Config::PSO_C2 * unitRandom() * (globalDuty - p.duty);
    const float speed = Config::PSO_W * p.velocity + personal + social;
    const float next = p.duty + constrain(speed, -span, span);
    const float bounded = constrain(next, Config::PWM_CMD_MIN, Config::PWM_CMD_MAX);
    p.velocity = bounded - p.duty;
    p.duty = bounded;
  }
}

// Call once per fully evaluated duty. An invalid reading has no fitness.
bool submit(bool valid, float watts) {
  if (finished) return true;
  Particle &p = particles[index];
  if (valid && isfinite(watts)) {
    if (!p.hasBest || watts > p.bestWatts) {
      p.hasBest = true;
      p.bestWatts = watts;
      p.bestDuty = p.duty;
    }
    if (!foundBest || watts > globalWatts) {
      foundBest = true;
      globalWatts = watts;
      globalDuty = p.duty;
    }
  }

  if (index + 1 < Config::PSO_PARTICLES) {
    ++index;
    return false;
  }
  // Check the spread of positions that have actually been evaluated.
  if (roundNumber >= Config::PSO_ITERATIONS || (foundBest && spread() <= Config::PSO_SPREAD)) {
    finished = true;
    return true;
  }
  advanceRound();
  ++roundNumber;
  index = 0;
  return false;
}
}  // namespace Swarm
namespace App {
using namespace Config;
enum class Stage { Idle, PoBase, PoStep, SwarmScan, BestBase, SweepPoint, SweepReport,
                   SweepBest, SweepDone, Fault };
Stage stage = Stage::Idle;
char mode = 'X';
bool actuatorsReady = false;
float duty = NAN;                    // last successfully written command
float nextDuty = PWM_CMD_START;
using HW::azUs;
using HW::elUs;
bool rawMatchesCommand = false;
uint32_t commandAt = 0;
int azMotion = 0, elMotion = 0;
bool guard = false, trackerTurn = false;
uint32_t movedAt = 0, decidedAt = 0;
int poDirection = -1;
float previousW = NAN, previousDuty = NAN;
float referenceW = NAN;
int dropCount = 0;
uint32_t hybridLockAt = 0;
int sweepIndex = 0;
float sweepBestDuty = NAN, sweepBestW = NAN;
uint32_t fastAt, servoAt, ldrAt, csvAt;

bool tracks() { return mode == 'B' || mode == 'D'; }
bool hybrid() { return mode == 'C' || mode == 'D'; }

bool periodic(uint32_t now, uint32_t &last, uint32_t period) {
  const uint32_t elapsed = now - last;
  if (elapsed < period) return false;
  last += elapsed - elapsed % period;  // skip missed slots, never replay a sensor sample
  return true;
}

bool inMoveGuard(uint32_t now) {
  if (guard && now - movedAt >= TRACK_POST_MOVE_GUARD_MS) guard = false;
  return guard;
}

const char *modeName() {
  switch (mode) {
    case 'A': return "A_FIXED_PO";
    case 'B': return "B_TRACK_PO";
    case 'C': return "C_FIXED_HYBRID";
    case 'D': return "D_TRACK_HYBRID";
    case 'S': return "SWEEP";
    default:  return "STOP";
  }
}

const char *stateName(uint32_t now) {
  const bool avg = Eval::averaging(now);
  if (stage == Stage::Fault) return "FAULT";
  if (stage == Stage::Idle) return "STOP";
  if (inMoveGuard(now)) return "SERVO_GUARD";
  switch (stage) {
    case Stage::PoBase: return avg ? "PO_BASE_AVG" : "PO_BASE_SETTLE";
    case Stage::PoStep: return avg ? "PO_STEP_AVG" : "PO_STEP_SETTLE";
    case Stage::SwarmScan: return avg ? "PSO_AVG" : "PSO_SETTLE";
    case Stage::BestBase: return avg ? "GBEST_AVG" : "GBEST_SETTLE";
    case Stage::SweepPoint: return avg ? "SWEEP_AVG" : "SWEEP_SETTLE";
    case Stage::SweepReport: return "SWEEP_POINT";
    case Stage::SweepBest: return avg ? "SWEEP_BEST_AVG" : "SWEEP_BEST_SETTLE";
    case Stage::SweepDone: return "SWEEP_DONE";
    default: return "STOP";
  }
}

void header() {
  Serial.println("t_ms,sample_seq,mode,state,pwm_cmd,pv_v_V,pv_i_A,pv_p_W,out_v_V,out_i_A,out_p_W,"
                 "servo_v_V,servo_i_A,servo_p_W,az_us,el_us,tracking,motor_moving,ldr_top,ldr_bottom,"
                 "ldr_motor,ldr_opposite,pso_iter,pso_particle,data_valid,sweep_point_done,eval_v_V,eval_i_A,eval_p_W");
}

void help() {
  Serial.println("# A=fixed P&O, B=tracking P&O, C=fixed hybrid, D=tracking hybrid (boot)");
  Serial.println("# S=41-point sweep at current pose, X=hold pose and low-output command, L=LDR, ?=help");
}

bool setDuty(float value) {
  const bool ok = HW::writePwm(value);
  duty = ok ? value : NAN;
  commandAt = millis();
  rawMatchesCommand = false;
  return ok;
}

void fault(const char *reason) {
  Eval::cancel();
  trackerTurn = false;
  mode = 'X';
  stage = Stage::Fault;
  const bool parked = setDuty(PWM_CMD_STOP);
  Serial.printf("# fault,%s,stop_pwm_written=%d\n", reason, int(parked));
}

void resetReference() {
  referenceW = NAN;
  dropCount = 0;
}

void startSwarm() {
  randomSeed(PSO_SEED);
  Swarm::reset();
  stage = Stage::SwarmScan;
  nextDuty = Swarm::candidate();
  trackerTurn = false;
  resetReference();
  Serial.printf("# pso_start,seed=%lu\n", PSO_SEED);
}

float sweepDuty(int index) {
  if (index == SWEEP_POINTS - 1) return PWM_CMD_MAX;
  return PWM_CMD_MIN + (PWM_CMD_MAX - PWM_CMD_MIN) * index / (SWEEP_POINTS - 1);
}

void selectMode(char selected) {
  Eval::cancel();
  trackerTurn = false;
  azMotion = elMotion = 0;
  previousW = previousDuty = NAN;
  poDirection = -1;
  resetReference();
  mode = selected;
  if (!actuatorsReady) { fault("PWM_INIT"); return; }
  if (mode == 'X') {
    stage = Stage::Idle;
    if (!setDuty(PWM_CMD_STOP)) fault("STOP_PWM");
  } else if (mode == 'S') {
    sweepIndex = 0;
    sweepBestDuty = sweepBestW = NAN;
    nextDuty = sweepDuty(0);
    stage = Stage::SweepPoint;
  } else if (hybrid()) {
    startSwarm();
  } else {
    nextDuty = PWM_CMD_START;
    stage = Stage::PoBase;
  }
  Serial.printf("# mode,%s,az_us=%d,el_us=%d\n", modeName(), azUs, elUs);
  if (selected != 'X') header();  // also supports starting a capture after boot
}

int axisPulse(float error, int &motion, int pulse, int axisSign, int low, int high) {
  const int sign = error > 0 ? 1 : -1;
  const float magnitude = fabsf(error);
  if (magnitude <= LDR_DEADBAND_STOP || motion != sign) motion = 0;
  if (magnitude >= LDR_DEADBAND_START) motion = sign;
  return constrain(pulse + motion * axisSign * TRACK_STEP_US, low, high);
}

void serviceTracker(uint32_t now) {
  if (!trackerTurn) return;
  trackerTurn = false;  // at most one correction between consecutive perturbations
  if (!tracks() || Eval::active() || inMoveGuard(now) || now - decidedAt < TRACK_DECIDE_MS) return;
  decidedAt = now;
  const int az = axisPulse(HW::ldr[2] - HW::ldr[3], azMotion, azUs, AZ_DIR, AZ_MIN_US, AZ_MAX_US);
  const int el = axisPulse(HW::ldr[0] - HW::ldr[1], elMotion, elUs, EL_DIR, EL_MIN_US, EL_MAX_US);
  if (az == azUs && el == elUs) return;
  const bool movedBoth = HW::writeServos(az, el);
  movedAt = millis();
  guard = true;
  rawMatchesCommand = false;
  commandAt = movedAt;
  if (!movedBoth) { fault("SERVO_PWM"); return; }
  // Re-measure this duty at the new pose before perturbing or detecting shade.
  nextDuty = duty;
  stage = Stage::PoBase;
  previousW = previousDuty = NAN;
  resetReference();
}

float perturb(float from) {
  const float step = hybrid() ? PO_FINE_STEP : PO_STEP;
  if (from <= PWM_CMD_MIN) poDirection = 1;
  if (from >= PWM_CMD_MAX) poDirection = -1;
  return constrain(from + poDirection * step, PWM_CMD_MIN, PWM_CMD_MAX);
}

bool shadeDetected(float watts, uint32_t now) {
  if (!isfinite(referenceW)) referenceW = watts;
  const bool low = referenceW >= RESEARCH_MIN_REF_W && watts <= referenceW * (1.0f - RESEARCH_DROP_RATIO);
  if (now - hybridLockAt >= RESEARCH_COOLDOWN_MS && low) ++dropCount;
  else dropCount = 0;
  // Slow decay follows gradual irradiance drift. The reference can rise immediately.
  referenceW = fmaxf(watts, referenceW * RESEARCH_REF_DECAY);
  return dropCount >= RESEARCH_CONFIRM_EVALS;
}

void finishPo(bool valid, float watts, uint32_t now) {
  if (!valid) {
    dropCount = 0;
    if (isfinite(previousDuty)) {
      poDirection = -poDirection;
      nextDuty = previousDuty;  // return to a measured point and acquire a fresh baseline
      previousDuty = previousW = NAN;
    } else {
      // An invalid starting point must not trap P&O at the same duty forever.
      nextDuty = perturb(duty);
    }
    stage = Stage::PoBase;
    return;
  }
  const bool compared = stage == Stage::PoStep && isfinite(previousW);
  if (compared && watts < previousW) poDirection = -poDirection;
  if (hybrid() && shadeDetected(watts, now)) {
    Serial.println("# pso_restart,sustained_power_drop");
    startSwarm();
    return;
  }
  previousDuty = duty;
  previousW = watts;
  nextDuty = perturb(duty);
  stage = Stage::PoStep;
  trackerTurn = compared && tracks();
}

void finishEvaluation(uint32_t now) {
  const Eval::Result &r = Eval::result;
  if (stage == Stage::SweepPoint) {
    // Hold this duty until the next CSV tick publishes the measured point exactly once.
    stage = Stage::SweepReport;
    return;
  }
  const char *operation = "PO_STEP";
  if (stage == Stage::SwarmScan) operation = "PSO";
  else if (stage == Stage::BestBase) operation = "GBEST";
  else if (stage == Stage::PoBase) operation = "PO_BASE";
  else if (stage == Stage::SweepBest) operation = "SWEEP_BEST";
  Serial.printf("# eval,%lu,%s,%s,duty=%.5f,valid=%d,v=%.5f,i=%.6f,p=%.6f\n",
                (unsigned long)now, modeName(), operation, duty, int(r.valid), r.v, r.i, r.p);
  switch (stage) {
    case Stage::SwarmScan:
      if (!Swarm::submit(r.valid, r.p)) nextDuty = Swarm::candidate();
      else if (Swarm::hasBest()) { nextDuty = Swarm::bestDuty(); stage = Stage::BestBase; }
      else fault("NO_VALID_PSO_POINT");
      break;
    case Stage::BestBase:
      // gbest was actually written and evaluated again at the locked pose.
      if (!r.valid) { fault("INVALID_GBEST_RECHECK"); break; }
      hybridLockAt = now;
      previousDuty = duty;
      previousW = referenceW = r.p;
      poDirection = -1;
      nextDuty = perturb(duty);
      stage = Stage::PoStep;
      break;
    case Stage::PoBase:
    case Stage::PoStep:
      finishPo(r.valid, r.p, now);
      break;
    case Stage::SweepBest:
      if (!r.valid) { fault("INVALID_SWEEP_BEST_RECHECK"); break; }
      Serial.printf("# sweep_best,cmd=%.5f,scan_w=%.6f,recheck_w=%.6f\n", duty, sweepBestW, r.p);
      stage = Stage::SweepDone;
      break;
    default: break;
  }
}

void startCandidate(uint32_t now) {
  if (Eval::active() || inMoveGuard(now)) return;
  if (stage == Stage::Idle || stage == Stage::Fault || stage == Stage::SweepReport || stage == Stage::SweepDone) return;
  if (!setDuty(nextDuty)) { fault("CONVERTER_PWM"); return; }
  Eval::begin(millis());  // timestamp after the successful physical write
}

void logRow(uint32_t now) {
  const bool point = stage == Stage::SweepReport;
  const bool valid = point ? Eval::result.valid : (rawMatchesCommand && HW::pairValid(now));
  const HW::Reading unknown;
  const HW::Reading &pv = point ? Eval::pointPv : (rawMatchesCommand ? HW::pv : unknown);
  const HW::Reading &out = point ? Eval::pointOut : (rawMatchesCommand ? HW::out : unknown);
  const bool scanning = stage == Stage::SwarmScan;
  const bool servoFresh = HW::servo.ok && now - HW::servo.at <= 2 * SENSOR_SERVO_MS;
  const Eval::Result &r = Eval::result;
  // Ordinary rows show live data. On a marked row eval_* refers to this same pwm_cmd.
  Serial.printf("%lu,%lu,%s,%s,%.5f,%.5f,%.6f,%.6f,%.5f,%.6f,%.6f,"
                "%.5f,%.6f,%.6f,%d,%d,%d,%d,%.0f,%.0f,%.0f,%.0f,%d,%d,%d,%d,%.5f,%.6f,%.6f\n",
                (unsigned long)now, (unsigned long)(point ? Eval::pointSequence : HW::seq), modeName(), stateName(now), duty,
                pv.v, pv.i, pv.p, out.v, out.i, out.p,
                servoFresh ? HW::servo.v : NAN, servoFresh ? HW::servo.i : NAN, servoFresh ? HW::servo.p : NAN,
                azUs, elUs, int(tracks()), int(inMoveGuard(now)),
                HW::ldr[0], HW::ldr[1], HW::ldr[2], HW::ldr[3],
                scanning ? Swarm::iteration() : 0, scanning ? Swarm::particle() : 0,
                int(valid), int(point), point && valid ? r.v : NAN, point && valid ? r.i : NAN,
                point && valid ? r.p : NAN);
  if (!point) return;
  if (valid && (!isfinite(sweepBestW) || r.p > sweepBestW)) {
    sweepBestW = r.p;
    sweepBestDuty = duty;
  }
  if (++sweepIndex < SWEEP_POINTS) {
    nextDuty = sweepDuty(sweepIndex);
    stage = Stage::SweepPoint;
  } else if (isfinite(sweepBestDuty)) {
    nextDuty = sweepBestDuty;
    stage = Stage::SweepBest;
  } else fault("NO_VALID_SWEEP_POINT");
}

void serialCommands() {
  // Bound one pass even if a host continuously streams characters.
  for (int n = 0; n < 32 && Serial.available(); ++n) {
    const int ch = toupper(Serial.read());
    switch (ch) {
      case 'A': case 'B': case 'C': case 'D': case 'S': case 'X':
        // Preserve a completed sweep point even if the operator switches early.
        if (stage == Stage::SweepReport) { csvAt = millis(); logRow(csvAt); }
        selectMode(char(ch));
        break;
      case 'L':
        Serial.printf("# LDR,top=%.1f,bottom=%.1f,motor=%.1f,opposite=%.1f,az_error=%.1f,el_error=%.1f\n",
                      HW::ldr[0], HW::ldr[1], HW::ldr[2], HW::ldr[3],
                      HW::ldr[2] - HW::ldr[3], HW::ldr[0] - HW::ldr[1]);
        break;
      case '?': help(); break;
      default: break;  // includes CR/LF
    }
  }
}

void begin() {
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  actuatorsReady = HW::begin();
  const uint32_t now = millis();
  fastAt = now - SENSOR_FAST_MS;
  servoAt = now - SENSOR_SERVO_MS;
  ldrAt = now - LDR_SAMPLE_MS;
  csvAt = now;
  decidedAt = movedAt = now;
  guard = actuatorsReady;  // centering the servos is also a movement command
  if (!actuatorsReady || !setDuty(PWM_CMD_STOP)) { header(); fault("BOOT_PWM"); return; }
  selectMode('D');
}

void run() {
  serialCommands();
  if (periodic(millis(), fastAt, SENSOR_FAST_MS)) {
    HW::sampleFast();
    // 5 ms allows a full new shunt + bus conversion (1.1 ms each) even
    // when a conversion cycle was already underway at the command edge.
    rawMatchesCommand = isfinite(duty) && HW::pv.at - commandAt >= 5;
  }
  if (periodic(millis(), servoAt, SENSOR_SERVO_MS)) HW::sampleServo();
  if (periodic(millis(), ldrAt, LDR_SAMPLE_MS)) HW::sampleLdr();
  uint32_t now = millis();
  if (Eval::tick(now)) finishEvaluation(now);
  serviceTracker(millis());
  startCandidate(millis());
  now = millis();
  if (periodic(now, csvAt, CSV_LOG_MS)) logRow(now);
}
}  // namespace App

void setup() { App::begin(); }
void loop() { App::run(); }
