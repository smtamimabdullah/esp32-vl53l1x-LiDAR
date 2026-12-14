// Host-side tests for the hardware independent modules.
//   g++ -std=c++17 -Wall -Wextra -Isrc test/host/host_tests.cpp src/core/*.cpp src/control/*.cpp,
//       src/scan/*.cpp src/io/CloudExporter.cpp src/io/PointFrame.cpp -o host_tests && ./host_tests
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <thread>

#include "config.h"
#include "control/MotorControl.h"
#include "core/AttitudeFilter.h"
#include "core/Geometry.h"
#include "core/PointCloud.h"
#include "core/RotorTracker.h"
#include "core/SpscRing.h"
#include "io/CloudExporter.h"
#include "io/CommandParser.h"
#include "io/PointFrame.h"
#include "io/TextStream.h"
#include "scan/ElevationScanner.h"
#include "scan/ScanEngine.h"

using namespace lidar;

static int g_fail = 0;
#define CHECK(c, ...)                                   \
  do {                                                  \
    if (!(c)) {                                         \
      g_fail++;                                         \
      printf("  FAIL %s:%d  %s  ", __FILE__, __LINE__, #c); \
      printf(__VA_ARGS__);                              \
      printf("\n");                                     \
    }                                                   \
  } while (0)

// ---- simulated elevation mechanism ---------------------------------------------------------
struct SimActuator : IElevationActuator {
  float cur[2] = {0, 0}, tgt[2] = {0, 0};
  int64_t last = 0;
  float slew = 240.f;
  void setElevation(int a, float d) override { tgt[a] = d; }
  void update(int64_t now) override {
    const float step = slew * (float)(now - last) * 1e-6f;
    last = now;
    for (int i = 0; i < 2; ++i) {
      const float e = tgt[i] - cur[i];
      cur[i] += fabsf(e) <= step ? e : (e > 0 ? step : -step);
    }
  }
  bool atTarget() const override { return cur[0] == tgt[0] && cur[1] == tgt[1]; }
  float elevation(int a) const override { return cur[a]; }
};

// ---- test 1: rotor tracker -----------------------------------------------------------------
static void testRotor1() {
  printf("[rotor tracker, ONE magnet]\n");
  RotorParams rp;
  rp.pulsesPerRev = 1;
  rp.lockIntervals = 2;
  RotorTracker t(rp);
  const int64_t rev = 600000;  // 100 RPM: one pulse per revolution
  int64_t tp = 1000000;
  int gainedAt = -1;
  for (int i = 0; i < 8; ++i, tp += rev) {
    PulseResult r = t.onRawPulse(tp);
    if (r.lockGained && gainedAt < 0) gainedAt = i;
  }
  CHECK(gainedAt == 2, "lock after 3 pulses (got index %d)", gainedAt);
  CHECK(fabsf(t.rpmInstant() - 100.f) < 0.01f, "rpm %f", t.rpmInstant());
  CHECK(t.revolutions() == 8, "revs %u", t.revolutions());
  RotorAngle a = t.angleAt(tp - rev + rev / 4);
  CHECK(a.valid && fabsf(a.phaseDeg - 90.f) < 1.0f, "quarter turn = 90 deg, got %f", a.phaseDeg);
  a = t.angleAt(tp - rev + rev * 3 / 4);
  CHECK(a.valid && fabsf(a.phaseDeg - 270.f) < 1.0f, "three quarter turn = 270 deg, got %f", a.phaseDeg);
  CHECK(fabsf(a.omegaDps - 600.f) < 1.0f, "omega %f", a.omegaDps);
  // bounce 40 ms after a pulse is rejected, a missed pulse is re-inserted
  PulseResult rb = t.onRawPulse(tp - rev + 40000);
  CHECK(rb.rejected, "bounce rejected");
  const uint32_t before = t.slotCount();
  PulseResult rm = t.onRawPulse(tp + rev);  // the pulse at tp never came
  CHECK(rm.accepted && rm.nEvents == 2 && rm.events[0].synthetic, "missed pulse re-inserted n=%d", rm.nEvents);
  CHECK(t.slotCount() == before + 2, "slot continuity");
  CHECK(fabsf(t.rpmInstant() - 100.f) < 0.5f, "rpm after miss %f", t.rpmInstant());
}

static void testExactAzimuth() {
  printf("[exact vs causal azimuth, speed changing 5%%/rev]\n");
  RotorParams rp; rp.pulsesPerRev = 1; rp.lockIntervals = 2;
  RotorTracker t(rp);
  int64_t tp = 1000000, rev = 600000;
  int64_t pulses[12];
  for (int i = 0; i < 12; ++i) { pulses[i] = tp; tp += rev; rev = (int64_t)(rev * (i % 2 ? 0.95 : 1.05)); }
  for (int i = 0; i < 9; ++i) t.onRawPulse(pulses[i]);
  // sample in the middle of interval 8 (pulses[8]..pulses[9]); true angle is linear in time
  const int64_t ts = pulses[8] + (pulses[9] - pulses[8]) * 3 / 10;
  const float truth = 360.f * 0.3f;
  const float causal = t.angleAt(ts).phaseDeg;
  t.onRawPulse(pulses[9]);
  CHECK(t.newestPulseUs() == pulses[9], "newestPulseUs");
  const float exact = t.angleAt(ts).phaseDeg;
  CHECK(fabsf(exact - truth) < 0.5f, "exact %f vs %f", exact, truth);
  CHECK(fabsf(causal - truth) > fabsf(exact - truth), "causal err %f > exact err %f", fabsf(causal - truth), fabsf(exact - truth));
}

static void testRotor() {
  printf("[rotor tracker, two magnets]\n");
  RotorParams rp2;
  rp2.pulsesPerRev = 2;
  RotorTracker t(rp2);
  const int64_t half = 300000;  // 100 RPM
  int64_t tp = 1000000;
  bool gained = false;
  for (int i = 0; i < 6; ++i, tp += half) {
    PulseResult r = t.onRawPulse(tp);
    gained |= r.lockGained;
  }
  CHECK(gained && t.locked(), "lock");
  CHECK(fabsf(t.rpmInstant() - 100.f) < 0.01f, "rpm %f", t.rpmInstant());
  CHECK(t.revolutions() == 3, "revs %u", t.revolutions());

  // contact bounce 20 ms after a pulse is rejected
  PulseResult rb = t.onRawPulse(tp - half + 20000);
  CHECK(rb.rejected, "bounce rejected");
  // missed pulse: skip one, next arrives after 2 intervals -> one synthetic slot inserted
  const uint32_t slotsBefore = t.slotCount();
  // the pulse at 'tp' never arrives; the next one comes one interval later
  PulseResult rm = t.onRawPulse(tp + half);
  CHECK(rm.accepted && rm.nEvents == 2 && rm.events[0].synthetic, "missed pulse re-inserted n=%d", rm.nEvents);
  CHECK(t.slotCount() == slotsBefore + 2, "parity continuity");
  CHECK(fabsf(t.rpmInstant() - 100.f) < 0.5f, "rpm after miss %f", t.rpmInstant());
  tp += half;

  // phase interpolation: halfway between two pulses is 90 deg
  RotorAngle a = t.angleAt(tp + half / 2);
  CHECK(a.valid && fabsf(a.phaseDeg - 90.f) < 1.0f, "phase %f", a.phaseDeg);
  // lock lost after 3 expected intervals of silence
  CHECK(!t.update(tp + 2 * half), "still locked");
  CHECK(t.update(tp + 4 * half) && !t.locked(), "lock lost");
}

// ---- test 2: geometry ------------------------------------------------------------------------
static void testGeometry() {
  printf("[geometry]\n");
  GeometryParams g;
  g.axisPos = {0.1f, -0.2f, 0.3f};
  g.radialM[0] = 0.02f;
  const float ax[2] = {10.f, 0.f};
  Ray r = makeRay(g, 0, 90.f, ax);  // looking left, 10 deg up
  Vec3 p = pointAlongRay(r, 1.0f);
  CHECK(fabsf(p.x - 0.1f) < 1e-4f, "x %f", p.x);
  CHECK(fabsf(p.y - (-0.2f + 0.02f + cosf(10.f * 0.0174533f))) < 1e-4f, "y %f", p.y);
  CHECK(fabsf(p.z - (0.3f + sinf(10.f * 0.0174533f))) < 1e-4f, "z %f", p.z);
  CHECK(fabsf(r.azDeg - 90.f) < 1e-3f && fabsf(r.elDeg - 10.f) < 1e-3f, "az/el %f %f", r.azDeg, r.elDeg);

  g.model = ElevationModel::HeadTilt;  // pitch 10 deg nose up: forward ray points up, rear ray down
  const float pr[2] = {10.f, 0.f};
  CHECK(fabsf(makeRay(g, 0, 0.f, pr).elDeg - 10.f) < 1e-3f, "pitch front");
  CHECK(fabsf(makeRay(g, 0, 180.f, pr).elDeg + 10.f) < 1e-3f, "pitch rear");
  CHECK(fabsf(makeRay(g, 0, 90.f, pr).elDeg) < 1e-3f, "pitch side");
  const float rr[2] = {0.f, 10.f};  // roll +left up
  CHECK(fabsf(makeRay(g, 0, 90.f, rr).elDeg - 10.f) < 1e-3f, "roll left");
}

// ---- test 3: motor controller against a first-order plant (ONE magnet: one pulse per revolution) -------
static MotorParams testMotorParams() {
  MotorParams mp;
  mp.kp = cfg::kKp; mp.ki = cfg::kKi; mp.ffDutyPerRpm = cfg::kFfDutyPerRpm;
  mp.integralLimit = cfg::kIntegralLimit; mp.minRunDuty = cfg::kMinRunDuty;
  mp.settleMs = cfg::kStartupSettleMs; mp.ffLearnGain = cfg::kFfLearnGain; mp.ffLearnBand = cfg::kFfLearnBand;
  return mp;
}

struct Plant {  // 160 RPM at 100 % duty (differs from the FF model), stalls below 20 %, tau 0.6 s
  float rpm = 0.f, rev = 0.f, tau = 0.6f, gain = 160.f;
  bool step(float duty) {  // 1 ms; true when the magnet passes the reed
    const float target = (duty < 0.2f) ? 0.f : gain * duty;
    rpm += (target - rpm) * (1e-3f / tau);
    rev += rpm / 60.f * 1e-3f;
    if (rev >= 1.f) { rev -= 1.f; return true; }
    return false;
  }
};

static void testMotor() {
  printf("[motor control, one magnet]\n");
  MotorParams mp = testMotorParams();
  RotorParams rp;
  rp.pulsesPerRev = 1;
  rp.lockIntervals = 2;
  RotorTracker trk(rp);
  MotorControl mc(mp, 120.f);
  Plant pl;
  int64_t now = 0;
  mc.enable(true, now);
  bool newSample = false;
  float dutyAt1s = -1.f, dutyAt28 = -1.f, maxAfter = 0.f, settleEndDuty = -1.f;
  bool settleOk = true, ranPiInSettle = false;
  for (; now < 70000000; now += 1000) {
    if (pl.step(mc.duty())) {
      PulseResult r = trk.onRawPulse(now);
      newSample = r.accepted;
    }
    trk.update(now);
    mc.tick(now, trk.rpmValid(now), trk.rpmFiltered(), newSample);
    newSample = false;
    if (now == 1000000) dutyAt1s = mc.duty();
    if (now > 300000 && now < 2900000) {
      settleOk &= (mc.state() == MotorControl::State::Settle);
      if (mc.duty() != dutyAt1s && dutyAt1s >= 0.f && now > 1000000) ranPiInSettle = true;  // duty must stay at the feed-forward
    }
    if (now == 2900000) settleEndDuty = mc.duty();
    if (now > 20000000 && now < 40000000 && pl.rpm > maxAfter) maxAfter = pl.rpm;
    if (now == 40000000) mc.setTarget(80.f);
  }
  (void)dutyAt28;
  CHECK(settleOk, "state stays SETTLE for the first 3 s");
  CHECK(!ranPiInSettle && fabsf(settleEndDuty - dutyAt1s) < 1e-6f, "duty is held open loop during the settle (%.3f -> %.3f)", dutyAt1s, settleEndDuty);
  CHECK(trk.locked(), "locked");
  CHECK(mc.state() == MotorControl::State::Run, "state %s", MotorControl::stateName(mc.state()));
  CHECK(fabsf(trk.rpmFiltered() - 80.f) < 3.f, "final rpm %f", trk.rpmFiltered());
  CHECK(maxAfter < 120.f * 1.12f, "no big overshoot at 120 RPM target (max %f)", maxAfter);
  printf("  final rpm %.2f duty %.3f, learned %.5f duty/RPM (plant true %.5f)\n", trk.rpmFiltered(), mc.duty(), mc.dutyPerRpm(), 1.0 / 160.0);
  CHECK(fabsf(mc.dutyPerRpm() - 1.f / 160.f) < 0.0015f, "feed-forward learned %f", mc.dutyPerRpm());

  // manual PWM found 96 RPM, then "closed loop": continue from the current duty, no kick, no settle
  {
    MotorControl m2(mp, 100.f);
    RotorTracker t2(rp);
    Plant p2;
    int64_t t = 0;
    const float manual = 0.60f;
    bool ns = false;
    for (; t < 15000000; t += 1000) {
      if (p2.step(manual)) ns = t2.onRawPulse(t).accepted;
      t2.update(t);
      ns = false;
    }
    m2.resume(manual, t2.rpmValid(t), t2.rpmFiltered(), t);
    CHECK(m2.state() == MotorControl::State::Run, "resume -> RUN (%s)", MotorControl::stateName(m2.state()));
    CHECK(fabsf(m2.duty() - manual) < 1e-6f, "no duty jump at the hand-over");
    float jump = 0.f;
    for (int64_t k = 0; k < 60000000; k += 1000, t += 1000) {
      if (p2.step(m2.duty())) ns = t2.onRawPulse(t).accepted;
      t2.update(t);
      m2.tick(t, t2.rpmValid(t), t2.rpmFiltered(), ns);
      ns = false;
      if (k < 3000000) jump = fmaxf(jump, fabsf(m2.duty() - manual));
    }
    CHECK(jump < 0.12f, "smooth hand-over (max duty change %.3f in 3 s)", jump);
    CHECK(fabsf(t2.rpmFiltered() - 100.f) < 3.f, "holds 100 RPM after the hand-over: %f", t2.rpmFiltered());
    printf("  hand-over: final rpm %.2f duty %.3f\n", t2.rpmFiltered(), m2.duty());
  }

  // stall fault: no pulses at all
  MotorControl dead(mp, 100.f);
  dead.enable(true, 0);
  for (int64_t t = 0; t < 25000000; t += 1000) dead.tick(t, false, 0.f, false);
  CHECK(dead.state() == MotorControl::State::Fault, "stall fault");
}

// ---- test 4: end to end: spinning LiDAR in a rectangular room --------------------------------
static float rayToRoom(float ox, float oy, float dx, float dy, float xmin, float xmax, float ymin, float ymax) {
  float best = 1e9f;
  if (dx > 1e-6f) best = fminf(best, (xmax - ox) / dx);
  if (dx < -1e-6f) best = fminf(best, (xmin - ox) / dx);
  if (dy > 1e-6f) best = fminf(best, (ymax - oy) / dy);
  if (dy < -1e-6f) best = fminf(best, (ymin - oy) / dy);
  return best;
}

struct LineSink : IPointSink {
  std::string out;
  void onPoint(const ScanPoint& p) override {
    char b[160];
    size_t n = formatPointLine(p, b, sizeof b);
    out.append(b, n);
  }
};

static int countFields(const char* line, size_t n) {
  int f = 1;
  for (size_t i = 0; i + 1 < n; ++i) f += line[i] == ',';
  return f;
}

static void testTextStream() {
  printf("[text stream]\n");
  ScanPoint p{};
  p.tUs = 12345678; p.x = 1.2345f; p.y = -0.5f; p.z = 0.1f; p.sensor = 1; p.rangeMm = 1500; p.signalMcps = 4.2f; p.azDeg = 213.4f; p.elDeg = -12.f;
  char b[200];
  size_t n = formatPointLine(p, b, sizeof b);
  CHECK(n > 0 && b[n - 1] == '\n', "point line");
  CHECK(countFields(b, n) == kPointLineFields, "point fields %d", countFields(b, n));
  CHECK(strncmp(b, "@P,12345,1.234", 14) == 0 || strncmp(b, "@P,12345,1.235", 14) == 0, "point prefix %.20s", b);
  CHECK(formatPointLine(p, b, 20) == 0, "point overflow");
  p.inScan = 1; n = formatPointLine(p, b, sizeof b);
  CHECK(n > 3 && b[n - 3] == ',' && b[n - 2] == '1', "in_scan flag last field");
  StatusSnapshot s;
  s.motorState = "RUN"; s.scanState = "SCANNING"; s.tof[0].online = true; s.tof[0].hasAngle = true; s.tof[0].azDeg = 10.f;
  char sb[640];
  n = formatStatusLine(s, sb, sizeof sb);
  CHECK(n > 0 && sb[n - 1] == '\n', "status line");
  CHECK(countFields(sb, n) == kStatusLineFields, "status fields %d", countFields(sb, n));
  CHECK(formatStatusLine(s, sb, 100) == 0, "status overflow");
}

// truth attitude of the hub for the room-frame run: a yaw turn plus wobble in roll and pitch
static Quat truthAtt(float tS) {
  return qmul(qaxis(0, 0, 1, 40.f * tS * kDegToRad),
              qmul(qaxis(0, 1, 0, -10.f * sinf(0.5f * tS) * kDegToRad), qaxis(1, 0, 0, 15.f * sinf(0.7f * tS) * kDegToRad)));
}

static void testEndToEnd(bool startOnOddPulse, bool room = false, int n = 2) {
  printf("[end to end, %d magnet(s), first pulse %s%s]\n", n, startOnOddPulse ? "on the other magnet" : "on magnet 0", room ? ", ROOM frame" : "");
  const float slotDeg = 360.f / (float)n;
  const float rpm = 100.f, omega = rpm * 6.f;  // deg/s
  const float xmin = -1.0f, xmax = 3.0f, ymin = -1.5f, ymax = 1.5f;  // room, axis at the origin
  GeometryParams g;
  g.axisPos = {0.f, 0.f, 0.1f};
  g.radialM[0] = g.radialM[1] = 0.f;
  g.pulsesPerRev = n;
  RotorParams rpe;
  rpe.pulsesPerRev = n;
  RotorTracker trk(rpe);
  SimActuator act;
  ElevationParams ep;
  ElevationScanner elev(act, ep);
  PointCloud cloud;
  cloud.begin(4000);
  ScanParams sp;
  sp.dwellPulses = 4;
  ScanEngine eng(trk, elev, cloud, g, sp);
  const float steps[3] = {-12.f, 0.f, 12.f};
  eng.setSteps(steps, 3);
  LineSink sink;
  eng.addSink(&sink);
  AttitudeBuffer ab;
  if (room) {
    eng.setAttitudeSource(&ab);
    eng.setRoomFrame(true);
  }
  int64_t nextStatus = 0;

  // truth: sensor A azimuth is (a0 + omega t). Pulses happen when a == 0 or 180 (mod 360).
  float a0 = (n == 2 && startOnOddPulse) ? 180.f - 20.f : 360.f - 20.f;  // 20 deg before the first pulse
  const int64_t dtUs = 100;
  int64_t nextA = 0, nextB = 5000;
  float lastPhase180 = fmodf(a0, slotDeg);
  int pulseNo = 0;
  elev.begin(0);
  bool started = false;
  int64_t tNow = 0;
  const int64_t periodUs = 33000, budget = 33000;
  for (tNow = 0; tNow < 60000000; tNow += dtUs) {
    const float aTrue = a0 + omega * (float)tNow * 1e-6f;
    const float ph = fmodf(aTrue, slotDeg);
    if (ph < lastPhase180) {  // magnet passed the reed
      PulseResult r = trk.onRawPulse(tNow);
      for (int k = 0; k < r.nEvents; ++k) eng.onPulse(r.events[k]);
      if (n == 2 && pulseNo == 0) {
        // first slot parity decides which half the firmware assumes; align via heading flip
        const bool trueIsParity1 = fmodf(aTrue, 360.f) > 90.f && fmodf(aTrue, 360.f) < 270.f;
        if (trueIsParity1) eng.flipHeading();
      }
      pulseNo++;
    }
    lastPhase180 = ph;
    trk.update(tNow);
    elev.update(tNow);
    if (room && tNow % 5000 == 0) ab.push(tNow, truthAtt((float)tNow * 1e-6f));  // 200 Hz IMU

    // ToF samples (each sensor free running); mid time = ready - budget/2
    for (int s = 0; s < 2; ++s) {
      int64_t& nxt = (s == 0) ? nextA : nextB;
      if (tNow >= nxt) {
        nxt += periodUs;
        const int64_t tMid = tNow - budget / 2;
        const float aMid = a0 + omega * (float)tMid * 1e-6f;
        const float az = (aMid + (s ? 180.f : 0.f)) * 0.0174532925f;
        // elevation truth from the actuator state at the mid time (simulation granularity ok)
        const float el = act.cur[s] * 0.0174532925f;
        const float dx = cosf(el) * cosf(az), dy = cosf(el) * sinf(az);
        const float dh = rayToRoom(0, 0, dx, dy, xmin, xmax, ymin, ymax);
        TofSample smp;
        smp.sensor = (uint8_t)s;
        smp.tMidUs = tMid;
        smp.tReadyUs = tNow;
        smp.rangeMm = (uint16_t)fminf(3500.f, dh * 1000.f);
        smp.status = 0;
        smp.valid = true;
        smp.signalMcps = 5.f;
        eng.onSample(smp);
      }
    }
    eng.update(tNow, true);
    if (tNow >= nextStatus) {  // 2 Hz status line, like the firmware
      nextStatus += 500000;
      StatusSnapshot st;
      st.tS = tNow * 1e-6f; st.rpm = trk.rpmFiltered(); st.targetRpm = 100.f; st.dutyPct = 52.f;
      st.pulses = trk.pulseCount(); st.revs = trk.revolutions(); st.locked = trk.locked();
      st.motorState = "RUN"; st.scanState = eng.state() == ScanEngine::State::Scanning ? "SCANNING" : "idle";
      st.step = elev.stepIndex() + 1; st.nSteps = 3; st.cloudPts = (uint32_t)cloud.size(); st.cloudCap = 4000;
      st.cloudValid = (uint32_t)cloud.validCount();
      for (int i = 0; i < 2; ++i) {
        st.tof[i].online = true; st.tof[i].rangeMm = 1500; st.tof[i].signalMcps = 5.f; st.tof[i].samples = 100;
        Ray rr;
        if (eng.currentRay(i, tNow, &rr)) { st.tof[i].hasAngle = true; st.tof[i].azDeg = rr.azDeg; st.tof[i].elDeg = rr.elDeg; }
      }
      char sb[640];
      size_t sn = formatStatusLine(st, sb, sizeof sb);
      sink.out.append(sb, sn);
    }
    if (!started && trk.locked() && tNow > 2000000) {
      const char* why = nullptr;
      started = eng.startScan(tNow, true, &why);
      CHECK(started, "start: %s", why ? why : "?");
    }
    if (eng.state() == ScanEngine::State::Complete) break;
  }
  CHECK(eng.state() == ScanEngine::State::Complete, "scan completes (t=%.1fs)", tNow * 1e-6);
  printf("  scan time %.2f s, %zu points, stats: samples %u noElev %u noLock %u\n", tNow * 1e-6,
         cloud.size(), eng.stats().samples, eng.stats().noElevWindow, eng.stats().noLock);
  CHECK(cloud.size() > 100, "enough points");

  // every point must lie on a room wall (3.5 m clamp excluded) -> validates azimuth, parity, sensor B opposite mount
  int bad = 0, steps_seen[3] = {0, 0, 0};
  float maxErr = 0.f;
  for (size_t i = 0; i < cloud.size(); ++i) {
    const ScanPoint& p = cloud.at(i);
    Vec3 pv = {p.x, p.y, p.z};
    if (room) pv = qrotate(qconj(truthAtt((float)p.tUs * 1e-6f)), pv);  // undo the hub attitude -> vehicle frame
    const float dxm = fminf(fabsf(pv.x - xmin), fabsf(pv.x - xmax));
    const float dym = fminf(fabsf(pv.y - ymin), fabsf(pv.y - ymax));
    const float err = fminf(dxm, dym);
    if (p.rangeMm < 3500) {
      if (err > maxErr) maxErr = err;
      // tolerance: azimuth extrapolation error + rotation during the window is covered by tMid
      if (err > 0.05f) bad++;
    }
    CHECK(p.step < 3, "step");
    steps_seen[p.step % 3]++;
    // elevation of the point must match the step the servo was at
    const float expEl = steps[p.step];
    if (!room && fabsf(p.elDeg - expEl) > 0.5f) bad++;
    if (room) {  // direction must be unit-consistent with the point, and differ from the vehicle-frame one
      const float r = sqrtf(p.x * p.x + p.y * p.y + (p.z - 0.1f) * (p.z - 0.1f));
      if (r > 0.05f && fabsf(asinf((p.z - 0.1f) / r) * kRadToDeg - p.elDeg) > 0.6f) bad++;
    }
  }
  printf("  max wall distance error %.1f mm, points off-wall/elev: %d, per step %d/%d/%d\n", maxErr * 1000, bad,
         steps_seen[0], steps_seen[1], steps_seen[2]);
  CHECK(bad == 0, "points not on walls");
  CHECK(steps_seen[0] > 30 && steps_seen[1] > 30 && steps_seen[2] > 30, "all elevations populated");

  // azimuth coverage: both sensors together cover all 36 10-degree bins at the middle elevation
  // Each point is a 27 deg wide observation region -> coverage is complete when the largest gap
  // between neighbouring FoV centres is not larger than the FoV.
  float az[512];
  size_t na = 0;
  for (size_t i = 0; i < cloud.size() && na < 512; ++i) {
    const ScanPoint& p = cloud.at(i);
    if (p.step == 1) az[na++] = p.azDeg;
  }
  for (size_t i = 1; i < na; ++i) {  // insertion sort
    float v = az[i];
    size_t j = i;
    while (j > 0 && az[j - 1] > v) { az[j] = az[j - 1]; --j; }
    az[j] = v;
  }
  float maxGap = 360.f - az[na - 1] + az[0];
  for (size_t i = 1; i < na; ++i) maxGap = fmaxf(maxGap, az[i] - az[i - 1]);
  printf("  azimuth coverage at 0 deg elevation: %zu points, largest gap between FoV centres %.1f deg (FoV 27)\n", na, maxGap);
  if (!room) CHECK(maxGap <= 27.f, "gap %f", maxGap);

  if (room) {  // no attitude available -> points are dropped, never stored in the wrong frame
    const uint32_t before = eng.stats().noAttitude;
    eng.setAttitudeSource(nullptr);
    TofSample smp;
    smp.sensor = 0; smp.tMidUs = tNow - 16500; smp.tReadyUs = tNow; smp.rangeMm = 1500; smp.status = 0; smp.valid = true; smp.signalMcps = 5.f;
    const size_t n0 = cloud.size();
    eng.onSample(smp);
    CHECK(eng.stats().noAttitude == before + 1 && cloud.size() == n0, "room frame without attitude drops the point (%u)", eng.stats().noAttitude);
    return;
  }

  // exporters
  CloudExporter ex;
  CloudExporter::Meta m;
  m.scanId = 1; m.rpm = trk.rpmFiltered(); m.targetRpm = rpm; m.nSteps = 3;
  for (int i = 0; i < 3; ++i) m.stepsDeg[i] = steps[i];
  const CloudExporter::Format fm[3] = {CloudExporter::Format::Ply, CloudExporter::Format::Csv, CloudExporter::Format::Xyz};
  for (int f = 0; f < 3; ++f) {
    CHECK(ex.start(fm[f], cloud, m), "start export");
    char line[256];
    std::string all;
    size_t n, lines = 0;
    while ((n = ex.nextLine(line, sizeof line)) > 0) {
      all.append(line, n);
      lines++;
    }
    CHECK(!ex.active(), "export finished");
    const size_t headerLines = f == 0 ? 7 + 18 + 1 : 1;
    CHECK(lines == cloud.size() + headerLines + 2, "%s lines %zu expected %zu", CloudExporter::formatName(fm[f]),
          lines, cloud.size() + headerLines + 2);
    if (f == 0 && startOnOddPulse == false) {  // live stream + export block, as the firmware would emit them
      FILE* sf = fopen("/tmp/claude-0/-home-claude/f3f69ade-1abb-5dbd-9e30-45628b3bede0/scratchpad/stream_sim.txt", "w");
      fwrite(sink.out.data(), 1, sink.out.size(), sf);
      fwrite(all.data(), 1, all.size(), sf);
      fclose(sf);
    }
    if (startOnOddPulse == false) {  // keep the exact byte stream the firmware would emit
      std::string path = std::string("/tmp/claude-0/-home-claude/f3f69ade-1abb-5dbd-9e30-45628b3bede0/scratchpad/export_") +
                         CloudExporter::formatName(fm[f]) + ".txt";
      FILE* fp = fopen(path.c_str(), "w");
      fwrite(all.data(), 1, all.size(), fp);
      fclose(fp);
    }
  }

  // binary frame
  uint8_t fr[kPointFrameSize];
  CHECK(encodePointFrame(cloud.at(0), fr, sizeof fr) == kPointFrameSize, "frame size");
  const uint16_t crc = crc16Ccitt(fr + 2, kPointFrameSize - 4);
  uint16_t got;
  memcpy(&got, fr + kPointFrameSize - 2, 2);
  CHECK(crc == got, "crc");
  const uint8_t chk[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  CHECK(crc16Ccitt(chk, 9) == 0x29B1, "crc16 test vector");
}

static void testParser() {
  printf("[command parser]\n");
  Command c;
  CHECK(!parseCommand("   ", c), "blank");
  CHECK(parseCommand("rpm 120.5", c) && c.type == Command::Type::Rpm && fabsf(c.values[0] - 120.5f) < 1e-4f, "rpm");
  CHECK(parseCommand("RPM abc", c) && c.type == Command::Type::Error, "rpm bad");
  CHECK(parseCommand("motor off", c) && c.type == Command::Type::Motor && !c.flag, "motor off");
  CHECK(parseCommand("duty 35", c) && c.type == Command::Type::Duty && !c.flag && c.values[0] == 35.f, "duty");
  CHECK(parseCommand("duty auto", c) && c.type == Command::Type::Duty && c.flag, "duty auto");
  CHECK(parseCommand("duty 140", c) && c.type == Command::Type::Error, "duty range");
  CHECK(parseCommand("pwm 255", c) && c.type == Command::Type::Duty && !c.flag && c.values[0] > 99.99f && c.values[0] < 100.01f, "pwm 255");
  CHECK(parseCommand("pwm 0", c) && c.type == Command::Type::Duty && c.values[0] == 0.f, "pwm 0");
  CHECK(parseCommand("pwm 128", c) && c.values[0] > 50.1f && c.values[0] < 50.3f, "pwm 128");
  CHECK(parseCommand("pwm auto", c) && c.type == Command::Type::Duty && c.flag, "pwm auto");
  CHECK(parseCommand("pwm 256", c) && c.type == Command::Type::Error, "pwm range");
  CHECK(parseCommand("frame room", c) && c.type == Command::Type::Frame && c.flag, "frame room");
  CHECK(parseCommand("frame vehicle", c) && c.type == Command::Type::Frame && !c.flag, "frame vehicle");
  CHECK(parseCommand("frame x", c) && c.type == Command::Type::Error, "frame bad");
  CHECK(parseCommand("imu", c) && c.type == Command::Type::Imu && c.values[0] == 0.f, "imu status");
  CHECK(parseCommand("imu cal", c) && c.values[0] == 1.f, "imu cal");
  CHECK(parseCommand("imu zero", c) && c.values[0] == 2.f, "imu zero");
  CHECK(parseCommand("imu foo", c) && c.type == Command::Type::Error, "imu bad");
  CHECK(parseCommand("scan free", c) && c.type == Command::Type::ScanStart && c.flag && c.values[0] == 0.f, "scan free");
  CHECK(parseCommand("scan free 12.5", c) && c.flag && c.values[0] == 12.5f, "scan free deg");
  CHECK(parseCommand("scan free 99", c) && c.type == Command::Type::Error, "scan free range");
  CHECK(parseCommand("scan", c) && c.type == Command::Type::ScanStart && !c.flag, "scan plain");
  CHECK(parseCommand("rpm 350", c) && c.type == Command::Type::Rpm && c.values[0] == 350.f, "rpm 350");
  CHECK(parseCommand("steps -12, 0 12", c) && c.type == Command::Type::Steps && c.nValues == 3 && c.values[0] == -12.f && c.values[2] == 12.f, "steps");
  CHECK(parseCommand("stream on", c) && c.type == Command::Type::Stream && c.flag, "stream on");
  CHECK(parseCommand("tofcfg short 20", c) && c.type == Command::Type::TofCfg && c.values[0] == 0.f && c.values[1] == 20.f && c.values[2] == 20.f, "tofcfg default period");
  CHECK(parseCommand("tofcfg long 50 66", c) && c.type == Command::Type::TofCfg && c.values[0] == 2.f && c.values[2] == 66.f, "tofcfg long");
  CHECK(parseCommand("tofcfg fast 20", c) && c.type == Command::Type::Error, "tofcfg bad mode");
  CHECK(parseCommand("filter 50 3000 0.5", c) && c.type == Command::Type::Filter && c.values[1] == 3000.f && c.values[2] == 0.5f, "filter");
  CHECK(parseCommand("filter 500 300 0", c) && c.type == Command::Type::Error, "filter min>max");
  CHECK(parseCommand("sweep on", c) && c.type == Command::Type::Sweep && c.flag, "sweep on");
  CHECK(parseCommand("settle 250", c) && c.type == Command::Type::Settle && c.values[0] == 250.f, "settle");
  CHECK(parseCommand("settle 9000", c) && c.type == Command::Type::Error, "settle range");
  CHECK(parseCommand("scan", c) && c.type == Command::Type::ScanStart, "scan");
  CHECK(parseCommand("scan stop", c) && c.type == Command::Type::ScanStop, "scan stop");
  CHECK(parseCommand("export csv", c) && c.type == Command::Type::Export && c.format == 1, "export csv");
  CHECK(parseCommand("export pdf", c) && c.type == Command::Type::Error, "export bad");
  CHECK(parseCommand("tof reinit", c) && c.type == Command::Type::TofReinit, "tof reinit");
  CHECK(parseCommand("nonsense", c) && c.type == Command::Type::Error, "unknown");
}

static void testAttitude() {
  printf("[attitude]\n");
  // quaternion basics
  Vec3 v = qrotate(qaxis(0, 0, 1, 90.f * kDegToRad), {1, 0, 0});
  CHECK(fabsf(v.x) < 1e-5f && fabsf(v.y - 1.f) < 1e-5f, "yaw 90 maps X to Y (%f %f)", v.x, v.y);
  float r, p, y;
  qToEulerDeg(qaxis(0, 1, 0, -20.f * kDegToRad), &r, &p, &y);
  CHECK(fabsf(p - 20.f) < 0.01f && fabsf(r) < 0.01f, "nose up is +pitch (%f)", p);
  qToEulerDeg(qaxis(1, 0, 0, 25.f * kDegToRad), &r, &p, &y);
  CHECK(fabsf(r - 25.f) < 0.01f, "left side up is +roll (%f)", r);
  qToEulerDeg(qaxis(0, 0, 1, 70.f * kDegToRad), &r, &p, &y);
  CHECK(fabsf(y - 70.f) < 0.01f, "yaw (%f)", y);

  // init from gravity
  AttitudeFilter f;
  const float pr = 30.f * kDegToRad, rr = 20.f * kDegToRad;
  CHECK(f.initFromAccel(sinf(pr), cosf(pr) * sinf(rr), cosf(pr) * cosf(rr)), "init");
  qToEulerDeg(f.raw(), &r, &p, &y);
  CHECK(fabsf(p - 30.f) < 0.05f && fabsf(r - 20.f) < 0.05f && fabsf(y) < 0.05f, "init attitude r%f p%f y%f", r, p, y);
  CHECK(!f.initFromAccel(0.f, 0.f, 0.f), "reject zero gravity");

  // pure gyro yaw: 90 deg/s for 1 s, level and still accelerometer
  AttitudeFilter g;
  g.initFromAccel(0, 0, 1);
  for (int i = 0; i < 200; ++i) g.update(0.005f, 0, 0, 90.f * kDegToRad, 0, 0, 1);
  qToEulerDeg(g.output(), &r, &p, &y);
  CHECK(fabsf(y - 90.f) < 0.5f && fabsf(r) < 0.2f && fabsf(p) < 0.2f, "gyro yaw r%f p%f y%f", r, p, y);
  g.zeroYaw();
  qToEulerDeg(g.output(), &r, &p, &y);
  CHECK(fabsf(y) < 0.05f, "zeroYaw (%f)", y);

  // convergence: filter starts level, truth is tilted 20 deg roll / 15 deg pitch, no gyro
  AttitudeFilter c;
  c.initFromAccel(0, 0, 1);
  const float tp = 15.f * kDegToRad, tr = 20.f * kDegToRad;
  for (int i = 0; i < 1000; ++i) c.update(0.005f, 0, 0, 0, sinf(tp), cosf(tp) * sinf(tr), cosf(tp) * cosf(tr));
  qToEulerDeg(c.raw(), &r, &p, &y);
  CHECK(fabsf(r - 20.f) < 0.5f && fabsf(p - 15.f) < 0.5f, "gravity correction r%f p%f", r, p);

  // tracking a moving truth with a gyro bias and acceleration noise: attitude error stays small
  AttitudeParams ap;
  AttitudeFilter t(ap);
  Quat truth = qaxis(0, 1, 0, -10.f * kDegToRad);
  t.initFromAccel(sinf(10.f * kDegToRad), 0, cosf(10.f * kDegToRad));
  float maxErr = 0.f;
  for (int i = 0; i < 4000; ++i) {  // 20 s at 200 Hz
    const float ts = i * 0.005f;
    const float wx = 40.f * kDegToRad * sinf(1.1f * ts), wy = 30.f * kDegToRad * cosf(0.8f * ts), wz = 25.f * kDegToRad;
    const Quat d = qmul(truth, Quat{0, wx, wy, wz});
    truth = qnormalize({truth.w + 0.5f * 0.005f * d.w, truth.x + 0.5f * 0.005f * d.x, truth.y + 0.5f * 0.005f * d.y, truth.z + 0.5f * 0.005f * d.z});
    // up direction in the body frame = third row of R
    const float ax = 2.f * (truth.x * truth.z - truth.w * truth.y), ay = 2.f * (truth.y * truth.z + truth.w * truth.x),
                az = 1.f - 2.f * (truth.x * truth.x + truth.y * truth.y);
    t.update(0.005f, wx + 0.3f * kDegToRad, wy - 0.2f * kDegToRad, wz + 0.1f * kDegToRad, ax, ay, az);
    if (ts > 8.f) {  // after convergence, compare tilt (roll/pitch) only: yaw is expected to drift with the bias
      float tr2, tp2, ty2, er, ep, ey;
      qToEulerDeg(truth, &tr2, &tp2, &ty2);
      qToEulerDeg(t.raw(), &er, &ep, &ey);
      maxErr = fmaxf(maxErr, fmaxf(fabsf(er - tr2), fabsf(ep - tp2)));
    }
  }
  CHECK(maxErr < 2.0f, "tilt error with gyro bias %f deg", maxErr);
  printf("  max tilt error with a 0.3 deg/s gyro bias: %.2f deg\n", maxErr);

  // acceleration gate: a 2 g shake must not be used as gravity
  AttitudeFilter s;
  s.initFromAccel(0, 0, 1);
  s.update(0.005f, 0, 0, 0, 1.5f, 0.f, 1.5f);
  CHECK(!s.lastAccelUsed(), "accel gate");

  // gyro bias calibration
  GyroBiasCal cal;
  cal.begin(100, 2.f);
  float gz[3] = {0.4f, -0.3f, 0.1f}, az2[3] = {0.f, 0.f, 1.f};
  bool done = false;
  for (int i = 0; i < 100; ++i) { gz[0] = 0.4f + 0.2f * ((i % 5) - 2) * 0.1f; done = cal.add(gz, az2); }
  CHECK(done && cal.state() == 2 && fabsf(cal.biasDps()[0] - 0.4f) < 0.05f && fabsf(cal.biasDps()[1] + 0.3f) < 0.01f, "cal ok (%f)", cal.biasDps()[0]);
  cal.begin(100, 2.f);
  for (int i = 0; i < 100; ++i) { gz[0] = (i % 2) ? 5.f : -5.f; done = cal.add(gz, az2); }
  CHECK(done && cal.state() == 3, "cal rejected when the gyro moved");

  // history: interpolation, hold, limits, wrap-around
  AttitudeBuffer b;
  Quat q;
  CHECK(!b.attitudeAt(0, q), "empty buffer");
  b.push(0, qaxis(0, 0, 1, 0.f));
  b.push(10000, qaxis(0, 0, 1, 10.f * kDegToRad));
  b.push(20000, qaxis(0, 0, 1, 20.f * kDegToRad));
  CHECK(b.attitudeAt(5000, q), "inside");
  qToEulerDeg(q, nullptr, nullptr, &y);
  CHECK(fabsf(y - 5.f) < 0.05f, "interpolated yaw %f", y);
  CHECK(b.attitudeAt(25000, q), "hold newest");
  qToEulerDeg(q, nullptr, nullptr, &y);
  CHECK(fabsf(y - 20.f) < 0.05f, "held yaw %f", y);
  CHECK(!b.attitudeAt(70000, q), "too new");
  CHECK(!b.attitudeAt(-1, q), "too old");
  for (int i = 0; i < 300; ++i) b.push(100000 + i * 5000, qaxis(0, 0, 1, (float)i * kDegToRad));
  CHECK(b.size() == AttitudeBuffer::kCap, "ring full");
  CHECK(!b.attitudeAt(50000, q), "dropped out of the ring");
  CHECK(b.attitudeAt(100000 + 250 * 5000 + 2500, q), "recent after wrap");
  qToEulerDeg(q, nullptr, nullptr, &y);
  CHECK(fabsf(y - 250.5f + 360.f) < 0.1f || fabsf(y - 250.5f) < 0.1f, "wrap yaw %f", y);

  // status line carries the IMU block
  StatusSnapshot st;
  st.motorState = "RUN"; st.imuOnline = true; st.imuCal = 2; st.frameRoom = true; st.rollDeg = -12.3f; st.pitchDeg = 4.f; st.yawDeg = 179.f;
  char sb[768];
  const size_t sn = formatStatusLine(st, sb, sizeof sb);
  CHECK(sn > 0 && countFields(sb, sn) == kStatusLineFields, "status fields %d", countFields(sb, sn));
  printf("  status line length %zu bytes\n", sn);
}

// Lock-free hand-off between two cores: every item arrives once, in order, with intact payload.
static void testSpsc() {
  struct Item { uint32_t seq; uint32_t chk[6]; };
  static lidar::SpscRing<Item, 32> ring;
  const uint32_t kN = 400000;
  uint32_t bad = 0, got = 0, expect = 0, dropped = 0;
  std::thread prod([&] {
    for (uint32_t i = 0; i < kN;) {
      Item it; it.seq = i;
      for (auto& c : it.chk) c = i * 2654435761u;
      if (ring.push(it)) ++i; else ++dropped, std::this_thread::yield();
    }
  });
  while (got < kN) {
    Item it;
    if (!ring.pop(it)) { std::this_thread::yield(); continue; }
    if (it.seq != expect) ++bad;
    for (auto c : it.chk) if (c != it.seq * 2654435761u) ++bad;
    ++expect; ++got;
  }
  prod.join();
  CHECK(bad == 0, "spsc: %u corrupt/out-of-order items", bad);
  CHECK(ring.size() == 0, "spsc: ring drained");
  CHECK(ring.overruns() == dropped, "spsc: overrun counter %u vs %u", ring.overruns(), dropped);

  // full ring refuses (and counts), never overwrites
  lidar::SpscRing<int, 4> r4; int v = 0;
  for (int i = 0; i < 4; ++i) CHECK(r4.push(i), "push %d", i);
  CHECK(!r4.push(99) && r4.overruns() == 1, "full ring rejects");
  for (int i = 0; i < 4; ++i) { CHECK(r4.pop(v) && v == i, "fifo %d", i); }

  // byte ring: all-or-nothing messages, peek/consume partial drain, wrap-around
  static lidar::SpscByteRing<64> br;
  uint8_t m[40], o[64]; for (int i = 0; i < 40; ++i) m[i] = (uint8_t)i;
  CHECK(br.write(m, 40) && br.freeBytes() == 24, "byte write");
  CHECK(!br.write(m, 40) && br.droppedMsgs() == 1, "byte message does not fit -> dropped whole");
  CHECK(br.peek(o, 10) == 10 && o[9] == 9, "peek");
  br.consume(10);
  CHECK(br.write(m, 30), "write wraps");
  size_t n = br.peek(o, 64);
  CHECK(n == 70 - 10 && o[0] == 10 && o[29] == 39 && o[30] == 0 && o[59] == 29, "wrap order n=%u", (unsigned)n);
  // two-thread byte stream
  static lidar::SpscByteRing<1024> bs;
  const uint32_t kMsgs = 100000; uint32_t badB = 0;
  std::thread bp([&] {
    for (uint32_t i = 0; i < kMsgs;) {
      uint8_t msg[5] = {(uint8_t)i, (uint8_t)(i >> 8), (uint8_t)(i >> 16), 0xA5, 0x5A};
      if (bs.write(msg, 5)) ++i; else std::this_thread::yield();
    }
  });
  uint32_t seen = 0; uint8_t buf[64]; uint8_t pend[5]; size_t np = 0;
  while (seen < kMsgs) {
    size_t k = bs.peek(buf, sizeof(buf));
    if (!k) { std::this_thread::yield(); continue; }
    bs.consume(k);
    for (size_t j = 0; j < k; ++j) {
      pend[np++] = buf[j];
      if (np == 5) {
        const uint32_t id = pend[0] | (pend[1] << 8) | (pend[2] << 16);
        if (id != seen || pend[3] != 0xA5 || pend[4] != 0x5A) ++badB;
        ++seen; np = 0;
      }
    }
  }
  bp.join();
  CHECK(badB == 0, "byte stream: %u bad messages", badB);
}

// Fixed mounting pitch of ToF-A (+11 deg) must lift its rays; B stays level; the servo adds on top.
static void testMountElevation() {
  lidar::GeometryParams g;
  g.mountElDeg[0] = 11.f;
  const float ax0[2] = {0.f, 0.f}, ax5[2] = {5.f, 0.f};
  lidar::Ray a = lidar::makeRay(g, 0, 0.f, ax0), b = lidar::makeRay(g, 1, 180.f, ax0);
  CHECK(fabsf(a.elDeg - 11.f) < 0.01f, "A elevation %f", a.elDeg);
  CHECK(fabsf(b.elDeg) < 0.01f, "B elevation %f", b.elDeg);
  lidar::Vec3 p = lidar::pointAlongRay(a, 2.f);
  CHECK(fabsf(p.z - 2.f * sinf(11.f * 0.0174533f)) < 1e-3f, "A point z %f", p.z);
  CHECK(fabsf(lidar::makeRay(g, 0, 90.f, ax5).elDeg - 16.f) < 0.01f, "servo adds to mount pitch");
  g.model = lidar::ElevationModel::HeadTilt;
  CHECK(fabsf(lidar::makeRay(g, 0, 0.f, ax0).elDeg - 11.f) < 0.01f, "mount pitch in head-tilt model");
  // the app config really carries it
  CHECK(cfg::kSensorMountElevDeg[0] == 0.f && cfg::kSensorMountElevDeg[1] == 0.f, "both sensors level (0 deg)");
}

static void testResearchCommands() {
  lidar::Command c;
  CHECK(lidar::parseCommand("rawlog on", c) && c.type == lidar::Command::Type::Rawlog && c.flag, "rawlog on");
  CHECK(lidar::parseCommand("rawlog off", c) && c.type == lidar::Command::Type::Rawlog && !c.flag, "rawlog off");
  CHECK(lidar::parseCommand("rawlog", c) && c.type == lidar::Command::Type::Error, "rawlog needs an argument");
  CHECK(lidar::parseCommand("calib", c) && c.type == lidar::Command::Type::Calib, "calib");
  // ROI and zones
  CHECK(lidar::parseCommand("roi 6", c) && c.type == lidar::Command::Type::Roi && c.values[0] == 6 && c.values[1] == 6 && c.values[2] == 199, "roi square");
  CHECK(lidar::parseCommand("roi 4 16 167", c) && c.type == lidar::Command::Type::Roi && c.values[0] == 4 && c.values[1] == 16 && c.values[2] == 167, "roi w h centre");
  CHECK(lidar::parseCommand("roi 3", c) && c.type == lidar::Command::Type::Error, "roi below 4 refused");
  CHECK(lidar::parseCommand("roi 8 17", c) && c.type == lidar::Command::Type::Error, "roi above 16 refused");
  CHECK(lidar::parseCommand("roi", c) && c.type == lidar::Command::Type::Error, "roi needs arguments");
  CHECK(lidar::parseCommand("zones 231", c) && c.type == lidar::Command::Type::Zones && !c.flag && c.values[0] == 231 && c.values[2] == 0.f, "zones auto split");
  CHECK(lidar::parseCommand("zones 231 -3.4", c) && c.type == lidar::Command::Type::Zones && c.values[2] == 1.f && fabsf(c.values[1] + 3.4f) < 1e-4f, "zones explicit split");
  CHECK(lidar::parseCommand("zones off", c) && c.type == lidar::Command::Type::Zones && c.flag, "zones off");
  CHECK(lidar::parseCommand("zones 300", c) && c.type == lidar::Command::Type::Error, "zones centre above 255 refused");
  CHECK(lidar::parseCommand("zones 231 90", c) && c.type == lidar::Command::Type::Error, "zones split above 40 deg refused");
}

int main() {
  testParser();
  testTextStream();
  testRotor1();
  testExactAzimuth();
  testRotor();
  testGeometry();
  testMotor();
  testEndToEnd(false);
  testEndToEnd(true);
  testEndToEnd(false, true);
  testEndToEnd(false, false, 1);
  testEndToEnd(false, true, 1);
  testAttitude();
  testSpsc();
  testMountElevation();
  testResearchCommands();
  printf(g_fail ? "\n%d CHECK(S) FAILED\n" : "\nALL TESTS PASSED\n", g_fail);
  return g_fail ? 1 : 0;
}
