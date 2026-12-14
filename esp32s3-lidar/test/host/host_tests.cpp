// Host-side tests for the hardware independent modules.
//   g++ -std=c++17 -Wall -Wextra -Isrc test/host/host_tests.cpp src/core/*.cpp src/control/*.cpp,
//       src/scan/*.cpp src/io/CloudExporter.cpp src/io/PointFrame.cpp -o host_tests && ./host_tests
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>

#include "config.h"
#include "control/MotorControl.h"
#include "core/Geometry.h"
#include "core/PointCloud.h"
#include "core/RotorTracker.h"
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
static void testRotor() {
  printf("[rotor tracker]\n");
  RotorTracker t;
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

// ---- test 3: motor controller against a first-order plant --------------------------------------
static void testMotor() {
  printf("[motor control]\n");
  MotorParams mp;
  mp.kp = cfg::kKp; mp.ki = cfg::kKi; mp.ffDutyPerRpm = cfg::kFfDutyPerRpm;
  RotorTracker trk;
  MotorControl mc(mp, 120.f);
  const float tau = 0.6f, gain = 160.f;  // plant: 160 RPM at 100 % duty (differs from the FF model)
  float rpm = 0.f, phase = 0.f;
  int64_t now = 0;
  mc.enable(true, now);
  bool newSample = false;
  for (; now < 40000000; now += 1000) {
    float duty = mc.duty();
    const float target = (duty < 0.2f) ? 0.f : gain * duty;  // dead-band: stalls below 20 %
    rpm += (target - rpm) * (1e-3f / tau);
    phase += rpm / 60.f * 1e-3f;  // revolutions
    if (phase >= 0.5f) {
      phase -= 0.5f;
      PulseResult r = trk.onRawPulse(now);
      newSample = r.accepted;
    }
    trk.update(now);
    mc.tick(now, trk.rpmValid(now), trk.rpmFiltered(), newSample);
    newSample = false;
    if (now == 20000000) mc.setTarget(80.f);
  }
  CHECK(trk.locked(), "locked");
  CHECK(mc.state() == MotorControl::State::Run, "state %s", MotorControl::stateName(mc.state()));
  CHECK(fabsf(trk.rpmFiltered() - 80.f) < 3.f, "final rpm %f", trk.rpmFiltered());
  printf("  final rpm %.2f duty %.3f\n", trk.rpmFiltered(), mc.duty());
  // stall fault: no pulses at all
  MotorControl dead(mp, 100.f);
  dead.enable(true, 0);
  for (int64_t t = 0; t < 20000000; t += 1000) dead.tick(t, false, 0.f, false);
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
  StatusSnapshot s;
  s.motorState = "RUN"; s.scanState = "SCANNING"; s.tof[0].online = true; s.tof[0].hasAngle = true; s.tof[0].azDeg = 10.f;
  char sb[640];
  n = formatStatusLine(s, sb, sizeof sb);
  CHECK(n > 0 && sb[n - 1] == '\n', "status line");
  CHECK(countFields(sb, n) == kStatusLineFields, "status fields %d", countFields(sb, n));
  CHECK(formatStatusLine(s, sb, 100) == 0, "status overflow");
}

static void testEndToEnd(bool startOnOddPulse) {
  printf("[end to end, first pulse %s]\n", startOnOddPulse ? "on the other magnet" : "on magnet 0");
  const float rpm = 100.f, omega = rpm * 6.f;  // deg/s
  const float xmin = -1.0f, xmax = 3.0f, ymin = -1.5f, ymax = 1.5f;  // room, axis at the origin
  GeometryParams g;
  g.axisPos = {0.f, 0.f, 0.1f};
  g.radialM[0] = g.radialM[1] = 0.f;
  RotorTracker trk;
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
  int64_t nextStatus = 0;

  // truth: sensor A azimuth is (a0 + omega t). Pulses happen when a == 0 or 180 (mod 360).
  float a0 = startOnOddPulse ? 180.f - 20.f : 360.f - 20.f;  // 20 deg before the first pulse
  const int64_t dtUs = 100;
  int64_t nextA = 0, nextB = 5000;
  float lastPhase180 = fmodf(a0, 180.f);
  int pulseNo = 0;
  elev.begin(0);
  bool started = false;
  int64_t tNow = 0;
  const int64_t periodUs = 33000, budget = 33000;
  for (tNow = 0; tNow < 60000000; tNow += dtUs) {
    const float aTrue = a0 + omega * (float)tNow * 1e-6f;
    const float ph = fmodf(aTrue, 180.f);
    if (ph < lastPhase180) {  // magnet passed the reed
      PulseResult r = trk.onRawPulse(tNow);
      for (int k = 0; k < r.nEvents; ++k) eng.onPulse(r.events[k]);
      if (pulseNo == 0) {
        // first slot parity decides which half the firmware assumes; align via heading flip
        const bool trueIsParity1 = fmodf(aTrue, 360.f) > 90.f && fmodf(aTrue, 360.f) < 270.f;
        if (trueIsParity1) eng.flipHeading();
      }
      pulseNo++;
    }
    lastPhase180 = ph;
    trk.update(tNow);
    elev.update(tNow);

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
    const float dxm = fminf(fabsf(p.x - xmin), fabsf(p.x - xmax));
    const float dym = fminf(fabsf(p.y - ymin), fabsf(p.y - ymax));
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
    if (fabsf(p.elDeg - expEl) > 0.5f) bad++;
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
  CHECK(maxGap <= 27.f, "gap %f", maxGap);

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

int main() {
  testParser();
  testTextStream();
  testRotor();
  testGeometry();
  testMotor();
  testEndToEnd(false);
  testEndToEnd(true);
  printf(g_fail ? "\n%d CHECK(S) FAILED\n" : "\nALL TESTS PASSED\n", g_fail);
  return g_fail ? 1 : 0;
}
