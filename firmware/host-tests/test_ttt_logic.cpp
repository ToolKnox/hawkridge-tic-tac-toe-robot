// Host unit tests for ttt_logic.h (native g++, no board). docs/firmware-spec.md section 12.
// Copyright (c) 2026 Hawkridge. MIT licence, see firmware/LICENSE.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include <set>
#include <string>
#include <vector>

#include "ttt_logic.h"

using namespace ttt;

static int checks = 0, failed = 0;
#define CHECK(c)                                          \
  do {                                                    \
    checks++;                                             \
    if (!(c)) {                                           \
      failed++;                                           \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
    }                                                     \
  } while (0)
#define CHECK_STR(a, b)                                                                     \
  do {                                                                                      \
    checks++;                                                                               \
    std::string _a = (a), _b = (b);                                                         \
    if (_a != _b) {                                                                         \
      failed++;                                                                             \
      printf("FAIL %s:%d: \"%s\" != \"%s\"\n", __FILE__, __LINE__, _a.c_str(), _b.c_str()); \
    }                                                                                       \
  } while (0)
#define CHECK_PREFIX(a, p) CHECK(std::string(a).compare(0, strlen(p), p) == 0)
#define CHECK_NEAR(a, b, e)                                                                                     \
  do {                                                                                                          \
    checks++;                                                                                                   \
    double _a = (a), _b = (b);                                                                                  \
    if (!(fabs(_a - _b) <= (e))) {                                                                              \
      failed++;                                                                                                 \
      printf("FAIL %s:%d: %s = %.4f, want %.4f +- %.4f\n", __FILE__, __LINE__, #a, _a, _b, (double)(e));       \
    }                                                                                                           \
  } while (0)

static bool has(const std::string& s, const char* p) { return s.find(p) != std::string::npos; }

struct Pose {
  uint32_t t;
  float x, y, q1, q2;
  bool pen;
  uint16_t us[3];
  bool pulses;
};

// A robot with a clock, a servo rail and a keypad; step() runs the 5 ms loop and keeps the last outputs.
struct Sim {
  Robot r;
  uint32_t now;
  uint32_t railMv;
  uint16_t keys = 0;
  Outputs o;
  std::vector<std::string> events;
  std::vector<Pose> trace;
  bool tracing = false;
  explicit Sim(uint32_t t0 = 1000, uint32_t rail = 5000, uint32_t seed = 12345) : now(t0), railMv(rail) {
    r.begin(now, seed);
    tick();
  }
  void tick() {
    Inputs in;
    in.keyMask = keys;
    in.vservoPinMv = (uint16_t)(railMv / 2);
    o = r.tick(now, in);
    if (r.event()) { events.push_back(r.event()); r.clearEvent(); }
    if (tracing) {
      Pose p = {now, r.x(), r.y(), r.q(0), r.q(1), r.penDown(), {o.us[0], o.us[1], o.us[2]}, o.pulses};
      if (trace.empty() || trace.back().x != p.x || trace.back().y != p.y || trace.back().pen != p.pen ||
          memcmp(trace.back().us, p.us, sizeof(p.us)) || trace.back().pulses != p.pulses)
        trace.push_back(p);
    }
  }
  void step(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += TICK_MS) {
      now += TICK_MS;
      tick();
    }
  }
  std::string cmd(const char* c) { return r.exec(now, c, SRC_CONSOLE); }
  std::string api(const char* path, const char* q = "") { return r.api(now, path, q); }
  bool runJob(uint32_t maxMs = 200000) {
    for (uint32_t t = 0; t < maxMs; t += TICK_MS) {
      if (r.jobKind() == J_NONE) return true;
      step(TICK_MS);
    }
    return false;
  }
  void press(int idx, uint32_t ms = 60) {
    keys = (uint16_t)(1u << idx);
    step(ms);
    keys = 0;
    step(40);
  }
  void powerOn() { step(1100); }
  bool sawEvent(const char* p) const {
    for (size_t i = 0; i < events.size(); i++)
      if (has(events[i], p)) return true;
    return false;
  }
};

static const int K_STAR = 9, K_ZERO = 10, K_HASH = 11;  // raw scan index of * 0 # (row 4)

static void parkUs(const Settings& s, uint16_t us[3]) {
  float a, b;
  ik(PARK_X, PARK_Y, a, b);
  us[SH] = clampUs(jointUs(s, SH, a));
  us[EL] = clampUs(jointUs(s, EL, b));
  us[PEN] = s.penUpUs;
}

// ---------------------------------------------------------------- kinematics

static void test_kinematics() {
  Settings s = defaultSettings();
  const float h = drawHalf();
  CHECK_NEAR(h, 48.0, 1e-6);
  double worst = 0;
  int n = 0, bad = 0;
  for (float x = -h; x <= h + 1e-3f; x += 1.0f)
    for (float y = GRID_CY - h; y <= GRID_CY + h + 1e-3f; y += 1.0f) {
      float a, b, fx, fy;
      n++;
      if (!ik(x, y, a, b) || !inWindow(s, a, b)) { bad++; continue; }
      fk(a, b, fx, fy);
      double e = hypot(fx - x, fy - y);
      if (e > worst) worst = e;
    }
  CHECK(n == 97 * 97);
  CHECK(bad == 0);
  CHECK(worst < 0.01);
  printf("  IK/FK round trip: %d points on a 1 mm grid, worst %.5f mm\n", n, worst);
  // park and the calibration marks are reachable
  CHECK(reachable(s, PARK_X, PARK_Y));
  for (int m = 0; m < 3; m++) CHECK(reachable(s, CAL_MARKS[m][0], CAL_MARKS[m][1]));
  // the elbow branch: q2 positive; mark joint angles from the design report (q1 -7.1/61.5/53.1, q2 128.6/104.7/61.9)
  const float want[3][2] = {{-7.1f, 128.6f}, {61.5f, 104.7f}, {53.1f, 61.9f}};
  for (int m = 0; m < 3; m++) {
    float a = 0, b = 0;
    ik(CAL_MARKS[m][0], CAL_MARKS[m][1], a, b);
    CHECK_NEAR(a, want[m][0], 0.06);
    CHECK_NEAR(b, want[m][1], 0.06);
  }
  // servo angle ranges sampled like cad/kin.py (3 mm grid + park + marks + park-to-corner lines) == spec section 3
  float s1lo = 1e9f, s1hi = -1e9f, s2lo = 1e9f, s2hi = -1e9f;
  std::vector<std::pair<float, float> > pts;
  int nx = (int)lroundf(2 * h / 3.0f);
  for (int i = 0; i <= nx; i++)
    for (int j = 0; j <= nx; j++) pts.push_back(std::make_pair(-h + 2 * h * i / nx, GRID_CY - h + 2 * h * j / nx));
  pts.push_back(std::make_pair(PARK_X, PARK_Y));
  for (int m = 0; m < 3; m++) pts.push_back(std::make_pair(CAL_MARKS[m][0], CAL_MARKS[m][1]));
  const float cx[4] = {-h, h, -h, h}, cy[4] = {GRID_CY - h, GRID_CY - h, GRID_CY + h, GRID_CY + h};
  for (int c = 0; c < 4; c++)
    for (int k = 1; k < 20; k++)
      pts.push_back(std::make_pair(PARK_X + (cx[c] - PARK_X) * k / 20, PARK_Y + (cy[c] - PARK_Y) * k / 20));
  for (size_t i = 0; i < pts.size(); i++) {
    float a = 0, b = 0;
    CHECK(ik(pts[i].first, pts[i].second, a, b));
    float s1 = a + 90 - Q1_MID, s2 = b + 90 - Q2_MID;
    s1lo = fminf(s1lo, s1); s1hi = fmaxf(s1hi, s1); s2lo = fminf(s2lo, s2); s2hi = fmaxf(s2hi, s2);
  }
  CHECK_NEAR(s1lo, 39.3, 0.06); CHECK_NEAR(s1hi, 141.4, 0.06);
  CHECK_NEAR(s2lo, 40.5, 0.06); CHECK_NEAR(s2hi, 140.2, 0.06);
  printf("  servo angles shoulder %.1f..%.1f elbow %.1f..%.1f (spec 39.3..141.4 / 40.5..140.2)\n", s1lo, s1hi, s2lo,
         s2hi);
  // nominal map: 1500 us at Q_MID, 1000/180 us per degree, window Q_MID +- 80
  CHECK_NEAR(jointUs(s, SH, Q1_MID), 1500, 1e-3);
  CHECK_NEAR(jointUs(s, EL, Q2_MID + 90), 2000, 1e-3);
  CHECK(inWindow(s, Q1_MID + 80, Q2_MID - 80));
  CHECK(!inWindow(s, Q1_MID + 80.5f, Q2_MID));
  CHECK(!inWindow(s, Q1_MID, Q2_MID - 80.5f));
  s.dir[0] = -1;
  CHECK_NEAR(jointUs(s, SH, Q1_MID + 9), 1450, 1e-3);
  // cell layout: key 1 = far row on the player's left (+x), key 9 = near row, player's right
  float x, y;
  cellCentre(0, x, y); CHECK_NEAR(x, 30, 0); CHECK_NEAR(y, 73, 0);
  cellCentre(4, x, y); CHECK_NEAR(x, 0, 0); CHECK_NEAR(y, 103, 0);
  cellCentre(8, x, y); CHECK_NEAR(x, -30, 0); CHECK_NEAR(y, 133, 0);
  CHECK(fabsf(clampUs(400) - 500) < 1 && clampUs(3000) == 2500 && clampUs(1500.4f) == 1500);
  CHECK(dutyFromUs(1500) == 1229 && dutyFromUs(500) == 410 && dutyFromUs(2500) == 2048);
}

// ---------------------------------------------------------------- planner + pre-check

static void test_precheck() {
  Settings s = defaultSettings();
  char why[96];
  Job j;
  j.clear(); addGrid(j); addPark(j);
  CHECK(precheck(s, PARK_X, PARK_Y, j, why, sizeof(why)));
  j.clear(); j.go(60, 103, false);
  CHECK(!precheck(s, PARK_X, PARK_Y, j, why, sizeof(why)) && has(why, "outside the draw area"));
  j.clear(); j.go(-45, 60, false); j.go(PARK_X, PARK_Y, true);  // pen down towards the park point
  CHECK(!precheck(s, PARK_X, PARK_Y, j, why, sizeof(why)) && has(why, "pen down outside"));
  j.clear(); for (int m = 0; m < 3; m++) j.go(CAL_MARKS[m][0], CAL_MARKS[m][1], true);
  CHECK(precheck(s, 0, 103, j, why, sizeof(why)));
  // a calibrated map that pushes the shoulder pulse past 2500 us for q1 > 66.7 deg: the stroke is refused whole
  s.calibrated = 1; s.k[0] = 15; s.c[0] = 1500; s.k[1] = 5.5f; s.c[1] = 1000;
  j.clear(); j.stroke(40, 60, -40, 150);
  CHECK(!precheck(s, PARK_X, PARK_Y, j, why, sizeof(why)) && has(why, "servo window"));
  // only the middle of a stroke leaves the window (the chord y = 55 passes 55 mm from the shoulder, q2 142 deg):
  // the end points pass, the interpolated points do not
  s = defaultSettings();
  s.calibrated = 1; s.k[0] = US_PER_DEG; s.c[0] = 1500 - US_PER_DEG * Q1_MID; s.k[1] = 10; s.c[1] = 1150;
  CHECK(reachable(s, -48, 55) && reachable(s, 48, 55) && !reachable(s, 0, 55));
  j.clear(); j.stroke(-48, 55, 48, 55);
  CHECK(!precheck(s, 0, 103, j, why, sizeof(why)) && has(why, "servo window"));
  // too many ops
  j.clear(); for (int i = 0; i < JOB_OPS + 1; i++) j.go(0, 103, false);
  CHECK(j.overflow && !precheck(defaultSettings(), 0, 103, j, why, sizeof(why)));
  // marks and lines
  j.clear(); addGrid(j);
  CHECK(j.n == 8);
  for (int i = 0; i < 8; i += 2) {
    const Op &a = j.ops[i], &b = j.ops[i + 1];
    CHECK(!a.pen && b.pen);
    bool vert = fabsf(a.x - b.x) < 1e-6f, horiz = fabsf(a.y - b.y) < 1e-6f;
    CHECK(vert != horiz);
    if (vert) CHECK(fabsf(fabsf(a.x) - 15) < 1e-6f && fminf(a.y, b.y) == 58 && fmaxf(a.y, b.y) == 148);
    else CHECK((fabsf(a.y - 88) < 1e-6f || fabsf(a.y - 118) < 1e-6f) && fminf(a.x, b.x) == -45 && fmaxf(a.x, b.x) == 45);
  }
  j.clear(); addX(j, 4);
  CHECK(j.n == 4 && j.ops[0].x == -9 && j.ops[0].y == 94 && j.ops[1].x == 9 && j.ops[1].y == 112 && j.ops[1].pen);
  CHECK(j.ops[2].x == -9 && j.ops[2].y == 112 && j.ops[3].x == 9 && j.ops[3].y == 94);
  j.clear(); addO(j, 4);
  CHECK(j.n == 1 + O_SEGMENTS && !j.ops[0].pen && j.ops[0].x == 9 && j.ops[0].y == 103);
  CHECK(j.ops[O_SEGMENTS].x == 9 && j.ops[O_SEGMENTS].y == 103);  // closed, starts and ends at angle 0
  for (int k = 1; k <= O_SEGMENTS; k++) {
    CHECK(j.ops[k].pen);
    CHECK_NEAR(hypot(j.ops[k].x, j.ops[k].y - 103), 9.0, 1e-4);
  }
  float x0, y0, x1, y1;
  winLineEnds(0, x0, y0, x1, y1);  // cells 0,1,2: (30,73) .. (-30,73)
  CHECK_NEAR(x0, 34, 1e-5); CHECK_NEAR(y0, 73, 1e-5); CHECK_NEAR(x1, -34, 1e-5); CHECK_NEAR(y1, 73, 1e-5);
  winLineEnds(6, x0, y0, x1, y1);  // diagonal 0,4,8: (30,73) .. (-30,133)
  CHECK_NEAR(x0, 30 + 4 / sqrt(2.0), 1e-4); CHECK_NEAR(y0, 73 - 4 / sqrt(2.0), 1e-4);
  CHECK_NEAR(x1, -30 - 4 / sqrt(2.0), 1e-4); CHECK_NEAR(y1, 133 + 4 / sqrt(2.0), 1e-4);
  for (int l = 0; l < 8; l++) {
    winLineEnds(l, x0, y0, x1, y1);
    CHECK(inDrawRect(x0, y0) && inDrawRect(x1, y1));
  }
}

// Distance of p from segment a-b.
static double segDist(double px, double py, double ax, double ay, double bx, double by) {
  double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
  double t = l2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0;
  t = t < 0 ? 0 : t > 1 ? 1 : t;
  return hypot(px - ax - t * dx, py - ay - t * dy);
}

static void test_motion() {
  Sim m;
  m.powerOn();
  CHECK(m.r.powered());
  // grid test job, traced
  m.step(600);
  m.tracing = true;
  CHECK_STR(m.cmd("grid"), "OK grid (test, the game is unchanged)");
  CHECK(m.runJob());
  m.tracing = false;
  const std::vector<Pose>& t = m.trace;
  CHECK(t.size() > 400);
  Job g;
  addGrid(g);
  double worstLine = 0, worstDown = 0, worstUp = 0, worstRate = 0;
  int downFrames = 0, phase = -1;
  for (size_t i = 1; i < t.size(); i++) {
    const Pose &a = t[i - 1], &b = t[i];
    double d = hypot(b.x - a.x, b.y - a.y);
    double dq = fmax(fabs(b.q1 - a.q1), fabs(b.q2 - a.q2));
    if (dq > worstRate) worstRate = dq;
    if (d > 0) {  // the point moves only on the 20 ms frames
      if (phase < 0) phase = (int)(b.t % FRAME_MS);
      CHECK((int)(b.t % FRAME_MS) == phase);
    }
    if (b.pen && a.pen && d > 0) {
      downFrames++;
      if (d > worstDown) worstDown = d;
      CHECK(inDrawRect(b.x, b.y));
      double best = 1e9;
      for (int k = 0; k < 8; k += 2)
        best = fmin(best, segDist(b.x, b.y, g.ops[k].x, g.ops[k].y, g.ops[k + 1].x, g.ops[k + 1].y));
      if (best > worstLine) worstLine = best;
    } else if (!b.pen && !a.pen && d > worstUp) {
      worstUp = d;
    }
  }
  CHECK(worstDown <= 0.8 + 1e-4);  // draw 40 mm/s x 20 ms
  CHECK(worstUp <= 1.6 + 1e-4 && worstUp > 1.59);  // travel 80 mm/s x 20 ms
  CHECK(worstRate <= 3.6 + 1e-3);  // 180 deg/s x 20 ms
  CHECK(worstLine < 0.01);
  // 4 strokes x 90 mm at 0.8 mm per frame = 450 frames
  CHECK(downFrames >= 450 && downFrames <= 456);
  printf("  grid: %zu poses, %d pen-down frames, step down %.3f / up %.3f mm, joint step %.3f deg, line dev %.5f mm\n",
         t.size(), downFrames, worstDown, worstUp, worstRate, worstLine);
  // pen settle: after every pen change the point does not move for pen_ms (250 ms)
  int changes = 0;
  for (size_t i = 1; i < t.size(); i++) {
    if (t[i].pen == t[i - 1].pen) continue;
    changes++;
    for (size_t k = i + 1; k < t.size() && t[k].t - t[i].t < 250; k++)
      CHECK(t[k].x == t[i].x && t[k].y == t[i].y);
    size_t k = i + 1;
    while (k < t.size() && t[k].x == t[i].x && t[k].y == t[i].y && t[k].pen == t[i].pen) k++;
    if (k < t.size()) CHECK(t[k].t - t[i].t >= 250 && t[k].t - t[i].t <= 270);
  }
  CHECK(changes == 8);
  CHECK(isPark(m.r.x(), m.r.y()) && !m.r.penDown());
  // faster settings: pen-down advance capped at MAX_STEP_MM, travel 150 mm/s limited by the joint rate
  CHECK_STR(m.cmd("set draw_speed 80"), "OK draw_speed=80");
  CHECK_STR(m.cmd("set travel_speed 150"), "OK travel_speed=150");
  m.trace.clear();
  m.tracing = true;
  CHECK_PREFIX(m.cmd("square"), "OK square");
  CHECK(m.runJob());
  m.tracing = false;
  worstDown = worstUp = worstRate = 0;
  for (size_t i = 1; i < m.trace.size(); i++) {
    const Pose &a = m.trace[i - 1], &b = m.trace[i];
    double d = hypot(b.x - a.x, b.y - a.y);
    worstRate = fmax(worstRate, fmax(fabs(b.q1 - a.q1), fabs(b.q2 - a.q2)));
    if (a.pen && b.pen) worstDown = fmax(worstDown, d);
    if (!a.pen && !b.pen) worstUp = fmax(worstUp, d);
  }
  CHECK(worstDown <= MAX_STEP_MM + 1e-4 && worstDown > 0.99);
  CHECK(worstUp <= 3.0 + 1e-4 && worstUp > 2.99);
  CHECK(worstRate <= 3.6 + 1e-3);
  printf("  fast square: step down %.3f / up %.3f mm, joint step %.3f deg\n", worstDown, worstUp, worstRate);
  // the joint rate limiter (lowered to 40 deg/s: 0.8 deg per frame) shortens the advance, the path stays straight
  Sim jr;
  jr.powerOn();
  jr.r.setJointRate(40);
  jr.cmd("set travel_speed 150");
  jr.tracing = true;
  CHECK_PREFIX(jr.cmd("square"), "OK square");
  CHECK(jr.runJob(400000));
  jr.tracing = false;
  double jrRate = 0, jrDev = 0;
  for (size_t i = 1; i < jr.trace.size(); i++) {
    const Pose &a = jr.trace[i - 1], &b = jr.trace[i];
    jrRate = fmax(jrRate, fmax(fabs(b.q1 - a.q1), fabs(b.q2 - a.q2)));
    if (a.pen && b.pen) {
      const float h = SQUARE_HALF;
      double d = fmin(fmin(segDist(b.x, b.y, -h, GRID_CY - h, h, GRID_CY - h), segDist(b.x, b.y, h, GRID_CY - h, h, GRID_CY + h)),
                      fmin(segDist(b.x, b.y, h, GRID_CY + h, -h, GRID_CY + h), segDist(b.x, b.y, -h, GRID_CY + h, -h, GRID_CY - h)));
      jrDev = fmax(jrDev, d);
    }
  }
  CHECK(jrRate <= 0.8 + 1e-3 && jrRate > 0.75);
  CHECK(jrDev < 0.01);
  CHECK(isPark(jr.r.x(), jr.r.y()));
  printf("  rate limit at 40 deg/s: joint step %.3f deg, line dev %.5f mm\n", jrRate, jrDev);
  // refused stroke: nothing moves
  Sim w;
  w.powerOn();
  Settings s = defaultSettings();
  s.calibrated = 1; s.k[0] = 15; s.c[0] = 1500; s.k[1] = 5.5f; s.c[1] = 1000;
  CHECK(w.r.loadSettings(s));
  w.step(5);
  uint16_t before[3];
  memcpy(before, w.o.us, sizeof(before));
  std::string r = w.cmd("grid");
  CHECK(has(r, "ERR outside the servo window"));
  w.step(500);
  CHECK(w.r.jobKind() == J_NONE && !memcmp(before, w.o.us, sizeof(before)));
  CHECK(w.sawEvent("servo window"));
}

// ---------------------------------------------------------------- game

static int games = 0, robotWins = 0, draws = 0, playerWins = 0;

static void explore(uint8_t b[9], uint8_t toMove, uint8_t robot) {
  uint8_t w = winner(b);
  if (w || boardFull(b)) {
    games++;
    if (w == robot) robotWins++;
    else if (w) playerWins++;
    else draws++;
    return;
  }
  if (toMove == robot) {
    uint8_t best[9];
    int n = bestMoves(b, robot, best);
    for (int k = 0; k < n; k++) {
      b[best[k]] = robot;
      explore(b, (uint8_t)(3 - toMove), robot);
      b[best[k]] = EMPTY;
    }
  } else {
    for (int i = 0; i < 9; i++) {
      if (b[i]) continue;
      b[i] = toMove;
      explore(b, (uint8_t)(3 - toMove), robot);
      b[i] = EMPTY;
    }
  }
}

static int selfGames = 0, selfNonDraws = 0;
static void selfPlay(uint8_t b[9], uint8_t toMove) {
  if (winner(b) || boardFull(b)) { selfGames++; if (winner(b)) selfNonDraws++; return; }
  uint8_t best[9];
  int n = bestMoves(b, toMove, best);
  for (int k = 0; k < n; k++) {
    b[best[k]] = toMove;
    selfPlay(b, (uint8_t)(3 - toMove));
    b[best[k]] = EMPTY;
  }
}

static void test_game() {
  uint8_t b[9] = {0};
  CHECK(winner(b) == EMPTY && winLine(b) < 0 && !boardFull(b));
  for (int l = 0; l < 8; l++) {
    uint8_t c[9] = {0};
    for (int k = 0; k < 3; k++) c[LINES[l][k]] = PO;
    CHECK(winner(c) == PO && winLine(c) == l);
  }
  // exhaustive: every player move sequence, every tie choice of the robot, robot second and robot first
  explore(b, PX, PO);
  int g2 = games, w2 = robotWins, d2 = draws, p2 = playerWins;
  games = robotWins = draws = playerWins = 0;
  explore(b, PX, PX);
  CHECK(p2 == 0 && playerWins == 0);
  CHECK(g2 > 1000 && games > 1000);
  printf("  minimax exhaustive: robot second %d games (%d robot wins, %d draws, %d player wins); robot first %d games "
         "(%d / %d / %d)\n", g2, w2, d2, p2, games, robotWins, draws, playerWins);
  // against itself: always a draw (every tie choice)
  selfPlay(b, PX);
  CHECK(selfGames > 100 && selfNonDraws == 0);
  printf("  self play: %d games, %d not drawn\n", selfGames, selfNonDraws);
  // takes an immediate win (and prefers it over blocking)
  uint8_t c[9] = {PO, PO, 0, PX, PX, 0, PX, 0, 0};
  uint8_t best[9];
  int score;
  int n = bestMoves(c, PO, best, &score);
  CHECK(n == 1 && best[0] == 2 && score == 9);
  // blocks an immediate loss
  uint8_t d[9] = {PX, PX, 0, 0, PO, 0, 0, 0, 0};
  n = bestMoves(d, PO, best, &score);
  CHECK(n == 1 && best[0] == 2);
  // a lost position: the loss comes as late as possible (depth - 10)
  uint8_t e[9] = {PX, 0, 0, 0, PO, 0, 0, 0, PX};
  n = bestMoves(e, PO, best, &score);
  CHECK(score == 0 && n == 4);  // the edges hold the draw; corners lose
  for (int k = 0; k < n; k++) CHECK(best[k] == 1 || best[k] == 3 || best[k] == 5 || best[k] == 7);
  // tie breaking
  uint32_t rng = 7;
  std::set<int> seen;
  for (int i = 0; i < 300; i++) seen.insert(chooseMove(b, PX, false, true, rng));
  CHECK(seen.size() == 9);  // from the empty board every move draws
  for (int i = 0; i < 20; i++) CHECK(chooseMove(b, PX, false, false, rng) == 0);
  // easy: about 30 % random moves; perfect never misses the win
  int miss = 0;
  for (int i = 0; i < 20000; i++) miss += chooseMove(c, PO, true, true, rng) != 2;
  double frac = miss / 20000.0, want = 0.30 * 3 / 4;  // 4 legal moves, 3 of them miss
  CHECK(fabs(frac - want) < 0.015);
  for (int i = 0; i < 2000; i++) CHECK(chooseMove(c, PO, false, true, rng) == 2);
  printf("  easy mode: %.3f of moves miss the win (expected %.3f)\n", frac, want);
}

// ---------------------------------------------------------------- keypad

static void test_keypad() {
  Keypad k;
  uint32_t t = 100;
  CHECK(k.feed(t, 0) == -1);
  // bouncing press of key 5 (raw 4): contact chatter for 5 ms, then held
  int got = -1;
  uint32_t at = 0;
  for (int i = 0; i < 40 && got < 0; i++) {
    t += 5;
    uint16_t m = (i == 1 || i == 3) ? 0 : (1u << 4);
    if (i == 0) m = 1u << 4;
    int v = k.feed(t, m);
    if (v >= 0) { got = v; at = t; }
  }
  CHECK(got == 4);
  CHECK(at == 125 + 30);  // stable from the 5th scan (t = 125), accepted 30 ms later
  // held: no repeat
  for (int i = 0; i < 100; i++) CHECK(k.feed(t += 5, 1u << 4) == -1);
  // release, then a 25 ms glitch is ignored
  for (int i = 0; i < 10; i++) CHECK(k.feed(t += 5, 0) == -1);
  for (int i = 0; i < 5; i++) CHECK(k.feed(t += 5, 1u << 7) == -1);
  for (int i = 0; i < 10; i++) CHECK(k.feed(t += 5, 0) == -1);
  // 30 ms exactly: accepted on the scan 30 ms after the first stable one
  CHECK(k.feed(t += 5, 1u << 7) == -1);
  for (int i = 0; i < 5; i++) CHECK(k.feed(t += 5, 1u << 7) == -1);
  CHECK(k.feed(t += 5, 1u << 7) == 7);
  for (int i = 0; i < 10; i++) k.feed(t += 5, 0);
  // two keys: never a key, however long
  for (int i = 0; i < 40; i++) CHECK(k.feed(t += 5, (1u << 1) | (1u << 2)) == -1);
  // then one of them released: the remaining key counts only after its own 30 ms
  int v = -1;
  uint32_t t1 = t + 5;
  for (int i = 0; i < 10 && v < 0; i++) v = k.feed(t += 5, 1u << 2);
  CHECK(v == 2 && t - t1 == 30);
  // bits above the 12 keys are ignored
  for (int i = 0; i < 10; i++) k.feed(t += 5, 0);
  for (int i = 0; i < 10; i++) CHECK(k.feed(t += 5, 0xf000) == -1);
  // key map
  CHECK(validKpMap(KP_MAP_DEF) && validKpMap("#0*987654321") && !validKpMap("12345678*0#") &&
        !validKpMap("123456789*0*") && !validKpMap("113456789*0#"));
  Sim s;
  s.powerOn();
  CHECK_STR(s.cmd("keys"), "OK keys test for 20 s: press each key, the row and column are printed");
  s.press(5);
  CHECK(s.sawEvent("key row 2 column 3 = 6"));
  s.press(K_HASH);
  CHECK(s.sawEvent("key row 4 column 3 = #"));
  CHECK(s.r.phase() == PH_IDLE);  // keys only print during the test
  s.step(KEYS_TEST_MS);
  CHECK(!s.r.keysTest() && s.sawEvent("keys test ended"));
  CHECK_STR(s.cmd("set kp_map #0*987654321"), "OK kp_map=#0*987654321");
  s.events.clear();
  s.press(0);  // raw row 1 column 1 is now '#'
  CHECK(s.sawEvent("key #:"));
}

// ---------------------------------------------------------------- game flow on the robot

static void play(Sim& s, int key) {
  s.press(key - 1);
  CHECK(s.runJob());
}

static void test_flow() {
  Sim s;
  CHECK_STR(s.r.stateName(), "BOOT");
  CHECK(!s.o.pulses);
  s.step(990);
  CHECK(!s.o.pulses);  // servo rail must stay >= 4.5 V for 1 s first
  s.step(30);
  CHECK(s.o.pulses);
  CHECK_STR(s.r.stateName(), "PARKED_IDLE");
  uint16_t pk[3];
  parkUs(s.r.settings(), pk);
  CHECK(!memcmp(s.o.us, pk, sizeof(pk)));  // first pulses: pen up, arm at the park point
  CHECK(s.o.r == 40 && s.o.g == 40 && s.o.b == 40);
  // keys 1-9 before a game do nothing
  s.press(4);
  CHECK(s.r.jobKind() == J_NONE && s.sawEvent("ERR no game"));
  // * once: new card (blue), arm already parked
  s.press(K_STAR);
  CHECK_STR(s.r.stateName(), "NEW_CARD");
  CHECK(s.o.b == 255 && s.o.r == 0 && s.o.g == 0);
  // * again: grid
  s.press(K_STAR, 40);
  CHECK_STR(s.r.stateName(), "DRAW_GRID");
  CHECK(s.o.r == 128 && s.o.b == 255);
  // keys during drawing are ignored
  s.press(4);
  s.press(K_HASH);
  CHECK(s.r.jobKind() == J_GRID);
  CHECK(s.runJob());
  CHECK_STR(s.r.stateName(), "PLAYER_TURN");
  CHECK(s.o.r == 255 && s.o.g == 140 && s.o.b == 0);
  CHECK(s.r.moves() == 0 && s.r.robotPiece() == PO);
  // player 5 (centre): the arm waits 700 ms (hand away), then draws X, then the robot's O, then parks
  s.keys = 1u << 4;
  s.step(35);  // accepted after 30 ms of debounce
  s.keys = 0;
  CHECK(s.r.jobKind() == J_TURN);
  CHECK(s.r.board()[4] == PX);
  uint32_t t0 = s.now;
  float x0 = s.r.x(), y0 = s.r.y();
  while (s.r.x() == x0 && s.r.y() == y0 && s.now - t0 < 2000) s.step(5);
  CHECK(s.now - t0 >= 700 && s.now - t0 <= 725);
  CHECK(s.runJob());
  int robotCell = -1;
  for (int i = 0; i < 9; i++)
    if (s.r.board()[i] == PO) robotCell = i;
  CHECK(robotCell == 0 || robotCell == 2 || robotCell == 6 || robotCell == 8);  // only corners hold the draw
  CHECK(s.r.moves() == 2 && isPark(s.r.x(), s.r.y()));
  // occupied cell: red blink, ignored
  s.press(4);
  CHECK(s.o.r == 255 || s.r.jobKind() == J_NONE);
  CHECK(s.sawEvent("key 5: ERR occupied") && s.r.moves() == 2);
  s.step(200);
  CHECK(s.r.jobKind() == J_NONE);
  // `#` after the first move
  CHECK_STR(s.cmd("first"), "ERR only before the first move");
  // play to the end: the robot never loses; with this deterministic robot play a full game
  int guard = 0;
  while (s.r.phase() == PH_PLAY && guard++ < 6) {
    int k = -1;
    for (int i = 0; i < 9 && k < 0; i++)
      if (!s.r.board()[i]) k = i;
    play(s, k + 1);
  }
  CHECK(s.r.phase() == PH_OVER);
  CHECK(s.r.result() == R_ROBOT || s.r.result() == R_DRAW);
  CHECK_STR(s.r.stateName(), "GAME_OVER");
  if (s.r.result() == R_ROBOT) CHECK(s.o.g == 255 && s.o.r == 0 && s.sawEvent("game over: robot wins"));
  else CHECK(s.o.r == 255 && s.o.g == 255 && s.o.b == 255 && s.sawEvent("game over: draw"));
  s.press(0);
  CHECK(s.sawEvent("ERR game over"));

  // robot first with # during NEW_CARD: the grid job also draws the robot's X
  Sim f(1000, 5000, 99);
  f.powerOn();
  f.press(K_STAR);
  f.press(K_HASH);
  CHECK(f.sawEvent("key #: OK the robot starts after the grid"));
  f.press(K_STAR, 40);
  CHECK(f.r.jobKind() == J_GRID && f.r.robotPiece() == PX && f.r.moves() == 1);
  CHECK(f.runJob());
  CHECK_STR(f.r.stateName(), "PLAYER_TURN");
  // robot first with # after the grid
  Sim h(1000, 5000, 5);
  h.powerOn();
  CHECK_PREFIX(h.cmd("new"), "OK new card");
  CHECK_PREFIX(h.cmd("new"), "OK grid");
  CHECK(h.runJob());
  CHECK_PREFIX(h.cmd("first"), "OK robot plays X in");
  CHECK(h.r.jobKind() == J_TURN && h.r.robotPiece() == PX);
  CHECK(h.runJob());
  CHECK_STR(h.cmd("first"), "ERR only before the first move");
  // draw_human off: the player's mark is not drawn (only the robot's)
  Sim n(1000, 5000, 3);
  n.powerOn();
  CHECK_STR(n.cmd("set draw_human 0"), "OK draw_human=0");
  n.cmd("new");
  n.cmd("new");
  CHECK(n.runJob());
  n.tracing = true;
  CHECK_PREFIX(n.cmd("move 5"), "OK you 5, robot");
  CHECK(n.runJob());
  n.tracing = false;
  int downs = 0;
  for (size_t i = 1; i < n.trace.size(); i++) downs += n.trace[i].pen && !n.trace[i - 1].pen;
  CHECK(downs == 1 || downs == 2);  // one O (one pen-down) or one X (two strokes) - never the player's X
  int rc = -1;
  for (int i = 0; i < 9; i++)
    if (n.r.board()[i] == PO) rc = i;
  float cx, cy;
  cellCentre(rc, cx, cy);
  for (size_t i = 0; i < n.trace.size(); i++)
    if (n.trace[i].pen) CHECK(hypot(n.trace[i].x - cx, n.trace[i].y - cy) < 9.01);
}

static void test_win_line_and_easy() {
  // easy mode with a player win: the win line is drawn through the player's marks
  for (uint32_t seed = 1; seed < 400; seed++) {
    Sim s(1000, 5000, seed);
    s.powerOn();
    s.cmd("set difficulty easy");
    s.cmd("set draw_human 0");
    s.cmd("new");
    s.cmd("new");
    s.runJob();
    // player tries the left column 1, 4, 7
    const int seq[3] = {1, 4, 7};
    bool blocked = false;
    for (int k = 0; k < 3 && !blocked; k++) {
      if (s.r.board()[seq[k] - 1]) { blocked = true; break; }
      char c[12];
      snprintf(c, sizeof(c), "move %d", seq[k]);
      s.tracing = k == 2;
      s.cmd(c);
      s.runJob();
      if (s.r.phase() == PH_OVER) break;
    }
    if (s.r.result() != R_PLAYER) continue;
    CHECK_STR(s.r.stateName(), "GAME_OVER");
    CHECK(s.o.r == 255 && s.o.b == 160);
    // the last pen-down stroke is the win line x = 30, y 69..137
    float lx = 0, ly0 = 1e9f, ly1 = -1e9f;
    for (size_t i = 0; i < s.trace.size(); i++)
      if (s.trace[i].pen && fabsf(s.trace[i].x - 30) < 1e-3f) { lx = 30; ly0 = fminf(ly0, s.trace[i].y); ly1 = fmaxf(ly1, s.trace[i].y); }
    CHECK(lx == 30 && fabsf(ly0 - 69) < 1e-3f && fabsf(ly1 - 137) < 1e-3f);
    CHECK(s.sawEvent("game over: you win"));
    printf("  easy mode: player win found with seed %u, win line drawn x = 30, y %.1f..%.1f\n", seed, ly0, ly1);
    return;
  }
  CHECK(false);  // no seed gave a player win in easy mode
}

// ---------------------------------------------------------------- stop

static void test_stop() {
  Sim s;
  s.powerOn();
  s.cmd("new");
  s.cmd("new");
  // stop mid-stroke: run until the pen is down and moving
  while (!s.r.penDown()) s.step(5);
  s.step(400);
  CHECK(s.r.penDown() && s.r.jobKind() == J_GRID);
  s.keys = 1u << K_ZERO;
  int guard = 0;
  while (s.r.jobKind() != J_STOP && guard++ < 20) s.step(5);  // stop is taken after the key's 30 ms debounce
  s.keys = 0;
  CHECK(s.sawEvent("key 0: stop"));
  float x = s.r.x(), y = s.r.y();
  uint16_t sh = s.o.us[SH], el = s.o.us[EL];
  // pen up at once, the arm holds for 300 ms, then travels to the park point
  CHECK(!s.r.penDown() && s.o.us[PEN] == s.r.settings().penUpUs);
  CHECK_STR(s.r.stateName(), "STOPPING");
  uint32_t t0 = s.now;
  while (s.r.x() == x && s.r.y() == y && s.now - t0 < 2000) {
    CHECK(s.o.us[SH] == sh && s.o.us[EL] == el);
    s.step(5);
  }
  CHECK(s.now - t0 >= 300 && s.now - t0 <= 325);
  CHECK(s.runJob());
  CHECK(isPark(s.r.x(), s.r.y()));
  CHECK_STR(s.r.stateName(), "PARKED_IDLE");
  CHECK(s.r.phase() == PH_PLAY && s.r.moves() == 0);  // the game stays; a key continues it (the grid is not redrawn)
  CHECK_PREFIX(s.cmd("move 1"), "OK you 1, robot");
  CHECK(s.r.jobKind() == J_TURN);
  CHECK_STR(s.r.stateName(), "ROBOT_TURN");
  // stop from the web without a token, mid robot turn
  s.step(1500);
  std::string j = s.api("/api/stop");
  CHECK(has(j, "\"reply\":\"OK stop\""));
  CHECK(!s.r.penDown());
  CHECK(s.runJob());
  CHECK(isPark(s.r.x(), s.r.y()));
  // stop at the park point: nothing to do
  CHECK_STR(s.cmd("stop"), "OK stop");
  CHECK(s.r.jobKind() == J_NONE);
  // stop cancels a new card
  s.cmd("new");
  CHECK(s.r.phase() == PH_NEW_CARD);
  s.cmd("stop");
  CHECK(s.r.phase() == PH_IDLE);
  // a long pen_ms keeps the hold at least pen_ms
  Sim p;
  p.powerOn();
  p.cmd("set pen_ms 800");
  p.cmd("square");
  while (!p.r.penDown()) p.step(5);
  p.step(900);
  float px = p.r.x(), py = p.r.y();
  p.cmd("stop");
  uint32_t t1 = p.now;
  while (p.r.x() == px && p.r.y() == py && p.now - t1 < 3000) p.step(5);
  CHECK(p.now - t1 >= 800 && p.now - t1 <= 825);
}

// ---------------------------------------------------------------- servo power, idle, safe boot

struct Rec {
  std::vector<std::string> calls;
  bool att[3] = {false, false, false};
  bool attached(int j) const { return att[j]; }
  void pinLow(int j) { char b[24]; snprintf(b, sizeof(b), "low %d", j); calls.push_back(b); }
  void attach(int j) { att[j] = true; char b[24]; snprintf(b, sizeof(b), "attach %d", j); calls.push_back(b); }
  void write(int j, uint32_t d) { char b[32]; snprintf(b, sizeof(b), "write %d %u", j, (unsigned)d); calls.push_back(b); }
};

static std::string joined(const std::vector<std::string>& v) {
  std::string s;
  for (size_t i = 0; i < v.size(); i++) s += (i ? "," : "") + v[i];
  return s;
}

static void test_safe_boot() {
  Settings st = defaultSettings();
  uint16_t pk[3];
  parkUs(st, pk);
  char want[200];
  snprintf(want, sizeof(want), "low 2,attach 2,write 2 %u,low 0,attach 0,write 0 %u,low 1,attach 1,write 1 %u",
           (unsigned)dutyFromUs(pk[PEN]), (unsigned)dutyFromUs(pk[SH]), (unsigned)dutyFromUs(pk[EL]));
  Rec h;
  safeBoot(h, pk);
  CHECK_STR(joined(h.calls), want);
  // driver: off -> no pulses; on -> safe boot; changes only; off -> duty 0 on all three; on again -> park first
  Rec d;
  ServoDriver<Rec> drv;
  drv.update(d, false, pk);
  CHECK(d.calls.empty());
  drv.update(d, true, pk);
  CHECK_STR(joined(d.calls), want);
  d.calls.clear();
  drv.update(d, true, pk);
  CHECK(d.calls.empty());
  uint16_t mv[3] = {pk[0], (uint16_t)(pk[1] + 10), pk[2]};
  drv.update(d, true, mv);
  CHECK(d.calls.size() == 1 && d.calls[0] == "write 1 " + std::to_string(dutyFromUs(mv[1])));
  d.calls.clear();
  drv.update(d, false, mv);
  CHECK_STR(joined(d.calls), "write 0 0,write 1 0,write 2 0");
  d.calls.clear();
  drv.update(d, false, mv);
  CHECK(d.calls.empty());
  drv.update(d, true, pk);
  snprintf(want, sizeof(want), "write 2 %u,write 0 %u,write 1 %u", (unsigned)dutyFromUs(pk[PEN]),
           (unsigned)dutyFromUs(pk[SH]), (unsigned)dutyFromUs(pk[EL]));
  CHECK_STR(joined(d.calls), want);

  // the robot through the driver: the first pulse it ever writes is the park pulse, never the centre pulse
  Sim s;
  Rec r2;
  ServoDriver<Rec> drv2;
  for (int i = 0; i < 300; i++) {
    s.step(5);
    drv2.update(r2, s.o.pulses, s.o.us);
  }
  CHECK(!r2.calls.empty() && r2.calls[0] == "low 2" && r2.calls[2] == "write 2 " + std::to_string(dutyFromUs(pk[PEN])));
  for (size_t i = 0; i < r2.calls.size(); i++) CHECK(r2.calls[i] != "write 0 1229" && r2.calls[i] != "write 1 1229");
}

static void test_power() {
  // USB only: the rail reads 0 V; nothing ever moves
  Sim u(1000, 0);
  u.step(3000);
  CHECK(!u.o.pulses && !u.r.powered());
  CHECK_STR(u.r.stateName(), "NO_SERVO_POWER");
  CHECK_STR(u.cmd("new"), "ERR no servo power");
  CHECK_STR(u.cmd("us sh 1500"), "ERR no servo power");
  u.press(K_STAR);
  CHECK(u.sawEvent("no servo power"));
  CHECK(u.o.r == 255 || u.o.r == 0);
  // 4.49 V never starts
  Sim lo(1000, 4490);
  lo.step(3000);
  CHECK(!lo.o.pulses);
  lo.railMv = 4500;
  lo.step(990);
  CHECK(!lo.o.pulses);
  lo.step(60);  // + 30 ms for the mean of 4 to reach 4.5 V
  CHECK(lo.o.pulses);

  // undervoltage while drawing: stop within 200 ms (+ sampling), no pulses, NO_SERVO_POWER
  Sim s;
  s.powerOn();
  s.cmd("new");
  s.cmd("new");
  while (!s.r.penDown()) s.step(5);
  s.step(200);
  s.railMv = 4280;
  s.step(150);
  CHECK(s.o.pulses);  // a 150 ms dip is not enough
  s.railMv = 5000;
  s.step(100);
  CHECK(s.o.pulses && s.r.jobKind() == J_GRID);
  s.railMv = 4280;
  uint32_t t0 = s.now;
  while (s.o.pulses && s.now - t0 < 1000) s.step(5);
  CHECK(s.now - t0 >= 225 && s.now - t0 <= 245);  // the mean of 4 (100 Hz) needs 30 ms, then 200 ms
  CHECK(!s.o.pulses && s.r.jobKind() == J_NONE && !s.r.penDown());
  CHECK_STR(s.r.stateName(), "NO_SERVO_POWER");
  CHECK(s.sawEvent("servo power lost"));
  // back above 4.5 V: 1 s later the pulses restart with the park pulse
  s.railMv = 5000;
  t0 = s.now;
  while (!s.o.pulses && s.now - t0 < 3000) s.step(5);
  CHECK(s.now - t0 >= 1000 && s.now - t0 <= 1050);
  uint16_t pk[3];
  parkUs(s.r.settings(), pk);
  CHECK(!memcmp(s.o.us, pk, sizeof(pk)));
  CHECK_STR(s.r.stateName(), "PLAYER_TURN");  // the game survives; the grid was not finished
  // nothing moves for WAKE_MS after the restart
  CHECK_PREFIX(s.cmd("square"), "OK square");
  float x = s.r.x();
  s.step(WAKE_MS - 20);
  CHECK(s.r.x() == x);
  CHECK(s.runJob());
}

static void test_idle() {
  Sim s;
  s.powerOn();
  uint16_t pk[3];
  parkUs(s.r.settings(), pk);
  s.step(119 * 1000);
  CHECK(s.o.pulses);
  s.step(1100);
  CHECK(!s.o.pulses && s.r.powered() && !s.r.awake());
  CHECK(s.sawEvent("servos resting"));
  CHECK_STR(s.r.stateName(), "PARKED_IDLE");
  // the next move restarts the pulses with the park pulse and waits WAKE_MS
  CHECK_PREFIX(s.cmd("square"), "OK square");
  s.step(5);
  CHECK(s.o.pulses && !memcmp(s.o.us, pk, sizeof(pk)));
  s.step(WAKE_MS - 25);
  CHECK(isPark(s.r.x(), s.r.y()));
  CHECK(s.runJob());
  // idle_s setting
  CHECK_STR(s.cmd("set idle_s 30"), "OK idle_s=30");
  s.step(29 * 1000);
  CHECK(s.o.pulses);
  s.step(1100);
  CHECK(!s.o.pulses);
  // us test from rest: park pulses first for WAKE_MS, then the test pulse for the rest of the 2 s, then back
  CHECK_STR(s.cmd("us el 1800"), "OK el at 1800 us for 2 s");
  s.step(5);
  CHECK(s.o.pulses && !memcmp(s.o.us, pk, sizeof(pk)));
  s.step(WAKE_MS);
  CHECK(s.o.us[EL] == 1800 && s.o.us[SH] == pk[SH] && s.o.us[PEN] == pk[PEN]);
  CHECK_STR(s.r.stateName(), "TEST");
  CHECK_STR(s.cmd("new"), "ERR busy");
  s.step(US_TEST_MS - 20);
  CHECK(s.o.us[EL] == 1800);
  s.step(30);
  CHECK(!memcmp(s.o.us, pk, sizeof(pk)) && !s.r.raw());
  // us range and names
  CHECK_STR(s.cmd("us sh 499"), "ERR us 500-2500");
  CHECK_STR(s.cmd("us arm 1500"), "ERR us sh|el|pen <us>");
  // centre: all three at 1500 until stop, then pen up and park
  CHECK_PREFIX(s.cmd("centre"), "OK all three servos held at 1500 us");
  s.step(20);
  CHECK(s.o.us[0] == 1500 && s.o.us[1] == 1500 && s.o.us[2] == 1500);
  s.step(5000);
  CHECK(s.o.us[0] == 1500 && s.o.pulses);  // held, no idle rest while centred
  s.cmd("stop");
  CHECK(!s.r.raw() && s.r.jobKind() == J_STOP);
  CHECK_NEAR(s.r.q(0), Q1_MID, 1e-3);
  CHECK(s.runJob());
  CHECK(isPark(s.r.x(), s.r.y()));
  // pen test over the grid centre, then park
  CHECK_PREFIX(s.cmd("pen down"), "OK pen down over the grid centre");
  CHECK(s.runJob());
  CHECK(s.r.penDown() && s.r.x() == 0 && s.r.y() == GRID_CY && s.o.us[PEN] == 1330);
  CHECK_STR(s.cmd("set pen_down_us 1300"), "OK pen_down_us=1300");
  s.step(5);
  CHECK(s.o.us[PEN] == 1300);  // adjusted live
  CHECK_PREFIX(s.cmd("pen up"), "OK pen up");
  CHECK(s.runJob());
  CHECK(!s.r.penDown() && s.o.us[PEN] == 1675);
  CHECK_STR(s.cmd("park"), "OK park");
  CHECK(s.runJob() && isPark(s.r.x(), s.r.y()));
}

// ---------------------------------------------------------------- calibration

static void test_fit() {
  float q[3][2], us[3][2];
  for (int m = 0; m < 3; m++) ik(CAL_MARKS[m][0], CAL_MARKS[m][1], q[m][0], q[m][1]);
  const float c[2] = {1290.0f, 1040.0f}, k[2] = {6.1f, -5.2f};
  const float noise[3][2] = {{5, -5}, {-5, 3}, {2, 5}};
  int8_t dir[2] = {1, -1};
  for (int m = 0; m < 3; m++)
    for (int j = 0; j < 2; j++) us[m][j] = c[j] + k[j] * q[m][j] + noise[m][j];
  Fit f = fitCal(q, us, dir);
  CHECK(f.ok);
  CHECK_NEAR(f.k[0], 6.1, 0.2); CHECK_NEAR(f.k[1], -5.2, 0.2);
  CHECK_NEAR(f.c[0] + f.k[0] * 30, c[0] + k[0] * 30, 6);
  CHECK_NEAR(f.c[1] + f.k[1] * 100, c[1] + k[1] * 100, 6);
  CHECK(f.res[0] <= 10 && f.res[1] <= 10);
  // exact data: exact recovery
  for (int m = 0; m < 3; m++)
    for (int j = 0; j < 2; j++) us[m][j] = c[j] + k[j] * q[m][j];
  f = fitCal(q, us, dir);
  CHECK(f.ok);
  CHECK_NEAR(f.k[0], 6.1, 1e-3); CHECK_NEAR(f.c[0], 1290, 0.1);
  CHECK_NEAR(f.k[1], -5.2, 1e-3); CHECK_NEAR(f.c[1], 1040, 0.1);
  // a bad capture: residual > 15 us
  us[1][0] += 40;
  f = fitCal(q, us, dir);
  CHECK(!f.ok && has(f.why, "residual"));
  us[1][0] -= 40;
  // k out of range
  for (int m = 0; m < 3; m++) us[m][1] = 1500 + 2.0f * q[m][1];
  dir[1] = 1;
  f = fitCal(q, us, dir);
  CHECK(!f.ok && has(f.why, "outside 3..15"));
  // direction differs from dir
  for (int m = 0; m < 3; m++) us[m][1] = 1500 + 6.0f * q[m][1];
  dir[1] = -1;
  f = fitCal(q, us, dir);
  CHECK(!f.ok && has(f.why, "direction"));
}

static void test_calibration_flow() {
  Sim s;
  s.powerOn();
  const float cT[2] = {1310.0f, 1011.0f}, kT[2] = {6.0f, 5.3f};  // the "real" servos
  CHECK_STR(s.cmd("cal capture 1"), "ERR cal start first");
  CHECK_PREFIX(s.cmd("cal"), "calibration: remove the card");
  CHECK_STR(s.cmd("cal start"), "OK calibration: remove the card, then cal goto 1");
  CHECK_STR(s.r.stateName(), "CALIBRATE");
  CHECK_STR(s.cmd("new"), "ERR busy");
  CHECK_STR(s.cmd("cal fit"), "ERR capture all three marks first");
  CHECK_STR(s.cmd("cal capture 1"), "ERR cal goto this mark first");
  for (int m = 1; m <= 3; m++) {
    char c[24];
    snprintf(c, sizeof(c), "cal goto %d", m);
    CHECK_STR(s.cmd(c), std::string("OK going to mark ") + (char)('0' + m));
    CHECK(s.runJob());
    CHECK(s.r.raw() && s.r.penDown());
    CHECK(s.o.us[PEN] == s.r.settings().penDownUs);
    float q1 = 0, q2 = 0;
    ik(CAL_MARKS[m - 1][0], CAL_MARKS[m - 1][1], q1, q2);
    const float qq[2] = {q1, q2};
    for (int j = 0; j < 2; j++) {  // the builder jogs until the real servo puts the tip on the cross
      int target = (int)lroundf(cT[j] + kT[j] * qq[j]);
      int guard = 0;
      while (s.o.us[j] != target && guard++ < 100) {
        int d = target - s.o.us[j];
        d = d > 10 ? 10 : d < -10 ? -10 : d;
        snprintf(c, sizeof(c), "jog %d %d", j + 1, d);
        CHECK_PREFIX(s.cmd(c), "OK joint");
        s.step(5);
      }
      CHECK(s.o.us[j] == target);
    }
    snprintf(c, sizeof(c), "cal capture %d", m % 3 + 1);
    CHECK_STR(s.cmd(c), "ERR cal goto this mark first");
    snprintf(c, sizeof(c), "cal capture %d", m);
    CHECK_PREFIX(s.cmd(c), "OK mark");
  }
  CHECK_STR(s.cmd("jog 3 1"), "ERR jog 1|2 <+-1..50>");
  CHECK_STR(s.cmd("jog 1 51"), "ERR jog 1|2 <+-1..50>");
  CHECK_STR(s.cmd("jog 1 0"), "ERR jog 1|2 <+-1..50>");
  CHECK_PREFIX(s.cmd("cal fit"), "OK fit c1=");
  const Fit& f = s.r.lastFit();
  CHECK(f.ok);
  CHECK_NEAR(f.k[0], 6.0, 0.05); CHECK_NEAR(f.k[1], 5.3, 0.05);
  CHECK_NEAR(f.c[0], 1310, 3); CHECK_NEAR(f.c[1], 1011, 5);
  CHECK(s.r.settings().calibrated == 0);  // nothing changes before save
  CHECK_STR(s.cmd("cal save"), "OK calibration saved");
  CHECK(s.r.settings().calibrated == 1 && (s.r.takeSave() & SAVE_SETTINGS));
  CHECK_STR(s.cmd("cal end"), "OK calibration ended");
  CHECK(!s.r.calMode() && !s.r.raw() && !s.r.penDown());
  CHECK(s.runJob());
  CHECK(isPark(s.r.x(), s.r.y()));
  float a, b;
  ik(PARK_X, PARK_Y, a, b);
  CHECK(abs((int)s.o.us[SH] - (int)lroundf(cT[0] + kT[0] * a)) <= 2);
  CHECK(abs((int)s.o.us[EL] - (int)lroundf(cT[1] + kT[1] * b)) <= 2);
  CHECK(has(s.cmd("get"), "calibrated=1"));
  // a bad fit keeps the old values
  CHECK_PREFIX(s.cmd("cal start"), "OK calibration");
  for (int m = 1; m <= 3; m++) {
    char c[24];
    snprintf(c, sizeof(c), "cal goto %d", m);
    s.cmd(c);
    s.runJob();
    if (m == 2) { s.cmd("jog 1 50"); s.cmd("jog 1 50"); }
    snprintf(c, sizeof(c), "cal capture %d", m);
    s.cmd(c);
  }
  Settings before = s.r.settings();
  CHECK_PREFIX(s.cmd("cal fit"), "ERR fit refused (joint 1: residual");
  CHECK_STR(s.cmd("cal save"), "ERR no accepted fit");
  CHECK(!memcmp(&before, &s.r.settings(), sizeof(before)));
  s.cmd("stop");
  CHECK(s.runJob() && !s.r.calMode());
  CHECK_STR(s.cmd("cal reset"), "OK calibration cleared (nominal map)");
  CHECK(s.r.settings().calibrated == 0);
}

// ---------------------------------------------------------------- console, settings, web

static void test_console() {
  Sim s;
  s.powerOn();
  const char* line = "set draw_speed 50\r\n";
  for (const char* p = line; *p; p++) s.r.feed(s.now, *p);
  CHECK(s.r.reply() && std::string(s.r.reply()) == "OK draw_speed=50");
  s.r.clearReply();
  // ranges
  struct { const char* c; const char* want; } cases[] = {
      {"set pen_up_us 899", "ERR pen_up_us 900-2100"}, {"set pen_up_us 2100", "OK pen_up_us=2100"},
      {"set pen_down_us 900", "OK pen_down_us=900"},   {"set pen_ms 99", "ERR pen_ms 100-1000"},
      {"set pen_ms 1000", "OK pen_ms=1000"},           {"set draw_speed 9", "ERR draw_speed 10-80"},
      {"set draw_speed 81", "ERR draw_speed 10-80"},   {"set travel_speed 151", "ERR travel_speed 20-150"},
      {"set travel_speed 20", "OK travel_speed=20"},   {"set draw_human 2", "ERR draw_human 0-1"},
      {"set random_ties 0", "OK random_ties=0"},       {"set idle_s 29", "ERR idle_s 30-600"},
      {"set idle_s 600", "OK idle_s=600"},             {"set difficulty hard", "ERR difficulty perfect|easy"},
      {"set difficulty easy", "OK difficulty=easy"},   {"set rgb_pin 47", "ERR rgb_pin 38|48"},
      {"set rgb_pin 48", "OK rgb_pin=48"},             {"set dir1 0", "ERR dir 1|-1"},
      {"set dir2 -1", "OK dir2=-1"},                   {"set k1 6", "ERR set by the calibration (cal)"},
      {"set kp_map 123", "ERR kp_map: the 12 keys 123456789*0# in scan order"},
      {"set colour red", "ERR unknown setting"},       {"set pen_ms 1x", "ERR pen_ms 100-1000"},
      {"set", "ERR set <key> <value>"},                {"bogus", "ERR ? (help)"},
      {"move 0", "ERR move 1-9"},                      {"move 10", "ERR move 1-9"},
      {"pen sideways", "ERR pen up|down"},             {"cal goto 4", "ERR cal start first"},
      {"wifi", "ERR wifi <password> | wifi off"},      {"wifi short", "ERR password: 8-63 printable characters, no spaces"},
  };
  for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) CHECK_STR(s.cmd(cases[i].c), cases[i].want);
  std::string g = s.cmd("get");
  CHECK(has(g, "pen_up_us=2100") && has(g, "difficulty=easy") && has(g, "rgb_pin=48") && has(g, "dir2=-1"));
  CHECK(s.r.takeSave() & SAVE_SETTINGS);
  CHECK_STR(s.r.exec(s.now, "wifi abcdefgh1", SRC_WEB), "ERR ?");
  CHECK_STR(s.r.wifiPassword(), "");
  {
    Sim d;
    std::string dg = d.cmd("get");
    CHECK(has(dg, "pen_up_us=1675 pen_down_us=1330 pen_ms=250 draw_speed=40 travel_speed=80 draw_human=1 "
                  "difficulty=perfect random_ties=1 kp_map=123456789*0# rgb_pin=38 idle_s=120 dir1=1 dir2=1 "
                  "calibrated=0"));
  }
  // Wi-Fi password: 8..63, never shown anywhere
  CHECK_STR(s.cmd("wifi 1234567"), "ERR password: 8-63 printable characters, no spaces");
  std::string p63(63, 'a'), p64(64, 'a');
  CHECK_STR(s.cmd(("wifi " + p64).c_str()), "ERR password: 8-63 printable characters, no spaces");
  CHECK_STR(s.cmd(("wifi " + p63).c_str()), "OK wifi password stored (not shown); access point starting");
  CHECK_STR(s.cmd("wifi secretpw1"), "OK wifi password stored (not shown); access point starting");
  CHECK(s.r.takeSave() & SAVE_WIFI);
  CHECK_STR(s.r.wifiPassword(), "secretpw1");
  CHECK(!has(s.cmd("state"), "secretpw1") && !has(s.cmd("get"), "secretpw1") && !has(s.api("/api/state"), "secretpw1"));
  CHECK(has(s.cmd("state"), "wifi on"));
  CHECK_STR(s.cmd("wifi off"), "OK wifi off");
  CHECK_STR(s.r.wifiPassword(), "");
  s.r.loadWifi("short");
  CHECK_STR(s.r.wifiPassword(), "");
  s.r.loadWifi("longenough");
  CHECK_STR(s.r.wifiPassword(), "longenough");
  // over-long line: refused, not truncated
  std::string longLine = "set draw_speed 40 " + std::string(CONSOLE_LINE_LEN, 'x') + "\n";
  for (size_t i = 0; i < longLine.size(); i++) s.r.feed(s.now, longLine[i]);
  CHECK(s.r.reply() && std::string(s.r.reply()) == "ERR line too long");
  s.r.clearReply();
  std::string exact = "state" + std::string(CONSOLE_LINE_LEN - 5, ' ') + "\n";
  for (size_t i = 0; i < exact.size(); i++) s.r.feed(s.now, exact[i]);
  CHECK(s.r.reply() && has(s.r.reply(), "state "));
  s.r.clearReply();
  // empty lines give no reply; CR+LF gives one reply
  s.r.feed(s.now, '\r');
  s.r.feed(s.now, '\n');
  CHECK(!s.r.reply());
  CHECK(has(s.cmd("help"), "commands:"));
  // NVS loader
  Settings bad = defaultSettings();
  bad.penMs = 50;
  CHECK(!s.r.loadSettings(bad));
  bad = defaultSettings();
  bad.magic = 1;
  CHECK(!s.r.loadSettings(bad));
  bad = defaultSettings();
  bad.calibrated = 1;
  bad.k[0] = 20; bad.k[1] = 5;
  CHECK(!s.r.loadSettings(bad));
  bad = defaultSettings();
  memset(bad.kpMap, '1', sizeof(bad.kpMap));
  CHECK(!s.r.loadSettings(bad));
  CHECK(s.r.loadSettings(defaultSettings()));
  // parse helpers
  int32_t v;
  CHECK(parseInt("-12", v) && v == -12 && parseInt("+7", v) && v == 7 && !parseInt("", v) && !parseInt("-", v) &&
        !parseInt("1234567", v) && !parseInt("12a", v));
  char out[16];
  CHECK(queryArg("a=1&kp_map=%2312", "kp_map", out, sizeof(out)) && !strcmp(out, "#12"));
  CHECK(!queryArg("a=%2", "a", out, sizeof(out)) && !queryArg("a=%zz", "a", out, sizeof(out)));
  CHECK(!queryArg("ab=1", "a", out, sizeof(out)) && !queryArg("a=12345678901234567", "a", out, sizeof(out)));
}

static uint32_t tokenOf(const std::string& j) {
  size_t p = j.find("\"k\":");
  return p == std::string::npos ? 0 : (uint32_t)strtoul(j.c_str() + p + 4, nullptr, 10);
}

static void test_web() {
  Sim s;
  s.powerOn();
  std::string st = s.api("/api/state");
  CHECK(has(st, "\"state\":\"PARKED_IDLE\"") && has(st, "\"board\":\".........\"") && has(st, "\"power\":1") &&
        has(st, "\"k\":0,") && has(st, "\"vservo\":5000") && has(st, "\"calibrated\":0"));
  CHECK(has(s.api("/api/new"), "ERR client"));  // no token
  uint32_t t1 = tokenOf(s.api("/api/hello"));
  CHECK(t1 != 0);
  char q[64];
  snprintf(q, sizeof(q), "t=%u", (unsigned)t1);
  CHECK(has(s.api("/api/new", q), "OK new card"));
  CHECK(has(s.api("/api/new", q), "OK grid"));
  CHECK(has(s.api("/api/state"), "\"busy\":1"));
  snprintf(q, sizeof(q), "t=%u&cell=4", (unsigned)t1);
  CHECK(has(s.api("/api/move", q), "ERR busy"));  // a stroke runs
  CHECK(s.runJob());
  CHECK(has(s.api("/api/move", q), "\"reply\":\"OK you 5, robot"));
  CHECK(s.runJob());
  CHECK(has(s.api("/api/state"), "\"board\":\"") && s.r.moves() == 2);
  // a second page takes over; the first one's token is refused
  uint32_t t2 = tokenOf(s.api("/api/hello"));
  CHECK(t2 != 0 && t2 != t1);
  snprintf(q, sizeof(q), "t=%u&cell=0", (unsigned)t1);
  CHECK(has(s.api("/api/move", q), "ERR client"));
  snprintf(q, sizeof(q), "t=%u&cell=9", (unsigned)t2);
  CHECK(has(s.api("/api/move", q), "ERR cell 0-8"));
  // settings over the web, kp_map with %23, wifi refused
  snprintf(q, sizeof(q), "t=%u&draw_speed=30", (unsigned)t2);
  CHECK(has(s.api("/api/set", q), "OK draw_speed=30"));
  snprintf(q, sizeof(q), "t=%u&kp_map=%%23*0987654321", (unsigned)t2);
  CHECK(has(s.api("/api/set", q), "OK kp_map=#*0987654321"));
  snprintf(q, sizeof(q), "t=%u&wifi=password123", (unsigned)t2);
  CHECK(has(s.api("/api/set", q), "\"reply\":\"ERR ?\"") && !s.r.wifiPassword()[0]);
  CHECK(!has(s.api("/api/state"), "password123"));
  // us, pen, jog, cal endpoints map to the same commands
  snprintf(q, sizeof(q), "t=%u&servo=pen&us=1500", (unsigned)t2);
  CHECK(has(s.api("/api/us", q), "OK pen at 1500 us for 2 s"));
  s.step(US_TEST_MS + 20);
  snprintf(q, sizeof(q), "t=%u", (unsigned)t2);
  CHECK(has(s.api("/api/cal/start", q), "OK calibration"));
  snprintf(q, sizeof(q), "t=%u&m=2", (unsigned)t2);
  CHECK(has(s.api("/api/cal/goto", q), "OK going to mark 2"));
  CHECK(s.runJob());
  snprintf(q, sizeof(q), "t=%u&j=2&d=-10", (unsigned)t2);
  CHECK(has(s.api("/api/jog", q), "OK joint 2 at"));
  snprintf(q, sizeof(q), "t=%u&m=2", (unsigned)t2);
  CHECK(has(s.api("/api/cal/capture", q), "OK mark 2"));
  CHECK(has(s.api("/api/state"), "\"cap\":2"));
  snprintf(q, sizeof(q), "t=%u", (unsigned)t2);
  CHECK(has(s.api("/api/cal/end", q), "OK calibration ended"));
  CHECK(s.runJob());
  snprintf(q, sizeof(q), "t=%u&pos=down", (unsigned)t2);
  CHECK(has(s.api("/api/pen", q), "OK pen down"));
  CHECK(s.runJob());
  snprintf(q, sizeof(q), "t=%u", (unsigned)t2);
  CHECK(has(s.api("/api/park", q), "OK park"));
  CHECK(s.runJob());
  CHECK(has(s.api("/api/unknown", q), "\"reply\":\"ERR ?\""));
  CHECK(has(s.api("/api/cal/bogus", q), "\"reply\":\"ERR ?\""));
  // JSON shape: every key once
  st = s.api("/api/state");
  const char* keys[] = {"\"state\"", "\"board\"", "\"robot\"", "\"moves\"", "\"result\"", "\"win\"", "\"vservo\"",
                        "\"power\"", "\"pulses\"", "\"busy\"", "\"x\"", "\"y\"", "\"pen\"", "\"us\"", "\"calibrated\"",
                        "\"cal\"", "\"set\"", "\"reply\"", "\"draw_human\"", "\"difficulty\"", "\"kp_map\""};
  for (size_t i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) CHECK(has(st, keys[i]));
  CHECK(st[0] == '{' && st[st.size() - 1] == '}');
}

// ---------------------------------------------------------------- millis() wrap

static void test_wrap() {
  Sim s(0xFFFFF000u);
  s.powerOn();  // power-up timer runs across the wrap
  CHECK(s.o.pulses);
  s.cmd("new");
  s.cmd("new");
  CHECK(s.runJob());
  CHECK_PREFIX(s.cmd("move 5"), "OK you 5");
  CHECK(s.runJob());
  CHECK(s.r.moves() == 2 && isPark(s.r.x(), s.r.y()));
  // idle rest and the us test across the wrap
  Sim w(0xFFFFFFFFu - 120000u);
  w.powerOn();
  w.step(119000);
  CHECK(w.o.pulses);
  w.step(1100);
  CHECK(!w.o.pulses);
  CHECK(w.now < 0x10000000u);  // wrapped
  CHECK_PREFIX(w.cmd("us sh 1600"), "OK sh");
  w.step(WAKE_MS + 10);
  CHECK(w.o.us[SH] == 1600);
  w.step(US_TEST_MS);
  CHECK(!w.r.raw());
  // stop hold across the wrap
  Sim h(0xFFFFFFFFu - 4000u);
  h.powerOn();
  h.cmd("square");
  while (!h.r.penDown()) h.step(5);
  h.step(1000);
  CHECK(h.now < 0x1000u || h.now > 0xFFFF0000u);
  float x = h.r.x();
  h.cmd("stop");
  uint32_t t0 = h.now;
  while (h.r.x() == x && h.now - t0 < 2000) h.step(5);
  CHECK(h.now - t0 >= 300 && h.now - t0 <= 325);
}

int main() {
  printf("kinematics\n"); test_kinematics();
  printf("pre-check\n"); test_precheck();
  printf("motion\n"); test_motion();
  printf("game\n"); test_game();
  printf("keypad\n"); test_keypad();
  printf("flow\n"); test_flow();
  printf("win line, easy\n"); test_win_line_and_easy();
  printf("stop\n"); test_stop();
  printf("safe boot\n"); test_safe_boot();
  printf("power\n"); test_power();
  printf("idle, us, centre, pen\n"); test_idle();
  printf("fit\n"); test_fit();
  printf("calibration flow\n"); test_calibration_flow();
  printf("console\n"); test_console();
  printf("web\n"); test_web();
  printf("millis wrap\n"); test_wrap();
  printf("%d checks, %d failed\n", checks, failed);
  return failed ? 1 : 0;
}
