// Tic-tac-toe robot firmware - all control logic, hardware-free (host-tested in host-tests/).
// Copyright (c) 2026 Hawkridge. MIT licence, see firmware/LICENSE.
//
// Written from docs/firmware-spec.md only. ttt.ino maps this logic to pins, ADC, LEDC, Wi-Fi, web server and NVS.
// Units: mm, degrees, microseconds of servo pulse; times are uint32_t milliseconds compared with elapsed()/before()
// so they stay correct across the millis() wrap.
#pragma once
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"

namespace ttt {

enum Joint { SH = 0, EL = 1, PEN = 2 };
enum Piece { EMPTY = 0, PX = 1, PO = 2 };
enum Src { SRC_CONSOLE, SRC_WEB, SRC_KEY };
enum SaveBits { SAVE_SETTINGS = 1, SAVE_WIFI = 2 };
enum JobKind { J_NONE, J_PARK, J_GRID, J_TURN, J_STOP, J_TEST, J_CAL };
enum Phase { PH_IDLE, PH_NEW_CARD, PH_PLAY, PH_OVER };
enum Result { R_NONE, R_ROBOT, R_PLAYER, R_DRAW };
enum OpKind { OP_GOTO, OP_HOLD };

static const float DEG = 57.2957795f;

inline bool elapsed(uint32_t now, uint32_t start, uint32_t interval) { return (uint32_t)(now - start) >= interval; }
inline bool before(uint32_t now, uint32_t t) { return (int32_t)(now - t) < 0; }

// ---------------------------------------------------------------- kinematics (spec 3)

inline float wrapDeg(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}

// Tip (x, y) -> q1 (link 1 from +x), q2 (link 2 relative to link 1), degrees, elbow branch ELBOW_SIGN.
inline bool ik(float x, float y, float& q1, float& q2) {
  float c2 = (x * x + y * y - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);
  if (c2 < -1.0f || c2 > 1.0f) return false;
  float a2 = (float)ELBOW_SIGN * acosf(c2);
  float a1 = atan2f(y, x) - atan2f(L2 * sinf(a2), L1 + L2 * cosf(a2));
  q1 = wrapDeg(a1 * DEG);
  q2 = a2 * DEG;
  return true;
}

inline void fk(float q1, float q2, float& x, float& y) {
  float a = q1 / DEG, b = (q1 + q2) / DEG;
  x = L1 * cosf(a) + L2 * cosf(b);
  y = L1 * sinf(a) + L2 * sinf(b);
}

// Cell 0..8 row-major as the player sees it: cell 0 = far row (low y), player's left (+x). Key k = cell k - 1.
inline void cellCentre(int i, float& x, float& y) {
  x = (float)(1 - i % 3) * CELL;
  y = GRID_CY + (float)(i / 3 - 1) * CELL;
}

inline float drawHalf() { return 1.5f * CELL + DRAW_MARGIN; }

inline bool inDrawRect(float x, float y) {
  const float h = drawHalf(), e = 1e-3f;
  return x >= -h - e && x <= h + e && y >= GRID_CY - h - e && y <= GRID_CY + h + e;
}

inline bool isPark(float x, float y) { return fabsf(x - PARK_X) < 1e-3f && fabsf(y - PARK_Y) < 1e-3f; }

inline int markAt(float x, float y) {
  for (int m = 0; m < 3; m++)
    if (fabsf(x - CAL_MARKS[m][0]) < 1e-3f && fabsf(y - CAL_MARKS[m][1]) < 1e-3f) return m;
  return -1;
}

// ---------------------------------------------------------------- settings (spec 11)

struct Settings {
  uint32_t magic;
  float c[2], k[2];  // calibrated map us = c + k q (valid when calibrated)
  uint8_t calibrated;
  int8_t dir[2];     // +-1: sign of the nominal map before calibration
  uint16_t penUpUs, penDownUs, penMs;
  uint8_t drawSpeed, travelSpeed, drawHuman, difficulty, randomTies, rgbPin;
  uint16_t idleS;
  char kpMap[13];
};
static const uint32_t SETTINGS_MAGIC = 0x54545431u;  // "TTT1"

inline Settings defaultSettings() {
  Settings s;
  memset(&s, 0, sizeof(s));
  s.magic = SETTINGS_MAGIC;
  s.dir[0] = s.dir[1] = 1;
  s.penUpUs = PEN_UP_US_DEF;
  s.penDownUs = PEN_DOWN_US_DEF;
  s.penMs = PEN_MS_DEF;
  s.drawSpeed = DRAW_SPEED_DEF;
  s.travelSpeed = TRAVEL_SPEED_DEF;
  s.drawHuman = 1;
  s.difficulty = 0;  // perfect
  s.randomTies = 1;
  s.rgbPin = RGB_PIN_DEF;
  s.idleS = IDLE_S_DEF;
  strcpy(s.kpMap, KP_MAP_DEF);
  return s;
}

inline bool validKpMap(const char* m) {
  if (strlen(m) != 12) return false;
  const char* ref = KP_MAP_DEF;
  for (int i = 0; i < 12; i++) {
    int n = 0;
    for (int j = 0; j < 12; j++) n += m[j] == ref[i];
    if (n != 1) return false;
  }
  return true;
}

inline bool kOk(float k) { return fabsf(k) >= CAL_K_MIN && fabsf(k) <= CAL_K_MAX; }

inline bool validSettings(const Settings& s) {
  if (s.magic != SETTINGS_MAGIC) return false;
  if (s.penUpUs < 900 || s.penUpUs > 2100 || s.penDownUs < 900 || s.penDownUs > 2100) return false;
  if (s.penMs < 100 || s.penMs > 1000) return false;
  if (s.drawSpeed < 10 || s.drawSpeed > 80 || s.travelSpeed < 20 || s.travelSpeed > 150) return false;
  if (s.drawHuman > 1 || s.difficulty > 1 || s.randomTies > 1 || s.calibrated > 1) return false;
  if (s.rgbPin != 38 && s.rgbPin != 48) return false;
  if (s.idleS < 30 || s.idleS > 600) return false;
  for (int j = 0; j < 2; j++) {
    if (s.dir[j] != 1 && s.dir[j] != -1) return false;
    if (s.calibrated && (!kOk(s.k[j]) || !(s.c[j] > -10000.0f && s.c[j] < 10000.0f))) return false;
  }
  if (memchr(s.kpMap, 0, sizeof(s.kpMap)) == nullptr || !validKpMap(s.kpMap)) return false;
  return true;
}

// ---------------------------------------------------------------- servo map and window (spec 4)

inline float qMid(int j) { return j == SH ? Q1_MID : Q2_MID; }
inline float mapK(const Settings& s, int j) { return s.calibrated ? s.k[j] : (float)s.dir[j] * US_PER_DEG; }
inline float mapC(const Settings& s, int j) {
  return s.calibrated ? s.c[j] : (float)US_CENTRE - mapK(s, j) * qMid(j);
}
inline float jointUs(const Settings& s, int j, float q) { return mapC(s, j) + mapK(s, j) * q; }
inline float jointQ(const Settings& s, int j, float us) { return (us - mapC(s, j)) / mapK(s, j); }

inline uint16_t clampUs(float us) {
  long v = lroundf(us);
  if (v < US_MIN) v = US_MIN;
  if (v > US_MAX) v = US_MAX;
  return (uint16_t)v;
}

inline bool inWindow(const Settings& s, float q1, float q2) {
  if (fabsf(q1 - Q1_MID) > Q_WINDOW || fabsf(q2 - Q2_MID) > Q_WINDOW) return false;
  float u1 = jointUs(s, SH, q1), u2 = jointUs(s, EL, q2);
  return u1 >= US_MIN && u1 <= US_MAX && u2 >= US_MIN && u2 <= US_MAX;
}

inline bool reachable(const Settings& s, float x, float y) {
  float a, b;
  return ik(x, y, a, b) && inWindow(s, a, b);
}

inline uint32_t dutyFromUs(uint16_t us) {
  return ((uint32_t)us * (1u << PWM_BITS) + PWM_PERIOD_US / 2) / PWM_PERIOD_US;
}

// ---------------------------------------------------------------- jobs and path pre-check (spec 3, 7)

struct Op {
  uint8_t kind, pen;
  uint16_t ms;
  float x, y;
};

struct Job {
  Op ops[JOB_OPS];
  int n = 0;
  bool overflow = false;
  void clear() { n = 0; overflow = false; }
  void add(uint8_t kind, bool pen, uint16_t ms, float x, float y) {
    if (n >= JOB_OPS) { overflow = true; return; }
    Op& o = ops[n++];
    o.kind = kind; o.pen = pen ? 1 : 0; o.ms = ms; o.x = x; o.y = y;
  }
  void go(float x, float y, bool pen) { add(OP_GOTO, pen, 0, x, y); }
  void hold(uint16_t ms) { add(OP_HOLD, false, ms, 0, 0); }
  void stroke(float x0, float y0, float x1, float y1) { go(x0, y0, false); go(x1, y1, true); }
};

// Grid: x = +-CELL/2 over the grid height, y = GRID_CY +- CELL/2 over its width; alternating directions.
inline void addGrid(Job& j) {
  const float h = 1.5f * CELL, a = 0.5f * CELL;
  j.stroke(a, GRID_CY - h, a, GRID_CY + h);
  j.stroke(-a, GRID_CY + h, -a, GRID_CY - h);
  j.stroke(-h, GRID_CY - a, h, GRID_CY - a);
  j.stroke(h, GRID_CY + a, -h, GRID_CY + a);
}

inline void addX(Job& j, int cell) {
  float cx, cy, a = MARK_FRAC * CELL / 2.0f;
  cellCentre(cell, cx, cy);
  j.stroke(cx - a, cy - a, cx + a, cy + a);
  j.stroke(cx - a, cy + a, cx + a, cy - a);
}

// Circle of radius MARK_FRAC * CELL / 2 as O_SEGMENTS straight segments, starting and ending at angle 0.
inline void addO(Job& j, int cell) {
  float cx, cy, a = MARK_FRAC * CELL / 2.0f;
  cellCentre(cell, cx, cy);
  j.go(cx + a, cy, false);
  for (int k = 1; k <= O_SEGMENTS; k++) {
    float t = 6.2831853f * (float)(k % O_SEGMENTS) / (float)O_SEGMENTS;
    j.go(cx + a * cosf(t), cy + a * sinf(t), true);
  }
}

inline void addMark(Job& j, int cell, uint8_t piece) {
  if (piece == PX) addX(j, cell); else addO(j, cell);
}

static const uint8_t LINES[8][3] = {{0, 1, 2}, {3, 4, 5}, {6, 7, 8}, {0, 3, 6},
                                    {1, 4, 7}, {2, 5, 8}, {0, 4, 8}, {2, 4, 6}};

// Win line from WIN_EXT_MM beyond the first cell centre to WIN_EXT_MM beyond the last.
inline void winLineEnds(int line, float& x0, float& y0, float& x1, float& y1) {
  float ax, ay, bx, by;
  cellCentre(LINES[line][0], ax, ay);
  cellCentre(LINES[line][2], bx, by);
  float dx = bx - ax, dy = by - ay, l = sqrtf(dx * dx + dy * dy);
  dx /= l; dy /= l;
  x0 = ax - dx * WIN_EXT_MM; y0 = ay - dy * WIN_EXT_MM;
  x1 = bx + dx * WIN_EXT_MM; y1 = by + dy * WIN_EXT_MM;
}

inline void addWinLine(Job& j, int line) {
  float x0, y0, x1, y1;
  winLineEnds(line, x0, y0, x1, y1);
  j.stroke(x0, y0, x1, y1);
}

inline void addPark(Job& j) { j.go(PARK_X, PARK_Y, false); }

// Every interpolated point (<= MAX_STEP_MM apart) through IK + window before the first servo moves; targets must
// lie in the draw rectangle or be the park point or a calibration mark; the pen may only be down in the rectangle.
inline bool precheck(const Settings& s, float sx, float sy, const Job& j, char* why, size_t wl) {
  if (j.overflow) { snprintf(why, wl, "ERR job too long"); return false; }
  float px = sx, py = sy;
  for (int i = 0; i < j.n; i++) {
    const Op& o = j.ops[i];
    if (o.kind != OP_GOTO) continue;
    if (!inDrawRect(o.x, o.y) && !isPark(o.x, o.y) && markAt(o.x, o.y) < 0) {
      snprintf(why, wl, "ERR target %.1f %.1f outside the draw area", (double)o.x, (double)o.y);
      return false;
    }
    float dx = o.x - px, dy = o.y - py, len = sqrtf(dx * dx + dy * dy);
    int n = (int)ceilf(len / MAX_STEP_MM);
    if (n < 1) n = 1;
    for (int k = 0; k <= n; k++) {
      float t = (float)k / (float)n, x = px + dx * t, y = py + dy * t;
      if (o.pen && !inDrawRect(x, y)) {
        snprintf(why, wl, "ERR pen down outside the draw area at %.1f %.1f", (double)x, (double)y);
        return false;
      }
      if (!reachable(s, x, y)) {
        snprintf(why, wl, "ERR outside the servo window at %.1f %.1f", (double)x, (double)y);
        return false;
      }
    }
    px = o.x;
    py = o.y;
  }
  return true;
}

// ---------------------------------------------------------------- game (spec 5)

inline int winLine(const uint8_t b[9]) {
  for (int l = 0; l < 8; l++) {
    uint8_t v = b[LINES[l][0]];
    if (v && v == b[LINES[l][1]] && v == b[LINES[l][2]]) return l;
  }
  return -1;
}

inline uint8_t winner(const uint8_t b[9]) {
  int l = winLine(b);
  return l < 0 ? (uint8_t)EMPTY : b[LINES[l][0]];
}

inline bool boardFull(const uint8_t b[9]) {
  for (int i = 0; i < 9; i++)
    if (!b[i]) return false;
  return true;
}

// Score from the robot's side: +10 - depth for a robot win, depth - 10 for a loss, 0 for a draw.
inline int minimax(uint8_t b[9], uint8_t toMove, uint8_t robot, int depth, int alpha, int beta) {
  uint8_t w = winner(b);
  if (w) return w == robot ? 10 - depth : depth - 10;
  if (boardFull(b)) return 0;
  bool maxing = toMove == robot;
  int best = maxing ? -100 : 100;
  for (int i = 0; i < 9; i++) {
    if (b[i]) continue;
    b[i] = toMove;
    int v = minimax(b, (uint8_t)(3 - toMove), robot, depth + 1, alpha, beta);
    b[i] = EMPTY;
    if (maxing) {
      if (v > best) best = v;
      if (best > alpha) alpha = best;
    } else {
      if (v < best) best = v;
      if (best < beta) beta = best;
    }
    if (alpha >= beta) break;
  }
  return best;
}

// Exact score of every legal robot move (full window per move); fills out[] with the best moves, returns the count.
inline int bestMoves(const uint8_t b0[9], uint8_t robot, uint8_t out[9], int* bestScore = nullptr) {
  uint8_t b[9];
  memcpy(b, b0, 9);
  int sc[9], best = -1000, n = 0;
  for (int i = 0; i < 9; i++) {
    if (b[i]) continue;
    b[i] = robot;
    sc[i] = minimax(b, (uint8_t)(3 - robot), robot, 1, -100, 100);
    b[i] = EMPTY;
    if (sc[i] > best) best = sc[i];
  }
  for (int i = 0; i < 9; i++)
    if (!b[i] && sc[i] == best) out[n++] = (uint8_t)i;
  if (bestScore) *bestScore = best;
  return n;
}

inline uint32_t xorshift(uint32_t& s) {
  if (!s) s = 0x9e3779b9u;
  s ^= s << 13;
  s ^= s >> 17;
  s ^= s << 5;
  uint32_t x = s * 0x9E3779B1u;  // scramble the low bits (moves are picked with %)
  return x ^ (x >> 16);
}

inline int chooseMove(const uint8_t b[9], uint8_t robot, bool easy, bool randomTies, uint32_t& rng) {
  uint8_t legal[9];
  int nl = 0;
  for (int i = 0; i < 9; i++)
    if (!b[i]) legal[nl++] = (uint8_t)i;
  if (nl == 0) return -1;
  if (easy && (int)(xorshift(rng) % 100) < EASY_RANDOM_PCT) return legal[xorshift(rng) % (uint32_t)nl];
  uint8_t best[9];
  int n = bestMoves(b, robot, best);
  return randomTies ? best[xorshift(rng) % (uint32_t)n] : best[0];
}

// ---------------------------------------------------------------- keypad (spec 6)

// Raw scan mask: bit (row * 3 + column) set = that key closed. feed() every scan; returns the raw index of a new
// press once it has been stable for DEBOUNCE_MS, else -1. A scan with two or more keys never gives a key and
// restarts the debounce.
struct Keypad {
  int8_t cand = -1, deb = -1;
  uint32_t candT = 0;
  int feed(uint32_t now, uint16_t mask) {
    mask &= 0x0fff;
    int8_t v;
    if (!mask) v = -1;
    else if (mask & (mask - 1)) v = -2;  // two or more keys: ghosting risk, ignore
    else { v = 0; while (!(mask & (1u << v))) v++; }
    if (v != cand) { cand = v; candT = now; return -1; }
    if (v == -2) return -1;
    if (v != deb && elapsed(now, candT, DEBOUNCE_MS)) {
      deb = v;
      if (v >= 0) return v;
    }
    return -1;
  }
};

// ---------------------------------------------------------------- calibration fit (spec 8)

struct Fit {
  bool ok = false;
  float c[2] = {0, 0}, k[2] = {0, 0}, res[2] = {0, 0};
  char why[48] = "";
};

// Least squares us = c + k q per joint over the three marks.
inline Fit fitCal(const float q[3][2], const float us[3][2], const int8_t dir[2]) {
  Fit f;
  for (int j = 0; j < 2; j++) {
    float mq = 0, mu = 0;
    for (int m = 0; m < 3; m++) { mq += q[m][j]; mu += us[m][j]; }
    mq /= 3.0f; mu /= 3.0f;
    float sxx = 0, sxy = 0;
    for (int m = 0; m < 3; m++) {
      sxx += (q[m][j] - mq) * (q[m][j] - mq);
      sxy += (q[m][j] - mq) * (us[m][j] - mu);
    }
    if (sxx < 1.0f) { snprintf(f.why, sizeof(f.why), "joint %d: marks too close", j + 1); return f; }
    f.k[j] = sxy / sxx;
    f.c[j] = mu - f.k[j] * mq;
    float r = 0;
    for (int m = 0; m < 3; m++) {
      float e = fabsf(us[m][j] - (f.c[j] + f.k[j] * q[m][j]));
      if (e > r) r = e;
    }
    f.res[j] = r;
  }
  for (int j = 0; j < 2; j++) {
    if (!kOk(f.k[j])) { snprintf(f.why, sizeof(f.why), "joint %d: k %.2f outside 3..15", j + 1, (double)f.k[j]); return f; }
    if (f.res[j] > CAL_RES_MAX) {
      snprintf(f.why, sizeof(f.why), "joint %d: residual %.1f us > 15", j + 1, (double)f.res[j]);
      return f;
    }
    if ((f.k[j] > 0) != (dir[j] > 0)) {
      snprintf(f.why, sizeof(f.why), "joint %d: direction differs from dir%d", j + 1, j + 1);
      return f;
    }
  }
  f.ok = true;
  return f;
}

// ---------------------------------------------------------------- safe pulse start (spec 4)

// Hal: attached(j), pinLow(j), attach(j) (LEDC 50 Hz, 14 bit), write(j, duty). Order pen, shoulder, elbow; each
// servo is attached and at once written with its park pulse (core 3.x attaches at duty 0, so the first real pulse
// is the park pulse).
template <class H>
void safeBoot(H& h, const uint16_t us[3]) {
  static const int ORDER[3] = {PEN, SH, EL};
  for (int k = 0; k < 3; k++) {
    int j = ORDER[k];
    if (!h.attached(j)) {
      h.pinLow(j);
      h.attach(j);
    }
    h.write(j, dutyFromUs(us[j]));  // first pulse = park pulse
  }
}

template <class H>
struct ServoDriver {
  bool running = false;
  uint16_t last[3] = {0, 0, 0};
  void update(H& h, bool pulses, const uint16_t us[3]) {
    if (!pulses) {
      if (running) {
        for (int j = 0; j < 3; j++) h.write(j, 0);  // no pulses: servo power lost or resting
        running = false;
      }
      return;
    }
    if (!running) {
      safeBoot(h, us);
      running = true;
      memcpy(last, us, sizeof(last));
      return;
    }
    for (int j = 0; j < 3; j++)
      if (us[j] != last[j]) { h.write(j, dutyFromUs(us[j])); last[j] = us[j]; }
  }
};

// ---------------------------------------------------------------- parsing helpers

// Strict integer parse: optional sign, 1..6 digits, nothing else.
inline bool parseInt(const char* s, int32_t& out) {
  if (!s) return false;
  bool neg = false;
  if (*s == '-' || *s == '+') { neg = *s == '-'; s++; }
  int n = 0;
  int32_t v = 0;
  for (; *s; s++, n++) {
    if (*s < '0' || *s > '9' || n >= 6) return false;
    v = v * 10 + (*s - '0');
  }
  if (n == 0) return false;
  out = neg ? -v : v;
  return true;
}

inline bool validPassword(const char* p) {
  size_t n = strlen(p);
  if (n < 8 || n > 63) return false;
  for (size_t i = 0; i < n; i++)
    if (p[i] < 0x21 || p[i] > 0x7e) return false;
  return true;
}

inline int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// Value of `key` in "a=1&b=2", %XX decoded; false when missing, malformed or too long.
inline bool queryArg(const char* q, const char* key, char* out, size_t outLen) {
  size_t kl = strlen(key);
  const char* p = q;
  while (p && *p) {
    const char* amp = strchr(p, '&');
    size_t len = amp ? (size_t)(amp - p) : strlen(p);
    if (len > kl && strncmp(p, key, kl) == 0 && p[kl] == '=') {
      size_t o = 0;
      for (size_t i = kl + 1; i < len; i++) {
        char c = p[i];
        if (c == '%') {
          if (i + 2 >= len) return false;
          int a = hexVal(p[i + 1]), b = hexVal(p[i + 2]);
          if (a < 0 || b < 0) return false;
          c = (char)(a * 16 + b);
          i += 2;
        } else if (c == '+') {
          c = ' ';
        }
        if (o + 1 >= outLen) return false;
        out[o++] = c;
      }
      out[o] = 0;
      return true;
    }
    p = amp ? amp + 1 : nullptr;
  }
  return false;
}

// ---------------------------------------------------------------- the robot

struct Inputs {
  uint16_t keyMask = 0;      // raw keypad scan, bit row * 3 + column
  uint16_t vservoPinMv = 0;  // GPIO10 millivolts (half the servo rail)
};

struct Outputs {
  bool pulses = false;  // false: no servo pulses at all
  uint16_t us[3] = {US_CENTRE, US_CENTRE, US_CENTRE};
  uint8_t r = 0, g = 0, b = 0;
};

class Robot {
 public:
  void begin(uint32_t now, uint32_t seed) {
    set_ = defaultSettings();
    rng_ = seed ? seed : 1u;
    t0_ = lastTick_ = now;
    wakeUntil_ = now;
    lastSample_ = now - VS_SAMPLE_MS;
    lastFrame_ = now;
    cur_[0] = PARK_X; cur_[1] = PARK_Y;
    ik(PARK_X, PARK_Y, q_[0], q_[1]);
    for (int m = 0; m < 3; m++) ik(CAL_MARKS[m][0], CAL_MARKS[m][1], markQ_[m][0], markQ_[m][1]);
    memset(board_, 0, sizeof(board_));
  }

  bool loadSettings(const Settings& s) {
    if (!validSettings(s)) return false;
    set_ = s;
    return true;
  }
  const Settings& settings() const { return set_; }
  void loadWifi(const char* p) {
    if (p && validPassword(p)) strcpy(wifi_, p); else wifi_[0] = 0;
  }
  const char* wifiPassword() const { return wifi_; }
  uint8_t takeSave() { uint8_t b = save_; save_ = 0; return b; }

  const char* reply() const { return reply_[0] ? reply_ : nullptr; }
  void clearReply() { reply_[0] = 0; }
  const char* event() const { return event_[0] ? event_ : nullptr; }
  void clearEvent() { event_[0] = 0; }

  // ---- read-only views (status, tests)
  bool powered() const { return pwrOn_; }
  bool awake() const { return awake_; }
  uint32_t vservoMv() const { return vMv_; }
  float x() const { return cur_[0]; }
  float y() const { return cur_[1]; }
  float q(int j) const { return q_[j]; }
  bool penDown() const { return penDown_; }
  int jobKind() const { return jobKind_; }
  int phase() const { return phase_; }
  int result() const { return result_; }
  const uint8_t* board() const { return board_; }
  uint8_t robotPiece() const { return robot_; }
  int moves() const { return moves_; }
  bool raw() const { return raw_; }
  bool calMode() const { return calMode_; }
  bool keysTest() const { return keysTest_; }
  const Fit& lastFit() const { return fit_; }
  int jobOps() const { return job_.n; }
  // The joint rate limit (spec 4: 180 deg/s) does not engage inside the spec's speed ranges (at most about
  // 122 deg/s at travel_speed 150); the host tests lower it here to show that the limiter works.
  void setJointRate(float dps) { rateDps_ = dps; }
  bool busy() const { return jobKind_ != J_NONE || raw_ || calMode_ || keysTest_; }

  const char* stateName() const {
    if (!pwrOn_) return elapsed(lastTick_, t0_, VS_ON_MS) ? "NO_SERVO_POWER" : "BOOT";
    switch (jobKind_) {
      case J_GRID: return "DRAW_GRID";
      case J_TURN: return "ROBOT_TURN";
      case J_PARK: return "PARKING";
      case J_STOP: return "STOPPING";
      case J_TEST: return "TEST";
      case J_CAL: return "CALIBRATE";
      default: break;
    }
    if (calMode_) return "CALIBRATE";
    if (raw_) return "TEST";
    if (keysTest_) return "KEYS_TEST";
    if (stopped_) return "PARKED_IDLE";
    switch (phase_) {
      case PH_NEW_CARD: return "NEW_CARD";
      case PH_PLAY: return "PLAYER_TURN";
      case PH_OVER: return "GAME_OVER";
      default: return "PARKED_IDLE";
    }
  }

  // ---- 5 ms control step
  Outputs tick(uint32_t now, const Inputs& in) {
    lastTick_ = now;
    if (elapsed(now, lastSample_, VS_SAMPLE_MS)) {
      lastSample_ = now;
      sampleVservo(in.vservoPinMv);
      powerRule(now);
    }
    int k = kp_.feed(now, in.keyMask);
    if (k >= 0) rawKey(now, k);
    if (keysTest_ && elapsed(now, keysT0_, KEYS_TEST_MS)) { keysTest_ = false; addEvent("keys test ended"); }
    if (raw_ && rawTimed_ && !before(now, rawT0_) && elapsed(now, rawT0_, US_TEST_MS)) {
      raw_ = rawTimed_ = false;  // back to the pulses from before the test (pose unchanged)
      idleSince_ = now;
      addEvent("us test ended");
    }
    if (elapsed(now, lastFrame_, FRAME_MS)) {
      lastFrame_ += FRAME_MS;
      if (elapsed(now, lastFrame_, FRAME_MS)) lastFrame_ = now;  // resync after a stall
      frame(now);
    }
    // rest the servos after idle_s at the park point (no buzz); the next move restarts them with the park pulse
    bool restable = pwrOn_ && awake_ && jobKind_ == J_NONE && !raw_ && !calMode_ && !penDown_ &&
                    isPark(cur_[0], cur_[1]);
    if (!restable) idleSince_ = now;
    else if (elapsed(now, idleSince_, (uint32_t)set_.idleS * 1000u)) {
      awake_ = false;
      addEvent("servos resting (no pulses) at the park point");
    }
    return current(now);
  }

  // Outputs for the state as it is now (after a console or web command between two ticks).
  Outputs current(uint32_t now) const {
    Outputs o;
    o.pulses = pwrOn_ && awake_;
    pulses(o.us);
    colour(now, o);
    return o;
  }

  // Commanded pulses: from the pose and the map, or the raw test pulses.
  void pulses(uint16_t us[3]) const {
    if (raw_ && !before(lastTick_, wakeUntil_)) { memcpy(us, rawUs_, sizeof(rawUs_)); return; }
    us[SH] = clampUs(jointUs(set_, SH, q_[0]));
    us[EL] = clampUs(jointUs(set_, EL, q_[1]));
    us[PEN] = penDown_ ? set_.penDownUs : set_.penUpUs;
  }

  // ---- console
  void feed(uint32_t now, char c) {
    if (c == '\n' || c == '\r') {
      if (over_) setReply("ERR line too long");
      else if (lineLen_) {
        line_[lineLen_] = 0;
        const char* r = exec(now, line_, SRC_CONSOLE);
        if (r && r[0]) setReply(r);
      }
      memset(line_, 0, sizeof(line_));  // may hold a Wi-Fi password
      lineLen_ = 0;
      over_ = false;
      return;
    }
    if (lineLen_ >= CONSOLE_LINE_LEN) { over_ = true; return; }
    line_[lineLen_++] = c;
  }

  // ---- one command (console, web or key); returns the reply
  const char* exec(uint32_t now, const char* text, Src src) {
    char buf[CONSOLE_LINE_LEN + 1];
    strncpy(buf, text, CONSOLE_LINE_LEN);
    buf[CONSOLE_LINE_LEN] = 0;
    char* a[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
    int n = 0;
    for (char* p = strtok(buf, " "); p && n < 5; p = strtok(nullptr, " ")) a[n++] = p;
    const char* r = execTok(now, a, n, src);
    memset(buf, 0, sizeof(buf));
    return r;
  }

  // ---- web API (served by the board; the .ino passes path + query)
  const char* api(uint32_t now, const char* path, const char* query) {
    char v1[24], v2[24], cmd[64];
    const char* r = "";
    if (!strcmp(path, "/api/state")) return json("");
    if (!strcmp(path, "/api/hello")) {
      do token_ = xorshift(rng_) % 1000000u; while (!token_);
      return json("OK", true);
    }
    if (!strcmp(path, "/api/stop")) return json(exec(now, "stop", SRC_WEB));  // stop needs no token
    int32_t t;
    if (!queryArg(query, "t", v1, sizeof(v1)) || !parseInt(v1, t) || !token_ || (uint32_t)t != token_)
      return json("ERR client (another page took over: reload)");
    cmd[0] = 0;
    if (!strcmp(path, "/api/move")) {
      int32_t c;
      if (queryArg(query, "cell", v1, sizeof(v1)) && parseInt(v1, c) && c >= 0 && c <= 8)
        snprintf(cmd, sizeof(cmd), "move %d", (int)c + 1);
      else return json("ERR cell 0-8");
    } else if (!strcmp(path, "/api/new")) strcpy(cmd, "new");
    else if (!strcmp(path, "/api/first")) strcpy(cmd, "first");
    else if (!strcmp(path, "/api/park")) strcpy(cmd, "park");
    else if (!strcmp(path, "/api/grid")) strcpy(cmd, "grid");
    else if (!strcmp(path, "/api/square")) strcpy(cmd, "square");
    else if (!strcmp(path, "/api/centre")) strcpy(cmd, "centre");
    else if (!strcmp(path, "/api/set")) {
      static const char* const NAMES[] = {"pen_up_us", "pen_down_us", "pen_ms", "draw_speed", "travel_speed",
                                          "draw_human", "difficulty", "random_ties", "kp_map", "rgb_pin",
                                          "idle_s", "dir1", "dir2", "wifi"};
      for (size_t i = 0; i < sizeof(NAMES) / sizeof(NAMES[0]) && !cmd[0]; i++)
        if (queryArg(query, NAMES[i], v1, sizeof(v1))) snprintf(cmd, sizeof(cmd), "set %s %s", NAMES[i], v1);
      if (!cmd[0]) return json("ERR ?");
    } else if (!strcmp(path, "/api/us")) {
      if (!queryArg(query, "servo", v1, sizeof(v1)) || !queryArg(query, "us", v2, sizeof(v2))) return json("ERR ?");
      snprintf(cmd, sizeof(cmd), "us %s %s", v1, v2);
    } else if (!strcmp(path, "/api/pen")) {
      if (!queryArg(query, "pos", v1, sizeof(v1))) return json("ERR ?");
      snprintf(cmd, sizeof(cmd), "pen %s", v1);
    } else if (!strcmp(path, "/api/jog")) {
      if (!queryArg(query, "j", v1, sizeof(v1)) || !queryArg(query, "d", v2, sizeof(v2))) return json("ERR ?");
      snprintf(cmd, sizeof(cmd), "jog %s %s", v1, v2);
    } else if (!strncmp(path, "/api/cal/", 9)) {
      const char* sub = path + 9;
      if (!strcmp(sub, "goto") || !strcmp(sub, "capture")) {
        if (!queryArg(query, "m", v1, sizeof(v1))) return json("ERR ?");
        snprintf(cmd, sizeof(cmd), "cal %s %s", sub, v1);
      } else if (!strcmp(sub, "start") || !strcmp(sub, "fit") || !strcmp(sub, "save") || !strcmp(sub, "end") ||
                 !strcmp(sub, "reset")) {
        snprintf(cmd, sizeof(cmd), "cal %s", sub);
      } else return json("ERR ?");
    } else return json("ERR ?");
    r = exec(now, cmd, SRC_WEB);
    return json(r);
  }

 private:
  Settings set_;
  uint32_t rng_ = 1, t0_ = 0, lastTick_ = 0, lastSample_ = 0, lastFrame_ = 0;
  // servo power
  uint16_t vs_[4] = {0, 0, 0, 0};
  int vsN_ = 0, vsI_ = 0;
  uint32_t vMv_ = 0, highSince_ = 0, lowSince_ = 0;
  bool highActive_ = false, lowActive_ = false, pwrOn_ = false, awake_ = false;
  // pose and motion
  float cur_[2] = {PARK_X, PARK_Y}, q_[2] = {0, 0};
  bool penDown_ = false;
  float rateDps_ = JOINT_RATE_DPS;
  Job plan_, job_;
  int jobKind_ = J_NONE, opIdx_ = 0;
  bool holding_ = false;
  uint32_t holdEnd_ = 0, waitUntil_ = 0, idleSince_ = 0, wakeUntil_ = 0;
  // raw pulses (us test, centre, calibration jog)
  bool raw_ = false, rawTimed_ = false;
  uint16_t rawUs_[3] = {US_CENTRE, US_CENTRE, US_CENTRE};
  uint32_t rawT0_ = 0;
  // calibration
  bool calMode_ = false;
  int calMark_ = -1, capMask_ = 0;
  float markQ_[3][2], capUs_[3][2];
  Fit fit_;
  // game
  uint8_t board_[9];
  uint8_t robot_ = PO;
  int phase_ = PH_IDLE, result_ = R_NONE, moves_ = 0;
  bool robotFirst_ = false, stopped_ = false;
  // keypad
  Keypad kp_;
  bool keysTest_ = false;
  uint32_t keysT0_ = 0, blinkT0_ = 0;
  bool blink_ = false;
  // console, web, NVS
  char line_[CONSOLE_LINE_LEN + 1] = {0};
  int lineLen_ = 0;
  bool over_ = false;
  char reply_[640] = {0}, event_[400] = {0}, msg_[200] = {0}, json_[1400] = {0};
  char wifi_[64] = {0};
  uint8_t save_ = 0;
  uint32_t token_ = 0;

  void setReply(const char* r) {
    strncpy(reply_, r, sizeof(reply_) - 1);
    reply_[sizeof(reply_) - 1] = 0;
  }
  void addEvent(const char* e) {
    size_t l = strlen(event_);
    if (l && l + 1 < sizeof(event_)) event_[l++] = '\n';
    strncpy(event_ + l, e, sizeof(event_) - 1 - l);
    event_[sizeof(event_) - 1] = 0;
  }
  __attribute__((format(printf, 2, 3))) const char* msg(const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg_, sizeof(msg_), fmt, ap);
    va_end(ap);
    return msg_;
  }

  // ---- servo power (spec 4)
  void sampleVservo(uint16_t pinMv) {
    vs_[vsI_] = pinMv;
    vsI_ = (vsI_ + 1) % 4;
    if (vsN_ < 4) vsN_++;
    uint32_t s = 0;
    for (int i = 0; i < vsN_; i++) s += vs_[i];
    vMv_ = s * VS_DIV / (uint32_t)vsN_;
  }

  void powerRule(uint32_t now) {
    if (!pwrOn_) {
      if (vMv_ >= VS_ON_MV) {
        if (!highActive_) { highActive_ = true; highSince_ = now; }
        if (elapsed(now, highSince_, VS_ON_MS)) powerUp(now);
      } else {
        highActive_ = false;
      }
    } else {
      if (vMv_ < VS_OFF_MV) {
        if (!lowActive_) { lowActive_ = true; lowSince_ = now; }
        if (elapsed(now, lowSince_, VS_OFF_MS)) powerDown(now);
      } else {
        lowActive_ = false;
      }
    }
  }

  void powerUp(uint32_t now) {
    pwrOn_ = awake_ = true;
    highActive_ = lowActive_ = false;
    cur_[0] = PARK_X; cur_[1] = PARK_Y;
    ik(PARK_X, PARK_Y, q_[0], q_[1]);
    penDown_ = false;
    waitUntil_ = now + WAKE_MS;
    idleSince_ = now;
    addEvent("servo power on: pen up, arm at the park point");
  }

  void powerDown(uint32_t now) {
    (void)now;
    pwrOn_ = awake_ = false;
    highActive_ = lowActive_ = false;
    jobKind_ = J_NONE;
    job_.clear();
    raw_ = rawTimed_ = calMode_ = false;
    penDown_ = false;
    if (phase_ == PH_NEW_CARD) phase_ = PH_IDLE;  // power loss cancels a new card
    addEvent("servo power lost: stopped, no pulses");
  }

  // ---- jobs
  // Pre-check plan_ from the current point and make it the running job; returns nullptr or the refusal.
  const char* startJob(uint32_t now, int kind) {
    if (!precheck(set_, cur_[0], cur_[1], plan_, msg_, sizeof(msg_))) {
      addEvent(msg_);
      return msg_;
    }
    job_ = plan_;
    jobKind_ = kind;
    opIdx_ = 0;
    holding_ = false;
    stopped_ = false;
    wake(now);  // resting: restart the pulses (park pulse first) and let the servos settle
    return nullptr;
  }

  void frame(uint32_t now) {
    if (jobKind_ == J_NONE || !pwrOn_ || !awake_) return;
    if (before(now, waitUntil_)) return;
    while (opIdx_ < job_.n) {
      const Op& o = job_.ops[opIdx_];
      if (o.kind == OP_HOLD) {
        if (!holding_) { holding_ = true; holdEnd_ = now + o.ms; }
        if (before(now, holdEnd_)) return;
        holding_ = false;
        opIdx_++;
        continue;
      }
      if ((bool)o.pen != penDown_) {  // pen change at the current point, then settle pen_ms
        penDown_ = o.pen;
        waitUntil_ = now + set_.penMs;
        return;
      }
      float dx = o.x - cur_[0], dy = o.y - cur_[1], rem = sqrtf(dx * dx + dy * dy);
      if (rem < 1e-4f) { cur_[0] = o.x; cur_[1] = o.y; ik(o.x, o.y, q_[0], q_[1]); opIdx_++; continue; }
      float step = (float)(penDown_ ? set_.drawSpeed : set_.travelSpeed) * (float)FRAME_MS / 1000.0f;
      if (penDown_ && step > MAX_STEP_MM) step = MAX_STEP_MM;
      if (step > rem) step = rem;
      const float rate = rateDps_ * (float)FRAME_MS / 1000.0f;
      float nx = o.x, ny = o.y, a = q_[0], b = q_[1];
      for (int i = 0; i < 12; i++) {
        bool last = step >= rem;
        nx = last ? o.x : cur_[0] + dx / rem * step;
        ny = last ? o.y : cur_[1] + dy / rem * step;
        ik(nx, ny, a, b);
        float dq = fmaxf(fabsf(a - q_[0]), fabsf(b - q_[1]));
        if (dq <= rate) break;
        step *= rate / dq * 0.98f;  // joint rate limit: shorten this frame's advance
      }
      cur_[0] = nx; cur_[1] = ny; q_[0] = a; q_[1] = b;
      if (nx == o.x && ny == o.y) opIdx_++;
      return;
    }
    finishJob(now);
  }

  void finishJob(uint32_t now) {
    int k = jobKind_;
    jobKind_ = J_NONE;
    job_.clear();
    idleSince_ = now;
    if (k == J_CAL) {  // at the mark with the pen down: hold these pulses for jogging
      pulses(rawUs_);
      raw_ = true;
      rawTimed_ = false;
      addEvent("at the mark: jog the pen tip onto the cross, then capture");
    }
    if ((k == J_TURN || k == J_GRID) && result_ != R_NONE)
      addEvent(result_ == R_ROBOT ? "game over: robot wins" : result_ == R_DRAW ? "game over: draw" :
                                                                                  "game over: you win");
  }

  // Leave raw pulses that moved the arm (centre, jog): the pose follows from the pulses through the map.
  void rawExit() {
    if (!raw_) return;
    bool timed = rawTimed_;
    raw_ = rawTimed_ = false;
    if (timed) return;  // us test: the arm goes back to the pose it had
    float a = jointQ(set_, SH, rawUs_[SH]), b = jointQ(set_, EL, rawUs_[EL]), x, y;
    fk(a, b, x, y);
    cur_[0] = x; cur_[1] = y; q_[0] = a; q_[1] = b;
    penDown_ = rawUs_[PEN] == set_.penDownUs;
  }

  void stop(uint32_t now, const char* why) {
    keysTest_ = false;
    if (phase_ == PH_NEW_CARD) phase_ = PH_IDLE;  // stop cancels a new card
    if (!pwrOn_) return;
    rawExit();
    calMode_ = false;
    jobKind_ = J_NONE;
    job_.clear();
    stopped_ = true;
    penDown_ = false;  // pen up at once
    if (isPark(cur_[0], cur_[1])) { idleSince_ = now; return; }
    uint32_t hold = set_.penMs > STOP_HOLD_MS ? set_.penMs : STOP_HOLD_MS;
    plan_.clear();
    addPark(plan_);
    if (startJob(now, J_STOP)) {  // cannot happen inside the window; never stay with the pen on the card
      cur_[0] = PARK_X; cur_[1] = PARK_Y;
      ik(PARK_X, PARK_Y, q_[0], q_[1]);
      addEvent("stop: direct jump to the park point");
    }
    stopped_ = true;
    if (jobKind_ == J_NONE) return;
    if (before(waitUntil_, now + hold)) waitUntil_ = now + hold;  // hold the arm where it is, then park
    (void)why;
  }

  // ---- keys
  void rawKey(uint32_t now, int idx) {
    char c = set_.kpMap[idx];
    if (keysTest_) {
      char e[48];
      snprintf(e, sizeof(e), "key row %d column %d = %c", idx / 3 + 1, idx % 3 + 1, c);
      addEvent(e);
      return;
    }
    if (c == '0') { stop(now, "key"); addEvent("key 0: stop"); return; }
    if (!pwrOn_) { startBlink(now); addEvent("key ignored: no servo power"); return; }
    if (busy()) return;  // while the robot draws every key except 0 is ignored
    const char* r;
    if (c == '*') r = cmdNew(now);
    else if (c == '#') r = cmdFirst(now);
    else r = cmdMove(now, c - '1');
    char e[220];
    snprintf(e, sizeof(e), "key %c: %s", c, r);
    addEvent(e);
  }

  void startBlink(uint32_t now) { blink_ = true; blinkT0_ = now; }

  // Restart resting servos: the first pulses are the park pulses (pose pulses) for WAKE_MS. Returns when raw test
  // pulses may begin.
  uint32_t wake(uint32_t now) {
    if (awake_) return now;
    awake_ = true;
    wakeUntil_ = now + WAKE_MS;
    if (before(waitUntil_, wakeUntil_)) waitUntil_ = wakeUntil_;
    return wakeUntil_;
  }

  // ---- game commands
  const char* cmdNew(uint32_t now) {
    if (!pwrOn_) return "ERR no servo power";
    if (busy()) return "ERR busy";
    if (phase_ == PH_NEW_CARD) {  // second *: card is in place, draw the grid
      uint8_t nb[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
      uint8_t robot = robotFirst_ ? PX : PO;
      plan_.clear();
      addGrid(plan_);
      int rc = -1;
      if (robotFirst_) {
        rc = chooseMove(nb, robot, set_.difficulty == 1, set_.randomTies, rng_);
        nb[rc] = robot;
        addMark(plan_, rc, robot);
      }
      addPark(plan_);
      if (const char* e = startJob(now, J_GRID)) return e;
      memcpy(board_, nb, 9);
      robot_ = robot;
      moves_ = rc >= 0 ? 1 : 0;
      result_ = R_NONE;
      phase_ = PH_PLAY;
      robotFirst_ = false;
      return rc >= 0 ? msg("OK grid, robot plays X in %d", rc + 1) : "OK grid, your move (you are X)";
    }
    phase_ = PH_NEW_CARD;
    robotFirst_ = false;
    stopped_ = false;
    if (!isPark(cur_[0], cur_[1]) || penDown_) {
      plan_.clear();
      addPark(plan_);
      if (const char* e = startJob(now, J_PARK)) return e;
    }
    return "OK new card: put a card in the pocket, then * again";
  }

  const char* cmdFirst(uint32_t now) {
    if (busy()) return "ERR busy";
    if (phase_ == PH_NEW_CARD) { robotFirst_ = true; return "OK the robot starts after the grid"; }
    if (phase_ != PH_PLAY || moves_ != 0 || result_ != R_NONE) return "ERR only before the first move";
    if (!pwrOn_) return "ERR no servo power";
    uint8_t nb[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    int rc = chooseMove(nb, PX, set_.difficulty == 1, set_.randomTies, rng_);
    nb[rc] = PX;
    plan_.clear();
    addMark(plan_, rc, PX);
    addPark(plan_);
    if (const char* e = startJob(now, J_TURN)) return e;
    memcpy(board_, nb, 9);
    robot_ = PX;
    moves_ = 1;
    return msg("OK robot plays X in %d", rc + 1);
  }

  const char* cmdMove(uint32_t now, int cell) {
    if (cell < 0 || cell > 8) return "ERR cell 1-9";
    if (!pwrOn_) return "ERR no servo power";
    if (busy()) return "ERR busy";
    if (phase_ != PH_PLAY) return phase_ == PH_OVER ? "ERR game over: * for a new card" : "ERR no game: press * twice";
    if (board_[cell]) { startBlink(now); return "ERR occupied"; }
    uint8_t nb[9];
    memcpy(nb, board_, 9);
    uint8_t player = (uint8_t)(3 - robot_);
    nb[cell] = player;
    plan_.clear();
    plan_.hold((uint16_t)PLAYER_WAIT_MS);
    if (set_.drawHuman) addMark(plan_, cell, player);
    int rc = -1;
    if (!winner(nb) && !boardFull(nb)) {
      rc = chooseMove(nb, robot_, set_.difficulty == 1, set_.randomTies, rng_);
      nb[rc] = robot_;
      addMark(plan_, rc, robot_);
    }
    int wl = winLine(nb);
    if (wl >= 0) addWinLine(plan_, wl);
    addPark(plan_);
    if (const char* e = startJob(now, J_TURN)) return e;
    memcpy(board_, nb, 9);
    moves_ += rc >= 0 ? 2 : 1;
    uint8_t w = winner(board_);
    result_ = w ? (w == robot_ ? R_ROBOT : R_PLAYER) : boardFull(board_) ? R_DRAW : R_NONE;
    if (result_ != R_NONE) phase_ = PH_OVER;
    return rc >= 0 ? msg("OK you %d, robot %d", cell + 1, rc + 1) : msg("OK you %d", cell + 1);
  }

  // ---- motion/test commands
  const char* needIdle() const {
    if (!pwrOn_) return "ERR no servo power";
    if (busy()) return "ERR busy";
    return nullptr;
  }

  const char* cmdGrid(uint32_t now) {
    if (const char* e = needIdle()) return e;
    plan_.clear();
    addGrid(plan_);
    addPark(plan_);
    if (const char* e = startJob(now, J_TEST)) return e;
    return "OK grid (test, the game is unchanged)";
  }

  const char* cmdSquare(uint32_t now) {
    if (const char* e = needIdle()) return e;
    const float h = SQUARE_HALF;
    plan_.clear();
    plan_.go(-h, GRID_CY - h, false);
    plan_.go(h, GRID_CY - h, true);
    plan_.go(h, GRID_CY + h, true);
    plan_.go(-h, GRID_CY + h, true);
    plan_.go(-h, GRID_CY - h, true);
    addPark(plan_);
    if (const char* e = startJob(now, J_TEST)) return e;
    return "OK square 60 mm";
  }

  const char* cmdPark(uint32_t now) {
    if (const char* e = needIdle()) return e;
    plan_.clear();
    addPark(plan_);
    if (const char* e = startJob(now, J_PARK)) return e;
    return "OK park";
  }

  const char* cmdPen(uint32_t now, const char* pos) {
    if (!pos || (strcmp(pos, "up") && strcmp(pos, "down"))) return "ERR pen up|down";
    if (const char* e = needIdle()) return e;
    plan_.clear();  // pen test over the grid centre (not on the base plate)
    plan_.go(0.0f, GRID_CY, false);
    if (!strcmp(pos, "down")) plan_.go(0.0f, GRID_CY, true);
    if (const char* e = startJob(now, J_TEST)) return e;
    return msg("OK pen %s over the grid centre (stop or park to leave)", pos);
  }

  const char* cmdUs(uint32_t now, const char* s, const char* v) {
    int j = !s ? -1 : !strcmp(s, "sh") ? SH : !strcmp(s, "el") ? EL : !strcmp(s, "pen") ? PEN : -1;
    int32_t us;
    if (j < 0 || !v || !parseInt(v, us)) return "ERR us sh|el|pen <us>";
    if (us < US_MIN || us > US_MAX) return "ERR us 500-2500";
    if (const char* e = needIdle()) return e;
    uint32_t t0 = wake(now);
    pulses(rawUs_);
    rawUs_[j] = (uint16_t)us;
    raw_ = rawTimed_ = true;
    rawT0_ = t0;
    return msg("OK %s at %d us for 2 s", s, (int)us);
  }

  const char* cmdCentre(uint32_t now) {
    if (const char* e = needIdle()) return e;
    wake(now);
    rawUs_[SH] = rawUs_[EL] = rawUs_[PEN] = US_CENTRE;
    raw_ = true;
    rawTimed_ = false;
    return "OK all three servos held at 1500 us for fitting the horns (stop to leave)";
  }

  // ---- calibration (spec 8)
  const char* cmdCal(uint32_t now, char** a, int n) {
    const char* sub = n > 1 ? a[1] : "";
    if (!sub[0])
      return "calibration: remove the card; cal start; for m = 1..3: cal goto m, jog 1|2 +-1|+-10 until the pen "
             "tip is on cross m, cal capture m; then cal fit, cal save, cal end";
    if (!strcmp(sub, "start")) {
      if (const char* e = needIdle()) return e;
      calMode_ = true;
      capMask_ = 0;
      calMark_ = -1;
      fit_ = Fit();
      return "OK calibration: remove the card, then cal goto 1";
    }
    if (!strcmp(sub, "reset")) {
      if (busy()) return "ERR busy";
      set_.calibrated = 0;
      save_ |= SAVE_SETTINGS;
      return "OK calibration cleared (nominal map)";
    }
    if (!calMode_) return "ERR cal start first";
    if (!strcmp(sub, "end")) { stop(now, "cal end"); return "OK calibration ended"; }
    if (!strcmp(sub, "fit")) {
      if (capMask_ != 7) return "ERR capture all three marks first";
      fit_ = fitCal(markQ_, capUs_, set_.dir);
      if (!fit_.ok) return msg("ERR fit refused (%s): old values kept", fit_.why);
      return msg("OK fit c1=%.1f k1=%.3f c2=%.1f k2=%.3f residual %.1f / %.1f us: cal save", (double)fit_.c[0],
                 (double)fit_.k[0], (double)fit_.c[1], (double)fit_.k[1], (double)fit_.res[0], (double)fit_.res[1]);
    }
    if (!strcmp(sub, "save")) {
      if (!fit_.ok) return "ERR no accepted fit";
      for (int j = 0; j < 2; j++) { set_.c[j] = fit_.c[j]; set_.k[j] = fit_.k[j]; }
      set_.calibrated = 1;
      save_ |= SAVE_SETTINGS;
      return "OK calibration saved";
    }
    int32_t m;
    if (n < 3 || !parseInt(a[2], m) || m < 1 || m > 3) return "ERR mark 1-3";
    if (!strcmp(sub, "goto")) {
      if (!pwrOn_) return "ERR no servo power";
      if (jobKind_ != J_NONE) return "ERR busy";
      rawExit();
      plan_.clear();
      plan_.go(CAL_MARKS[m - 1][0], CAL_MARKS[m - 1][1], false);
      plan_.go(CAL_MARKS[m - 1][0], CAL_MARKS[m - 1][1], true);
      if (const char* e = startJob(now, J_CAL)) return e;
      calMark_ = (int)m - 1;
      return msg("OK going to mark %d", (int)m);
    }
    if (!strcmp(sub, "capture")) {
      if (!raw_ || calMark_ != (int)m - 1) return "ERR cal goto this mark first";
      capUs_[m - 1][0] = rawUs_[SH];
      capUs_[m - 1][1] = rawUs_[EL];
      capMask_ |= 1 << (m - 1);
      return msg("OK mark %d: sh %u us, el %u us", (int)m, rawUs_[SH], rawUs_[EL]);
    }
    return "ERR ?";
  }

  const char* cmdJog(const char* js, const char* ds) {
    int32_t j, d;
    if (!js || !ds || !parseInt(js, j) || !parseInt(ds, d) || (j != 1 && j != 2) || d == 0 || d < -JOG_MAX ||
        d > JOG_MAX)
      return "ERR jog 1|2 <+-1..50>";
    if (!calMode_ || !raw_ || rawTimed_) return "ERR cal goto a mark first";
    int32_t v = (int32_t)rawUs_[j - 1] + d;
    if (v < US_MIN) v = US_MIN;
    if (v > US_MAX) v = US_MAX;
    rawUs_[j - 1] = (uint16_t)v;
    return msg("OK joint %d at %d us", (int)j, (int)v);
  }

  // ---- settings
  const char* cmdSet(const char* k, const char* v, Src src) {
    if (!k || !v) return "ERR set <key> <value>";
    if (!strcmp(k, "wifi")) return "ERR ?";  // the password is set with `wifi` on the console only
    if (busy()) return "ERR busy";
    Settings s = set_;
    int32_t n = 0;
    bool num = parseInt(v, n);
    struct R { const char* name; uint16_t* p16; uint8_t* p8; int32_t lo, hi; };
    R rs[] = {{"pen_up_us", &s.penUpUs, nullptr, 900, 2100}, {"pen_down_us", &s.penDownUs, nullptr, 900, 2100},
              {"pen_ms", &s.penMs, nullptr, 100, 1000},      {"draw_speed", nullptr, &s.drawSpeed, 10, 80},
              {"travel_speed", nullptr, &s.travelSpeed, 20, 150}, {"draw_human", nullptr, &s.drawHuman, 0, 1},
              {"random_ties", nullptr, &s.randomTies, 0, 1}, {"idle_s", &s.idleS, nullptr, 30, 600}};
    bool done = false;
    for (size_t i = 0; i < sizeof(rs) / sizeof(rs[0]); i++) {
      if (strcmp(k, rs[i].name)) continue;
      if (!num || n < rs[i].lo || n > rs[i].hi) return msg("ERR %s %d-%d", k, (int)rs[i].lo, (int)rs[i].hi);
      if (rs[i].p16) *rs[i].p16 = (uint16_t)n; else *rs[i].p8 = (uint8_t)n;
      done = true;
    }
    if (!done) {
      if (!strcmp(k, "difficulty")) {
        if (!strcmp(v, "perfect")) s.difficulty = 0;
        else if (!strcmp(v, "easy")) s.difficulty = 1;
        else return "ERR difficulty perfect|easy";
      } else if (!strcmp(k, "kp_map")) {
        if (!validKpMap(v)) return "ERR kp_map: the 12 keys 123456789*0# in scan order";
        strcpy(s.kpMap, v);
      } else if (!strcmp(k, "rgb_pin")) {
        if (!num || (n != 38 && n != 48)) return "ERR rgb_pin 38|48";
        s.rgbPin = (uint8_t)n;
      } else if (!strcmp(k, "dir1") || !strcmp(k, "dir2")) {
        if (!num || (n != 1 && n != -1)) return "ERR dir 1|-1";
        s.dir[k[3] - '1'] = (int8_t)n;
      } else if (!strcmp(k, "c1") || !strcmp(k, "k1") || !strcmp(k, "c2") || !strcmp(k, "k2")) {
        return "ERR set by the calibration (cal)";
      } else {
        return "ERR unknown setting";
      }
    }
    if (!validSettings(s)) return "ERR invalid";
    set_ = s;
    save_ |= SAVE_SETTINGS;
    (void)src;
    return msg("OK %s=%s", k, v);
  }

  const char* getLine() {
    return msg("pen_up_us=%u pen_down_us=%u pen_ms=%u draw_speed=%u travel_speed=%u draw_human=%u difficulty=%s "
               "random_ties=%u kp_map=%s rgb_pin=%u idle_s=%u dir1=%d dir2=%d calibrated=%u c1=%.1f k1=%.3f "
               "c2=%.1f k2=%.3f",
               set_.penUpUs, set_.penDownUs, set_.penMs, set_.drawSpeed, set_.travelSpeed, set_.drawHuman,
               set_.difficulty ? "easy" : "perfect", set_.randomTies, set_.kpMap, set_.rgbPin, set_.idleS,
               set_.dir[0], set_.dir[1], set_.calibrated, (double)mapC(set_, SH), (double)mapK(set_, SH),
               (double)mapC(set_, EL), (double)mapK(set_, EL));
  }

  void boardText(char* s) const {
    for (int i = 0; i < 9; i++) s[i] = board_[i] == PX ? 'X' : board_[i] == PO ? 'O' : '.';
    s[9] = 0;
  }

  const char* stateLine() {
    char b[10];
    boardText(b);
    uint16_t us[3];
    pulses(us);
    return msg("state %s board %s robot %c moves %d vservo %u mV pulses %s us %u %u %u calibrated %u wifi %s",
               stateName(), b, robot_ == PX ? 'X' : 'O', moves_, (unsigned)vMv_,
               pwrOn_ && awake_ ? "on" : "off", us[SH], us[EL], us[PEN], set_.calibrated, wifi_[0] ? "on" : "off");
  }

  const char* execTok(uint32_t now, char** a, int n, Src src) {
    if (n == 0) return "";
    const char* c = a[0];
    if (!strcmp(c, "help"))
      return "commands: state, new, first, move <1-9>, stop, park, grid, square, pen up|down, us sh|el|pen <us>, "
             "centre, cal [start|goto m|capture m|fit|save|end|reset], jog 1|2 <+-n>, keys, get, set <key> <value>, "
             "wifi <password>, wifi off";
    if (!strcmp(c, "state")) return stateLine();
    if (!strcmp(c, "stop")) { stop(now, "command"); return "OK stop"; }
    if (!strcmp(c, "wifi")) {
      if (src != SRC_CONSOLE) return "ERR ?";
      if (n < 2) return "ERR wifi <password> | wifi off";
      if (!strcmp(a[1], "off")) {
        wifi_[0] = 0;
        save_ |= SAVE_WIFI;
        return "OK wifi off";
      }
      if (n > 2 || !validPassword(a[1])) return "ERR password: 8-63 printable characters, no spaces";
      strcpy(wifi_, a[1]);
      save_ |= SAVE_WIFI;
      return "OK wifi password stored (not shown); access point starting";
    }
    if (!strcmp(c, "keys")) {
      if (busy()) return "ERR busy";
      keysTest_ = true;
      keysT0_ = now;
      return "OK keys test for 20 s: press each key, the row and column are printed";
    }
    if (!strcmp(c, "get")) return getLine();
    if (!strcmp(c, "set")) return cmdSet(n > 1 ? a[1] : nullptr, n > 2 ? a[2] : nullptr, src);
    if (!strcmp(c, "new")) return cmdNew(now);
    if (!strcmp(c, "first")) return cmdFirst(now);
    if (!strcmp(c, "move")) {
      int32_t k;
      if (n < 2 || !parseInt(a[1], k) || k < 1 || k > 9) return "ERR move 1-9";
      return cmdMove(now, (int)k - 1);
    }
    if (!strcmp(c, "grid")) return cmdGrid(now);
    if (!strcmp(c, "square")) return cmdSquare(now);
    if (!strcmp(c, "park")) return cmdPark(now);
    if (!strcmp(c, "pen")) return cmdPen(now, n > 1 ? a[1] : nullptr);
    if (!strcmp(c, "us")) return cmdUs(now, n > 1 ? a[1] : nullptr, n > 2 ? a[2] : nullptr);
    if (!strcmp(c, "centre")) return cmdCentre(now);
    if (!strcmp(c, "cal")) return cmdCal(now, a, n);
    if (!strcmp(c, "jog")) return cmdJog(n > 1 ? a[1] : nullptr, n > 2 ? a[2] : nullptr);
    return "ERR ? (help)";
  }

  // ---- RGB status
  void colour(uint32_t now, Outputs& o) const {
    uint8_t r = 0, g = 0, b = 0;
    if (blink_ && !elapsed(now, blinkT0_, BLINK_MS)) {
      if (((now - blinkT0_) / 100) % 2 == 0) r = 255;  // refusal: fast red blink
    } else if (!pwrOn_) {
      if ((now / 500) % 2 == 0) r = 255;  // no servo power: slow red blink
    } else if (keysTest_) {
      g = b = 255;
    } else if (calMode_ || raw_ || jobKind_ == J_TEST || jobKind_ == J_CAL) {
      if ((now / 250) % 2 == 0) g = b = 255;  // test / calibration: cyan blink
    } else if (jobKind_ != J_NONE) {
      r = 128; b = 255;  // drawing / moving: purple
    } else if (stopped_ || phase_ == PH_IDLE) {
      r = g = b = 40;
    } else if (phase_ == PH_NEW_CARD) {
      b = 255;
    } else if (phase_ == PH_PLAY) {
      r = 255; g = 140;  // your move: yellow
    } else if (result_ == R_ROBOT) {
      g = 255;
    } else if (result_ == R_DRAW) {
      r = g = b = 255;
    } else {
      r = 255; b = 160;  // player win (easy mode only): magenta
    }
    o.r = r; o.g = g; o.b = b;
  }

  const char* json(const char* reply, bool withToken = false) {
    char b[10];
    boardText(b);
    uint16_t us[3];
    pulses(us);
    const char* res = result_ == R_ROBOT ? "robot" : result_ == R_PLAYER ? "player" : result_ == R_DRAW ? "draw" : "";
    int wl = result_ != R_NONE && result_ != R_DRAW ? winLine(board_) : -1;
    snprintf(json_, sizeof(json_),
             "{\"state\":\"%s\",\"board\":\"%s\",\"robot\":\"%c\",\"moves\":%d,\"result\":\"%s\",\"win\":%d,"
             "\"vservo\":%u,\"power\":%d,\"pulses\":%d,\"busy\":%d,\"x\":%.1f,\"y\":%.1f,\"pen\":%d,"
             "\"us\":[%u,%u,%u],\"calibrated\":%u,\"cal\":{\"on\":%d,\"mark\":%d,\"cap\":%d,\"fit\":%d,"
             "\"why\":\"%s\"},\"k\":%u,"
             "\"set\":{\"pen_up_us\":%u,\"pen_down_us\":%u,\"pen_ms\":%u,\"draw_speed\":%u,\"travel_speed\":%u,"
             "\"draw_human\":%u,\"difficulty\":\"%s\",\"random_ties\":%u,\"kp_map\":\"%s\",\"rgb_pin\":%u,"
             "\"idle_s\":%u,\"dir1\":%d,\"dir2\":%d},\"reply\":\"%s\"}",
             stateName(), b, robot_ == PX ? 'X' : 'O', moves_, res, wl, (unsigned)vMv_, pwrOn_ ? 1 : 0,
             pwrOn_ && awake_ ? 1 : 0, busy() ? 1 : 0, (double)cur_[0], (double)cur_[1], penDown_ ? 1 : 0, us[SH],
             us[EL], us[PEN], set_.calibrated, calMode_ ? 1 : 0, calMark_ + 1, capMask_, fit_.ok ? 1 : 0, fit_.why,
             withToken ? (unsigned)token_ : 0u, set_.penUpUs, set_.penDownUs, set_.penMs, set_.drawSpeed, set_.travelSpeed,
             set_.drawHuman, set_.difficulty ? "easy" : "perfect", set_.randomTies, set_.kpMap, set_.rgbPin,
             set_.idleS, set_.dir[0], set_.dir[1], reply);
    return json_;
  }
};

}  // namespace ttt
