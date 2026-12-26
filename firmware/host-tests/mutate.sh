#!/bin/bash
# Mutation check for ttt_logic.h: each mutant changes one rule with sed; the host tests must fail for every one.
# Usage: host-tests/mutate.sh [workdir]   (default: ${TMPDIR:-/tmp}/ttt-mut; nothing is written next to the sources)
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
SRC=$HERE/../ttt
W=${1:-${TMPDIR:-/tmp}/ttt-mut}
mkdir -p "$W"
cp "$SRC/config.h" "$W/config.h"

esc() { printf '%s' "$1" | sed -e 's/[]\/$*.^[]/\\&/g'; }
escr() { printf '%s' "$1" | sed -e 's/[\/&]/\\&/g'; }

killed=0
total=0
mut() {  # name, exact one-line text, replacement
  local name=$1 a=$2 b=$3 n
  total=$((total + 1))
  n=$(grep -cF -- "$a" "$SRC/ttt_logic.h")
  if [ "$n" != 1 ]; then
    echo "$name: PATTERN FOUND $n TIMES (script error)"
    return
  fi
  sed -e "s/$(esc "$a")/$(escr "$b")/" "$SRC/ttt_logic.h" > "$W/ttt_logic.h"
  if cmp -s "$SRC/ttt_logic.h" "$W/ttt_logic.h"; then
    echo "$name: NOT APPLIED (script error)"
    return
  fi
  if ! g++ -std=c++11 -O1 -I"$W" -o "$W/t" "$HERE/test_ttt_logic.cpp" -lm 2> "$W/cc.log"; then
    echo "$name: killed (does not compile)"
    killed=$((killed + 1))
    return
  fi
  local res last
  res=$(timeout 300 "$W/t")
  local rc=$?
  last=$(printf '%s\n' "$res" | tail -1)
  if [ $rc -ne 0 ]; then
    echo "$name: killed ($last)"
    killed=$((killed + 1))
  else
    echo "$name: SURVIVED ($last)"
  fi
}

# game
mut "minimax sign" "if (w) return w == robot ? 10 - depth : depth - 10;" "if (w) return w == robot ? depth - 10 : 10 - depth;"
mut "late wins preferred" "if (w) return w == robot ? 10 - depth : depth - 10;" "if (w) return w == robot ? 10 + depth : depth - 10;"
mut "both sides maximise" "bool maxing = toMove == robot;" "bool maxing = true;"
mut "pruning too early" "if (alpha >= beta) break;" "if (alpha >= beta - 3) break;"
mut "ties not random" "return randomTies ? best[xorshift(rng) % (uint32_t)n] : best[0];" "return best[0];"
mut "easy 60 % random" "if (easy && (int)(xorshift(rng) % 100) < EASY_RANDOM_PCT)" "if (easy && (int)(xorshift(rng) % 100) < 2 * EASY_RANDOM_PCT)"
mut "random_ties default off" "s.randomTies = 1;" "s.randomTies = 0;"
mut "occupied cell accepted" "if (board_[cell]) { startBlink(now); return \"ERR occupied\"; }" "if (false) { startBlink(now); return \"ERR occupied\"; }"
mut "# after the first move" "if (phase_ != PH_PLAY || moves_ != 0 || result_ != R_NONE) return \"ERR only before the first move\";" "if (phase_ != PH_PLAY || result_ != R_NONE) return \"ERR only before the first move\";"
mut "no win line" "if (wl >= 0) addWinLine(plan_, wl);" "if (false) addWinLine(plan_, wl);"
mut "player mark always drawn" "if (set_.drawHuman) addMark(plan_, cell, player);" "if (true) addMark(plan_, cell, player);"
mut "no 700 ms wait" "plan_.hold((uint16_t)PLAYER_WAIT_MS);" "plan_.hold(0);"
mut "drawing does not block keys" "bool busy() const { return jobKind_ != J_NONE || raw_ || calMode_ || keysTest_; }" "bool busy() const { return raw_ || calMode_ || keysTest_; }"
# geometry and drawing
mut "cell layout mirrored" "x = (float)(1 - i % 3) * CELL;" "x = (float)(i % 3 - 1) * CELL;"
mut "other elbow branch" "float a2 = (float)ELBOW_SIGN * acosf(c2);" "float a2 = -(float)ELBOW_SIGN * acosf(c2);"
mut "O drawn as a half circle" "for (int k = 1; k <= O_SEGMENTS; k++) {" "for (int k = 1; k <= O_SEGMENTS / 2; k++) {"
mut "win line not extended" "x0 = ax - dx * WIN_EXT_MM; y0 = ay - dy * WIN_EXT_MM;" "x0 = ax; y0 = ay;"
# window and pre-check
mut "joint window ignored" "if (fabsf(q1 - Q1_MID) > Q_WINDOW || fabsf(q2 - Q2_MID) > Q_WINDOW) return false;" "if (false) return false;"
mut "pulse window ignored" "return u1 >= US_MIN && u1 <= US_MAX && u2 >= US_MIN && u2 <= US_MAX;" "return true;"
mut "pre-check end points only" "int n = (int)ceilf(len / MAX_STEP_MM);" "int n = 1;"
mut "pen down outside allowed" "if (o.pen && !inDrawRect(x, y)) {" "if (false) {"
mut "targets outside allowed" "if (!inDrawRect(o.x, o.y) && !isPark(o.x, o.y) && markAt(o.x, o.y) < 0) {" "if (false) {"
# motion
mut "no pen settle" "waitUntil_ = now + set_.penMs;" "waitUntil_ = now;"
mut "pen-down step not capped" "if (penDown_ && step > MAX_STEP_MM) step = MAX_STEP_MM;" "if (false) step = MAX_STEP_MM;"
mut "joint rate ignored" "if (dq <= rate) break;" "if (true) break;"
mut "travel at draw speed" "float step = (float)(penDown_ ? set_.drawSpeed : set_.travelSpeed) * (float)FRAME_MS / 1000.0f;" "float step = (float)set_.drawSpeed * (float)FRAME_MS / 1000.0f;"
# stop
mut "stop keeps the pen down" "penDown_ = false;  // pen up at once" "penDown_ = penDown_;  // pen up at once"
mut "stop without hold" "uint32_t hold = set_.penMs > STOP_HOLD_MS ? set_.penMs : STOP_HOLD_MS;" "uint32_t hold = 0;"
mut "stop keeps a new card" "if (phase_ == PH_NEW_CARD) phase_ = PH_IDLE;  // stop cancels a new card" "if (false) phase_ = PH_IDLE;"
# safe boot and power
mut "boot order shoulder first" "static const int ORDER[3] = {PEN, SH, EL};" "static const int ORDER[3] = {SH, EL, PEN};"
mut "centre pulse first" "h.write(j, dutyFromUs(us[j]));  // first pulse = park pulse" "h.write(j, dutyFromUs(US_CENTRE));  // first pulse = park pulse"
mut "attach without pin LOW" "      h.pinLow(j);" "      ;"
mut "power loss keeps pulses on one servo" "for (int j = 0; j < 3; j++) h.write(j, 0);  // no pulses: servo power lost or resting" "for (int j = 0; j < 2; j++) h.write(j, 0);"
mut "rail on at 4.3 V" "if (vMv_ >= VS_ON_MV) {" "if (vMv_ >= VS_OFF_MV) {"
mut "no 1 s power-on hold" "if (elapsed(now, highSince_, VS_ON_MS)) powerUp(now);" "if (true) powerUp(now);"
mut "power-off after 100 ms" "if (elapsed(now, lowSince_, VS_OFF_MS)) powerDown(now);" "if (elapsed(now, lowSince_, VS_OFF_MS / 2)) powerDown(now);"
mut "no rail filter" "vMv_ = s * VS_DIV / (uint32_t)vsN_;" "vMv_ = (uint32_t)pinMv * VS_DIV;"
mut "no wake hold" "wakeUntil_ = now + WAKE_MS;" "wakeUntil_ = now;"
mut "idle rest at 60 s" "else if (elapsed(now, idleSince_, (uint32_t)set_.idleS * 1000u)) {" "else if (elapsed(now, idleSince_, (uint32_t)set_.idleS * 500u)) {"
mut "us test 1 s" "if (raw_ && rawTimed_ && !before(now, rawT0_) && elapsed(now, rawT0_, US_TEST_MS)) {" "if (raw_ && rawTimed_ && elapsed(now, rawT0_, US_TEST_MS / 2)) {"
# keypad
mut "debounce 25 ms" "if (v != deb && elapsed(now, candT, DEBOUNCE_MS)) {" "if (v != deb && elapsed(now, candT, DEBOUNCE_MS - 5)) {"
mut "two-key scans accepted" "else if (mask & (mask - 1)) v = -2;  // two or more keys: ghosting risk, ignore" "else if (false) v = -2;"
mut "kp_map ignored" "char c = set_.kpMap[idx];" "char c = KP_MAP_DEF[idx];"
# calibration
mut "fit slope 2 % off" "f.k[j] = sxy / sxx;" "f.k[j] = sxy / sxx * 1.02f;"
mut "residual limit 45 us" "if (f.res[j] > CAL_RES_MAX) {" "if (f.res[j] > 3 * CAL_RES_MAX) {"
mut "k range not checked" "inline bool kOk(float k) { return fabsf(k) >= CAL_K_MIN && fabsf(k) <= CAL_K_MAX; }" "inline bool kOk(float k) { return k == k; }"
mut "direction not checked" "if ((f.k[j] > 0) != (dir[j] > 0)) {" "if (false) {"
mut "capture at another mark" "if (!raw_ || calMark_ != (int)m - 1) return \"ERR cal goto this mark first\";" "if (!raw_) return \"ERR cal goto this mark first\";"
# console, web
mut "web may set wifi" "if (src != SRC_CONSOLE) return \"ERR ?\";" "if (false) return \"ERR ?\";"
mut "64-character password" "if (n < 8 || n > 63) return false;" "if (n < 8 || n > 64) return false;"
mut "old page token accepted" "if (!queryArg(query, \"t\", v1, sizeof(v1)) || !parseInt(v1, t) || !token_ || (uint32_t)t != token_)" "if (!queryArg(query, \"t\", v1, sizeof(v1)) || !parseInt(v1, t) || !token_)"
mut "over-long line truncated" "if (lineLen_ >= CONSOLE_LINE_LEN) { over_ = true; return; }" "if (lineLen_ >= CONSOLE_LINE_LEN) { over_ = false; return; }"
mut "millis wrap unsafe" "inline bool elapsed(uint32_t now, uint32_t start, uint32_t interval) { return (uint32_t)(now - start) >= interval; }" "inline bool elapsed(uint32_t now, uint32_t start, uint32_t interval) { return now >= start + interval; }"

echo "$killed/$total mutants killed"
[ "$killed" = "$total" ]
