// Host build of the robot's web API for testing the page in a desktop browser (no board).
// Copyright (c) 2026 Hawkridge. MIT licence, see firmware/LICENSE.
//
// Reads requests on stdin, one per line: "<path>\t<query>", and answers each with one JSON line. Between requests the
// 5 ms control step runs on the wall clock (times a speed factor), so strokes, holds and timeouts behave as on the
// board. Extra paths for tests: "/host/rail" with "mv=<servo rail mV>" sets the simulated rail (default 5000);
// "/host/speed" with "x=<1..50>" runs the simulated clock faster. Started by serve_page.py; see firmware/README.md.
#include <stdio.h>
#include <string.h>
#include <sys/select.h>
#include <time.h>
#include <unistd.h>

#include <string>

#include "ttt_logic.h"

static uint64_t wallMs() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

int main() {
  ttt::Robot robot;
  ttt::Inputs in;
  in.vservoPinMv = 2500;
  uint32_t now = 1000;
  uint64_t simMs = 0, wall = wallMs();
  int speed = 1;
  robot.begin(now, 0x5eed1234u);
  robot.tick(now, in);
  std::string buf;
  for (;;) {
    uint64_t w = wallMs();
    simMs += (w - wall) * (uint64_t)speed;
    wall = w;
    while (simMs >= TICK_MS) {
      simMs -= TICK_MS;
      now += TICK_MS;
      robot.tick(now, in);
      if (robot.event()) { fprintf(stderr, "event %s\n", robot.event()); robot.clearEvent(); }
    }
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(0, &fds);
    timeval tv = {0, 2000};
    if (select(1, &fds, nullptr, nullptr, &tv) <= 0) continue;
    char c[512];
    ssize_t n = read(0, c, sizeof(c));
    if (n <= 0) return 0;
    buf.append(c, (size_t)n);
    size_t nl;
    while ((nl = buf.find('\n')) != std::string::npos) {
      std::string line = buf.substr(0, nl);
      buf.erase(0, nl + 1);
      size_t a = line.find('\t');
      std::string path = line.substr(0, a), query = a == std::string::npos ? "" : line.substr(a + 1);
      char v[12];
      int32_t x;
      if (path == "/host/rail") {
        if (ttt::queryArg(query.c_str(), "mv", v, sizeof(v)) && ttt::parseInt(v, x) && x >= 0 && x <= 6000)
          in.vservoPinMv = (uint16_t)(x / 2);
        printf("{\"reply\":\"OK\"}\n");
      } else if (path == "/host/speed") {
        if (ttt::queryArg(query.c_str(), "x", v, sizeof(v)) && ttt::parseInt(v, x) && x >= 1 && x <= 50) speed = x;
        printf("{\"reply\":\"OK\"}\n");
      } else {
        printf("%s\n", robot.api(now, path.c_str(), query.c_str()));
      }
      fflush(stdout);
    }
  }
}
