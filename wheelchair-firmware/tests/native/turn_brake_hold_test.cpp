// Host test for turn_brake_hold.h (the outside-wheel hold while turning and slowing).
#include <cstdio>
#include <cmath>
#include "turn_brake_hold.h"

static int failures = 0, total = 0;
static void check(bool ok, const char *what)
{
  ++total;
  if (!ok)
  {
    ++failures;
    std::printf("FAIL: %s\n", what);
  }
}
static bool near(float a, float b) { return std::fabs(a - b) < 1e-3f; }

int main()
{
  using turnbrake::holdOutside;
  const float NoPlug = 15.0f, Max = 155.4f;

  // 11/22 intent: both wheels forward, slowing while turning right. The outside
  // (left) wheel wants 40 but rolls at 80: held at 80 so the inside wheel turns the chair.
  check(near(holdOutside(40, 80, 60, 85, NoPlug, Max), 80), "forward turn while slowing: outside held at measured");
  // Reverse travel, mirrored.
  check(near(holdOutside(-40, -80, -60, -85, NoPlug, Max), -80), "reverse turn while slowing: outside held at measured");
  // Speeding up: command above measured passes through.
  check(near(holdOutside(100, 80, 70, 80, NoPlug, Max), 100), "accelerating: no hold");

  // 2026-12-01 19:59:48 runaway: spin left (right wheel outside at +68..+108,
  // left wheel at -28..-64), rider asks full reverse. Wheels roll opposite ways:
  // no hold, the right wheel gets its (lower) command and brakes.
  check(near(holdOutside(10.4f, 98.8f, -52.2f, 98.6f, NoPlug, Max), 10.4f), "spin in place: no hold (wheels opposite)");
  check(near(holdOutside(-24.7f, 107.9f, -63.0f, 102.3f, NoPlug, Max), -24.7f), "reverse request mid-spin: no hold");

  // No ratchet: same-direction hold never rises above last tick's command, even
  // if the measured speed creeps up (chair rotation, rider push).
  float sent = 80.0f;
  for (int i = 0; i < 20; ++i)
  {
    const float measured = 80.0f + 2.0f * i; // pushed faster every tick
    sent = holdOutside(30.0f, measured, 50.0f, sent, NoPlug, Max);
    check(sent <= 80.0f + 1e-3f, "hold never ratchets up");
  }
  // Reverse, same property.
  sent = -80.0f;
  for (int i = 0; i < 20; ++i)
    sent = holdOutside(-30.0f, -80.0f - 2.0f * i, -50.0f, sent, NoPlug, Max);
  check(sent >= -80.0f - 1e-3f, "reverse hold never ratchets");

  // Inside wheel nearly stopped (pivot-ish): no hold.
  check(near(holdOutside(20, 60, 5, 60, NoPlug, Max), 20), "inside wheel under noPlug: no hold");
  // Never above maxRpm.
  check(holdOutside(0, 200, 150, 300, NoPlug, Max) <= Max + 1e-3f, "capped at maxRpm");

  std::printf("turn_brake_hold: TOTAL %d / PASS %d / FAIL %d\n", total, total - failures, failures);
  return failures ? 1 : 0;
}
