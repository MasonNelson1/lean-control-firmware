#pragma once

#include <math.h>

// Turning while slowing (court 2026-11-22 18:03): both wheels sit on the
// battery's regen limit, so commanding the inside wheel even lower can't slow it
// more and the chair goes straight. Holding the OUTSIDE wheel at its measured
// speed (not braking it) lets the inside wheel's braking turn the chair.
//
// Fixed 2026-12-01 (runaway while Mason rode, 19:59:35 and 19:59:48): the hold
// also fired in a spin in place and when the rider asked for reverse. The
// outside wheel's command was then set to its own measured speed every tick, so
// it never braked, and any push on it (the chair's own rotation, the rider) was
// locked in as the new command: the right wheel ratcheted 68 -> 108 RPM forward
// while commanded full reverse. Now the hold only applies while BOTH wheels roll
// the same way above noPlugRpm (real travel, not a pivot), and the held command
// can never rise above what that wheel was sent last tick, so it can only fall.
namespace turnbrake
{
// outsideCmd: what the smoother/turn logic wants for the outside wheel (RPM).
// outsideMeas / insideMeas: measured wheel RPM. lastSentOutside: the command
// that wheel was actually sent on the previous tick. Returns the command to send.
inline float holdOutside(float outsideCmd, float outsideMeas, float insideMeas, float lastSentOutside,
                         float noPlugRpm, float maxRpm)
{
  const bool forward = outsideMeas > noPlugRpm && insideMeas > noPlugRpm;
  const bool reverse = outsideMeas < -noPlugRpm && insideMeas < -noPlugRpm;
  if (forward && outsideCmd < outsideMeas)
  {
    // Hold at the measured speed, but never above last tick's command: no ratchet.
    const float ceiling = lastSentOutside > 0.0f ? fminf(outsideMeas, lastSentOutside) : outsideMeas;
    return fmaxf(outsideCmd, fminf(ceiling, maxRpm));
  }
  if (reverse && outsideCmd > outsideMeas)
  {
    const float floorRpm = lastSentOutside < 0.0f ? fmaxf(outsideMeas, lastSentOutside) : outsideMeas;
    return fminf(outsideCmd, fmaxf(floorRpm, -maxRpm));
  }
  return outsideCmd;
}
} // namespace turnbrake
