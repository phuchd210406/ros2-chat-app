# 2D PID Tuning — Implementation Notes

## Tier 1: reach any setpoint within 9 seconds

Standard PID on both axes, plus one extra trick on depth: at any submerged
depth in this sim, buoyancy exceeds gravity by a constant ~2 N, so the
vehicle is always trying to float up. Fighting that with the integral term
alone works but is slow (~25 s to settle). Instead, `self.bias = 2.0` is
subtracted as a feedforward term on every tick, cancelling that constant
force so the PID only has to handle the transient error. That alone cut
settling time from ~25 s down to consistently 6-9 s.

Also note `thrust_depth` is "upwards positive" per the README, but a
positive depth error means "go deeper", so the depth PID output is
negated before publishing (the X axis needs no such flip or bias, since
there's no constant horizontal disturbance).

Gains used: `KP_depth=3.0, KI_depth=0.15, KD_depth=2.0`,
`KP_x=3.0, KI_x=0.15, KD_x=1.8`. Both axes use conditional-integration
anti-windup (stop accumulating the integral once the output is saturated
at ±4, so a large initial error doesn't cause overshoot later).

**Testing:** reimplemented `Motion.update()`'s exact physics in a plain
Python script (no ROS2/pygame needed) to tune and validate offline.
Ran it against ~10 different setpoints spanning the reachable area
(depth 0-15 m, x 0-8.33 m) with random process noise included. Worst
observed settling time was 8.85 s, consistently under the 9 s target
across repeated random seeds.