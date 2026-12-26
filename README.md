# motionlab

<p align="center">
  <img alt="ci" src="https://github.com/youssef-volt/motionlab/actions/workflows/ci.yml/badge.svg">
</p>

A servo axis asked to move somewhere has two questions to answer before it moves: how fast can it get
there, and how far off the path is it while it tries. Both have closed forms, and this repository
writes them out rather than tuning them.

The first is the profile. A point-to-point move under a speed limit and an acceleration limit is a
trapezoid: accelerate, cruise, decelerate, with the move time `d/v + v/a` when the move is long enough
to reach the speed limit and `2 sqrt(d/a)` when it is not. Add a jerk limit and every corner of that
trapezoid is rounded, which costs time at both ends of the move and costs most on the moves that are
too short to reach the speed limit anyway. The profile here is built from the limits in closed form,
segment by segment, so the answer for a given move is a number, not the output of a search.

The second is the error the axis carries while it follows the profile. A velocity-command drive
modelled as a first-order lag, `tau x'' + x' = u`, under proportional position control `u = Kp (r - x)`
sits at a steady following error of `v / Kp` at constant speed, and the whole of that error disappears
when the velocity command is fed forward. What does not disappear is the cost of the update period:
the controller only sees a new reference every millisecond or so, and a staircase reference lags the
curve it is meant to follow by half a period.

Everything below is generated from `motionlab/bench.py` and checked against it by
`python3 -m motionlab.check`, so a number in this file that the code cannot produce fails the build. That command is also the whole of `.github/workflows/ci.yml`, so the badge above is this check running on every push rather than a claim about it.

## The acceleration-limited profile

The limits here are one axis: a 5 mm ball screw on a 3000 rpm servo, so 250 mm/s at the screw and
2 m/s² of acceleration. They are the profile's inputs, not a claim about a machine, and the jerk
section below sweeps the third limit rather than picking it.

<!-- MOTIONLAB:BEGIN trapezoid -->
### The acceleration-limited profile

| move, mm | peak speed, mm/s | time, ms | closed form, ms | difference, ns | cruises |
| ---: | ---: | ---: | ---: | ---: | :---: |
| 300 | 250.0 | 1325.0 | 1325.0 | 0.00 | yes |
| 50 | 250.0 | 325.0 | 325.0 | 0.00 | yes |
| 10 | 141.4 | 141.4 | 141.4 | 0.00 | **no** |

A move long enough to reach the speed limit takes `d/v + v/a`; a shorter one never gets there, turns over at `sqrt(d a)`, and takes `2 sqrt(d/a)`. The two forms meet at `d = v^2/a`, which is 31.2 mm on this axis. The 50 mm row sits just above that boundary, so its cruise is only 75 ms and most of the move is ramp; the 10 mm row is below it and never reaches the speed limit at all. The difference column is the code against the written-out form, not the code against itself.
<!-- MOTIONLAB:END trapezoid -->

## The same moves with a jerk limit

<!-- MOTIONLAB:BEGIN scurve -->
### The same moves with a jerk limit

| move, mm | peak speed, mm/s | peak accel, m/s² | time, ms | segments | accel-limited, ms | cost, ms | cost |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 300 | 250.0 | 2.00 | 1365.0 | 7 | 1325.0 | +40.0 | 3.0% |
| 50 | 250.0 | 2.00 | 365.0 | 7 | 325.0 | +40.0 | 12.3% |
| 10 | 107.0 | 2.00 | 187.0 | 6 | 141.4 | +45.5 | 32.2% |

The jerk limit costs time at both ends of the move, and the short move pays for it twice over: it never reaches the speed limit either. The segment count is the shape of the answer - seven when there is a cruise, six when the speed limit is missed but the acceleration limit is reached, four when neither is.
<!-- MOTIONLAB:END scurve -->

## Where the jerk limit stops binding

<!-- MOTIONLAB:BEGIN jerk -->
### Where the jerk limit stops binding

| jerk limit, m/s³ | peak speed, mm/s | peak accel, m/s² | time, ms | over accel-limited, µs |
| ---: | ---: | ---: | ---: | ---: |
| 5 | 250.0 | 2.000 | 1647.214 | 322213.6 |
| 10 | 250.0 | 2.000 | 1516.228 | 191227.8 |
| 16 | 250.0 | 2.000 | 1450.000 | 125000.0 |
| 20 | 250.0 | 2.000 | 1425.000 | 100000.0 |
| 30 | 250.0 | 2.000 | 1391.667 | 66666.7 |
| 50 | 250.0 | 2.000 | 1365.000 | 40000.0 |
| 100 | 250.0 | 2.000 | 1345.000 | 20000.0 |
| 300 | 250.0 | 2.000 | 1331.667 | 6666.7 |
| 1000 | 250.0 | 2.000 | 1327.000 | 2000.0 |
| 10000 | 250.0 | 2.000 | 1325.200 | 200.0 |
| 100000 | 250.0 | 2.000 | 1325.020 | 20.0 |

Two limits bind in turn. Below `a^2/v` = 16 m/s³ the acceleration limit is never reached and the profile is a triangle in jerk; above it the acceleration limit binds and only the ends of the ramp are rounded. The last row is 20.0 µs over the acceleration-limited time and falling as `1/j`, which is the check that the two profiles are the same family: raise the jerk limit and the jerk-limited answer has to come back to the accel-limited one. Nothing here is a design number: a real machine sits somewhere on this table, and which row it sits on is a question about its drive, not about this model.
<!-- MOTIONLAB:END jerk -->

## What the servo actually sees

The plant is `tau x'' + x' = u` with `tau` = 5 ms, the shape a velocity loop presents to a position
loop, and the controller is `u = Kp (r - x)` with no feedforward. The simulation runs at 20 µs and the
controller reads a new reference every update period, so the loop itself is resolved and only the
reference is a staircase.

<!-- MOTIONLAB:BEGIN sampling -->
### What the servo actually sees

| update period, ms | mean error in cruise, µm | closed form, µm | difference, µm | one count reads as, mm/s |
| ---: | ---: | ---: | ---: | ---: |
| 0.10 | 5011.7 | 5012.5 | -0.8 | 12.50 |
| 0.25 | 5030.0 | 5031.2 | -1.2 | 5.00 |
| 0.50 | 5061.7 | 5062.5 | -0.8 | 2.50 |
| 1.00 | 5124.2 | 5125.0 | -0.8 | 1.25 |
| 2.00 | 5249.2 | 5250.0 | -0.8 | 0.62 |
| 4.00 | 5499.2 | 5500.0 | -0.8 | 0.31 |
| 8.00 | 5999.2 | 6000.0 | -0.8 | 0.16 |

The controller only sees a new reference every update period, so the reference it follows is a staircase and the staircase lags the curve by half a period on average. That is the second term in the closed form, `v (1 - ff) / Kp + v T / 2`, and it is not a small correction: at 1 ms it adds 125 µm to the 5 mm the gain alone would leave, and at 8 ms it is a millimetre. The loop is the same in every row - Kp, tau and the simulation step are fixed - so the whole movement in the first column is the update period, and the last column is the price of getting the update period down: one encoder count over a shorter period is a larger velocity, so a fast update buys tracking accuracy with speed noise.

A move that starts and ends at rest has one mercy: the end-point error of a sampled velocity nearly cancels, because the left-hand rule's first-order term goes as the velocity at the two ends and both are zero. What survives is set by whether the update period divides the move time at all - when it does, the end-point error is zero to the last digit of a double, and when it does not, the partial last period leaves a residue of a couple of micrometres. `motionlab.motion.sample` computes both rules and the suite holds both of those, which is why the design number here is the error in cruise, not the error at the end.
<!-- MOTIONLAB:END sampling -->

## The error that follows the profile

<!-- MOTIONLAB:BEGIN following -->
### The error that follows the profile

| Kp, 1/s | feedforward | closed form, µm | simulated, µm | difference, nm |
| ---: | ---: | ---: | ---: | ---: |
| 10 | 0.0 | +25000.00 | +24999.65 | 352.5 |
| 10 | 0.5 | +12500.00 | +12499.83 | 166.4 |
| 10 | 0.9 | +2500.00 | +2499.98 | 17.6 |
| 10 | 1.0 | +0.00 | +0.02 | 19.6 |
| 20 | 0.0 | +12500.00 | +12500.00 | 0.0 |
| 20 | 0.5 | +6250.00 | +6250.00 | 0.0 |
| 20 | 0.9 | +1250.00 | +1250.00 | 0.0 |
| 20 | 1.0 | +0.00 | +0.00 | 0.0 |
| 50 | 0.0 | +5000.00 | +5000.00 | 0.0 |
| 50 | 0.5 | +2500.00 | +2500.00 | 0.0 |
| 50 | 0.9 | +500.00 | +500.00 | 0.0 |
| 50 | 1.0 | +0.00 | -0.00 | 0.0 |
| 100 | 0.0 | +2500.00 | +2500.00 | 0.0 |
| 100 | 0.5 | +1250.00 | +1250.00 | 0.0 |
| 100 | 0.9 | +250.00 | +250.00 | 0.0 |
| 100 | 1.0 | +0.00 | -0.00 | 0.0 |

At constant velocity the lag of the plant drops out of the error equation and `e = v (1 - ff) / Kp` exactly, so the simulated column has to land on the closed form to the nanometre - and at `ff = 1` it has to land on zero, whatever the gain. That last column is the control the whole table rests on: exact velocity feedforward leaves nothing for the proportional term to do at cruise, and a table without that row would pass just as well if the model were wrong in a way that scaled with Kp.

On the ramp the error is not constant and the closed form is the particular solution of the error equation, `[tau a + (1 - ff)(v - a/Kp)]/Kp`: with tau = 5 ms, a = 0.200 m/s² and Kp = 20 1/s it predicts +5648.8 µm where the simulation sits at +5648.8 µm at 90% of the way up the ramp, the difference being the part of the transient still decaying. Kp from 10 to 100 1/s is the range a real position loop runs at - below 10 the axis rings, above 100 the sample rate and the resonance decide - so every row here is a machine someone has.
<!-- MOTIONLAB:END following -->

## Limits

- **The axis is rigid.** There is no compliance, no resonance, no backlash and no friction anywhere in
  this model, so it says nothing about the frequency a real axis rings at. The gain range in the last
  table is the range a stiff axis tolerates; a compliant one tolerates less, and the number that
  decides it is not computed here.
- **The servo is one first-order lag.** A real drive has a current loop inside the velocity loop, a
  torque limit, and a velocity estimate made by differentiating a quantised position. Only the
  quantisation appears here, and only as a noise figure, not as a loop.
- **Point to point only.** One axis, one move, starting and ending at rest. No multi-axis
  interpolation, no lookahead, no corner blending, no path that has to stay on a line while two axes
  move at once.
- **The limits are symmetric.** The same acceleration and the same jerk are used to start and to stop.
  A vertical axis does not have that symmetry, because gravity loads it in one direction only.
- **The error equations assume the loop has settled.** `v/Kp` is a steady-state result, and the ramp
  form is the particular solution of the error equation; neither describes the first few milliseconds
  after a step, where the transient dominates and the overshoot lives.
- **One move, one direction.** No reversal, so no backlash take-up and no stiction breakaway, which
  are usually larger than the errors computed here.
- **The encoder count is exact.** One count is one count: no interpolation error, no nonlinearity
  across the grating, no index pulse, and the speed noise is the worst case of a one-count difference
  rather than a filter's output.

## How to check

The tables in this file are output, not source. To confirm the repository is consistent:

    python3 -m motionlab.check

which runs the 17 checks in the suite, regenerates every block from the model, and fails if the README
disagrees with the generator, if a section writes no block, if a block no section owns is present, if
the number of checks above is not the number the suite has, or if `docs/index.html` is not what the
page builder produces from the same blocks. To regenerate both after a change to the model:

    python3 -m motionlab.bench render   # what the blocks should say
    python3 -m motionlab.check --write  # put that in the README, then check it

`--write` rewrites the blocks and nothing else: the prose outside the markers is the author's and the
generator never touches it.
