# Rocket Flight Control & Telemetry Fault Monitor

A **simulation** of a rocket landing under closed-loop control, built
December 2026 as a learning project in pure Python (stdlib + NumPy
for Monte Carlo statistics). It combines the pieces that show up
again and again in avionics / flight-software work:

- **PID control** — vertical descent-rate tracking plus attitude
  control through engine gimbal (thrust-vector control)
- **Noisy sensors + estimation** — barometer, radar altimeter, IMU;
  the controller flies on an *estimate*, never on ground truth
- **Telemetry** — fixed-format packets with CRC-16, sequence numbers,
  dropped/corrupt packet accounting
- **Fault monitor** — `NOMINAL -> DEGRADED -> ABORT/SAFE` state
  machine with paired warning/abort thresholds and fault injection
- **Monte Carlo evaluation** — seeded, reproducible landing-success,
  touchdown-distribution, detection-delay and false-alarm statistics

> **Honest scope:** this is a simplified 1D-plus-attitude simulation.
> No real hardware, no real flight software, no affiliation with
> SpaceX or any launch provider, and no claim that the physics,
> gains, or thresholds would work on a real vehicle. See
> "Limitations" below.

## Architecture

```mermaid
flowchart LR
  S[Barometer, radar, IMU] --> E[Estimator]
  E --> PID[Descent and attitude PID]
  PID --> G[Gimbal and thrust]
  G --> PH[Physics model]
  PH --> S
  E --> FM[Fault monitor NOMINAL to DEGRADED to ABORT]
  FM --> T[CRC-16 telemetry at 10 Hz]
```

```
                 wind gusts (torque + vertical accel)
                              |
                              v
  sensors               +-----------+      thrust      +-----------+
  barometer  ---------> | estimator | ----------------> |  physics  |
  radar alt. ---------> | (blend +  |      gimbal      | h, vz,    |
  IMU theta  ---------> |  low-pass)| <--------------- | theta,    |
  battery/temp -------> +-----------+   true state     | omega     |
        |                      ^                       +-----------+
        |                      |                              |
        v                      | guidance: descent-rate       |
  +---------------+     +-------------+   profile vz(h)       |
  | fault monitor | --> | vertical PID|                       |
  | NOMINAL /     |     | attitude PID|                       |
  | DEGRADED /    |     +-------------+                       |
  | ABORT/SAFE    |                                           |
  +---------------+                                           |
        | mode                                                |
        v                                                     v
  telemetry @10 Hz: [sync|seq|t|h|vz|theta|batt|temp|mode|CRC16]
        -> channel (drops + bit flips) -> receiver counts
           received / dropped (seq gaps) / corrupt (CRC reject)
```

Modules (`rocket_flight_control_sim/`):

| File | What it does |
|---|---|
| `pid.py` | PID with output clamping + anti-windup |
| `physics.py` | state, gravity/drag/thrust/gimbal-torque step, guidance profile |
| `telemetry.py` | packet framing, CRC-16/CCITT-FALSE, receiver accounting |
| `fault_monitor.py` | threshold pairs, one-way escalation, transition log |
| `simulation.py` | 50 Hz closed loop, sensors, estimator, fault injection, Monte Carlo |
| `demo.py` | nominal + all faults + Monte Carlo summary |
| `tests/` | 25 unittest tests |

## How to run

```bash
python3 demo.py                                   # ~15 s
python3 -m unittest discover -s tests -v          # 25 tests
```

Requires Python 3.10+ and NumPy (Monte Carlo statistics only).

Fault scenarios (injected at t = 4.0 s): `baro_bias` (+25 m
barometer bias), `overtemp` (25 °C/s motor heating), `low_battery`
(1.2 V/s sag), `attitude_kick` (~26° tilt + rate), `packet_loss`
(40% telemetry drop, 10% corrupt), `sensor_dropout` (barometer
freezes).

## Measured results

From `python3 demo.py` on this machine, 2026-12-24. All runs seeded
and reproducible.

Nominal landing (seed 42, start 120 m, −18 m/s):

| Metric | Result |
|---|---|
| Flight time | 18.6 s |
| Touchdown velocity | −0.95 m/s |
| Touchdown attitude | −0.5° |
| Final mode | NOMINAL (no false alarm) |
| Telemetry | 187 sent, 181 received, 6 dropped, 2 corrupt rejected |

Fault injection (seed 42, fault at t = 4.0 s; all still landed
successfully, touchdown |vz| ≤ 2.5 m/s and |theta| ≤ 10°):

| Fault | Detection delay | Escalation | Touchdown vz |
|---|---|---|---|
| baro_bias | 0.00 s | ABORT/SAFE at 4.0 s (24.2 m disagreement) | −1.29 m/s |
| overtemp | 2.10 s | DEGRADED 6.1 s → ABORT/SAFE 7.1 s | −1.17 m/s |
| low_battery | 2.54 s | DEGRADED 6.5 s → ABORT/SAFE 8.6 s | −1.32 m/s |
| attitude_kick | 0.10 s | DEGRADED at 4.1 s, recovered | −0.76 m/s |
| packet_loss | n/a (telemetry only) | stays NOMINAL; 73 dropped, 18 corrupt rejected of 187 | −0.95 m/s |
| sensor_dropout | 0.46 s | DEGRADED 4.5 s → ABORT/SAFE 5.7 s | −1.04 m/s |

Monte Carlo, nominal (200 runs; initial altitude 90–150 m, descent
−28…−12 m/s, attitude ±0.25 rad, wind strength 0–2.5):

| Metric | Result |
|---|---|
| Landing success rate | **100.0% (200/200)** |
| Touchdown \|vz\| mean / p95 | 0.77 / 1.01 m/s |
| Touchdown \|theta\| mean / p95 | 0.4° / 1.1° |
| Mean flight time | 18.9 s |
| False-alarm rate | 0.0% |

Monte Carlo, barometer bias (100 runs): fault detected **100.0%**,
mean detection delay **0.00 s** (the +25 m bias crosses the 18 m
abort threshold in one step), landing success **98.0%** — the
abort/safe slow-descent mode saves almost every run, at the cost of
a much longer flight (42.0 s in the seed-42 case).

Read the 100% nominal number honestly: the model is simplified and
the success criteria (|vz| ≤ 2.5 m/s, |theta| ≤ 10°) are generous,
so 100% says "the controller is well-margined *in this model*", not
"landing is solved". The interesting engineering is in the fault
cases and the trade-offs, not the headline rate.

## Design decisions

- **Guidance profile, not a fixed setpoint.** The vertical PID
  tracks `vz_target(h) = −min(14, max(0.8, 0.22h))` m/s: fast when
  high, gentle at the pad.
- **Hover feedforward.** Thrust = `m·g + PID(...)`, so the PID only
  corrects errors instead of discovering gravity through its
  integral term.
- **Anti-windup.** While thrust/gimbal is saturated, the integral
  stops growing; otherwise recovery overshoots badly.
- **Fly the estimate.** Barometer (σ 0.6 m) and radar (σ 0.25 m)
  are blended 30/70 with a prediction step; attitude is low-pass
  filtered. In DEGRADED/ABORT the suspect barometer is dropped.
- **One-way fault escalation.** Modes never de-escalate in flight;
  an intermittent fault must not clear itself. Every transition is
  logged with time and reason, which is what makes detection delay
  measurable.
- **CRC before trust.** Corrupt telemetry is discarded, never
  repaired or guessed; sequence gaps count drops.

## Limitations

- 1D vertical + attitude only: no horizontal translation, no
  landing-leg / pad interaction, no thrust lag or engine dynamics.
- Constant mass, quadratic drag with a made-up coefficient, smooth
  sinusoidal wind, Gaussian sensor noise — none fitted to hardware.
- Estimator is a hand-tuned complementary blend, not a Kalman
  filter; no covariance, no outlier rejection beyond mode logic.
- Fault thresholds and PID gains are tuned for this model, not
  derived from any real vehicle's requirements.
- ABORT/SAFE here means "slow controlled descent on radar", a
  modelling choice, not a real abort system.

