# Control-loop studies: speed loop and steering loop (Simulink)

Built by `run_control_studies.m` (MATLAB R2025b, Simulink only) in CI
(`.github/workflows/mathworks-control.yml`). Real traces: `export_control_logs.py` -> `data/`.

## A. Speed loop sample time (40 ms vs 8 ms)

**Question.** Does the speed loop's sample time matter? The firmware ran at 40 ms
because the servo `ledcWrite` blocked; a fix brought it to 8 ms.

**Model** (`build_speed_loop.m` -> `evidence/fox_speed_loop.slx`): discrete PI with
feed-forward at sample time `Ts`, saturation 0..255, 50 ms delay, first-order N30 plant.

| Parameter | Value | Source |
|---|---|---|
| Feed-forward K / PWM0 | 6.51 mm/s per PWM / 22.9 | `PurePursuit.ino` MOTOR_K_FWD, MOTOR_PWM0_FWD |
| Gains g*KP / g*KI | 0.0587 / 0.352 (g = 3.82/6.51) | `LAZO_KP` 0.10, `LAZO_KI` 0.60, `LAZO_K_FWD` |
| Integrator clamp, speed filter | +-80 PWM, 50 ms | `LAZO_I_MAX`, `LAZO_V_TAU_S` |
| Plant K / PWM0 / tau / delay | 6.45 / 22.9 / 0.255 s / 0.050 s | `n30_drive_summary.csv` (t63 ~0.30 s, t90 ~0.62 s) |

**Validation** (142 real events: ACK PWM steps on straights vs the 40 ms encoder trace).
The RL lines are logged every 40 ms (864 of 873 intervals), which confirms the 40 ms loop.

| Metric | Real | Model 40 ms | Model 8 ms |
|---|---|---|---|
| Absolute RMS error, median | - | 283 mm/s | 292 mm/s |
| Normalized RMS (own plateau), median | - | 0.377 | 0.382 |
| Rise 10-90 %, median | 0.43 s | 0.172 s | 0.153 s |
| Overshoot, median | 11.2 % | 20.3 % | 20.9 % |

Plateau error (model minus real), median: +46 mm/s. Simulated 600 -> 1000 -> 1400 -> 800
mm/s sequence, 40 vs 8 ms: rise 322/313, 412/400, 257/256 ms; overshoot 33.7/30.0,
20.9/21.0, 23.5/20.6 %. The 5 % settling time is not reached in the 1 s window.

**Insight.** 40 ms vs 8 ms changes the simulated rise by 0-12 ms and overshoot by 0-4
points. The 50 ms delay and 255 ms time constant dominate, so the sample time is second
order here. The overshoot comes from the feed-forward path (PI zero near -1.7 rad/s, close
to the closed-loop poles). The model overshoots about twice the real traces. The inferred
target (from steady PWM with K 6.51) sits 46 mm/s above the real plateau, so PWM-based
targets are biased. Shapes were therefore also compared on each curve's own plateau.

## B. Steering backlash and pure-pursuit look-ahead

**Question.** Is lap-1 L=200 at ~1000 mm/s marginal once backlash is included, and how
do laps 2-3 (L 340-450) behave?

**Model** (`build_lateral_loop.m` -> `evidence/fox_lateral_loop.slx`): kinematic bicycle,
pure pursuit `delta = atan(2*Lwb*sin(alpha)/L)` on y=0, backlash as a stiff gap integrator,
first-order servo lag, measured servo-to-wheel table.

| Parameter | Value | Source |
|---|---|---|
| Wheelbase | 113 mm | `twin/params.py`, `config.py` |
| Backlash, total | 15 servo units (sweep also 0) | ca22b997 message: total 14-16 |
| Servo lag tau | 0.08 s | ca22b997: 0.06-0.10 s |
| Servo-to-wheel table | 0/8.44/17.94/29.54/53 deg at 0/15/35/60/90 units, mirrored | `TWIN_REAL_1209` left table |

Not modelled: left/right gain asymmetry (0.87-0.94), servo center (81 in the twin, 85 in
the code), and the 40 ms loop timing.

**Sweep** (`lateral_sweep.csv`, `lateral_lookahead_map.png`), 50 mm offset, 8 s:
- Zero backlash: every case converges (largest residual 0.28 mm, v 1300, L 150).
- Backlash 15: no case converges. Amplitude 8-47 mm, growing with L and v. At 1000 mm/s:
  L150 15 mm, L200 19 mm, L250 25 mm, L300 33 mm, L350 43 mm.
- L 450 stalls at every speed: the command stays inside the gap and the 50 mm offset stays.

**Real straights** (`lateral_validation.csv`, 41 windows, steering near the run center):

| Metric | Real | Model (nearest grid point) |
|---|---|---|
| Servo oscillation amplitude, median | 18 units | 12.0 units |
| Oscillation frequency, median | 1.34 Hz | 0.38 Hz |

Frequency is coarse: each window is ~1 s (about 0.5 Hz resolution). L is 200 for lap 1 and
400 for laps 2-3, which maps to grid point 350.

**Insight.** In this model backlash, not look-ahead, sets the steady amplitude. At 1000
mm/s, lap-1 L=200 converges without backlash, but with it limit-cycles at 19 mm, and
shorter L does not fix that. The task's rule `L >= 0.64 s x v` asks for 640 mm at
1000 mm/s, outside the sweep, so the simulated boundary comes from backlash, not from that
rule. The model predicts laps 2-3 (L 340-450) to be worse than lap 1, which the real laps do
not show. This gap is unresolved and is an open question, not a finding.

## Limits

- Speed `pw` comes from ACK lines at ~9.4 Hz (zero-order held). The 40 ms RL stream has
  speed and servo but not PWM. The task said ACK at 25 Hz; the logs show otherwise.
- Straight selection (steering within 20 units of the run center for >=1 s at >=400 mm/s)
  is a heuristic. Gyro and heading fields were too noisy to use.
- Reproduce: `python3 models/mathworks/export_control_logs.py <runs_1208>`, then the workflow.
