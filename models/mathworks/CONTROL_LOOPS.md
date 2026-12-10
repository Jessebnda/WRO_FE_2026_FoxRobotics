# Control-loop studies: speed loop and steering loop (Simulink)

Built by `run_control_studies.m` (MATLAB R2025b, Simulink only) in CI
(`.github/workflows/mathworks-control.yml`). Real traces: `export_control_logs.py` -> `data/`.

## A. Speed loop sample time (40 ms vs 8 ms)

**Question.** Does the speed loop's sample time matter? The firmware ran at 40 ms
(servo `ledcWrite` blocked); a fix brought it to 8 ms.

**Model** (`build_speed_loop.m`, `evidence/fox_speed_loop.slx`): discrete PI with
feed-forward at sample time `Ts`, saturation 0..255, 50 ms delay, first-order N30 plant.
- Feed-forward K 6.51 mm/s per PWM, PWM0 22.9 (`PurePursuit.ino` MOTOR_K_FWD, MOTOR_PWM0_FWD)
- g*KP 0.0587, g*KI 0.352 (`LAZO_KP` 0.10, `LAZO_KI` 0.60, g = 3.82/6.51); clamp +-80 PWM
- Plant K 6.45, PWM0 22.9, tau 0.255 s, delay 0.050 s (`n30_drive_summary.csv`: t63 ~0.30 s, t90 ~0.62 s)

**Validation** (142 real events: ACK PWM steps on straights vs the 40 ms encoder trace).
RL lines were logged every 40 ms (864 of 873 intervals), which confirms the 40 ms loop.

| Metric | Real | Model 40 ms | Model 8 ms |
|---|---|---|---|
| Absolute RMS error, median | - | 283 mm/s | 292 mm/s |
| Normalized RMS (own plateau), median | - | 0.377 | 0.382 |
| Rise 10-90 %, median | 0.43 s | 0.172 s | 0.153 s |
| Overshoot, median | 11.2 % | 20.3 % | 20.9 % |

Plateau error (model minus real), median: +46 mm/s. Simulated 600->1000->1400->800 mm/s
sequence, 40 vs 8 ms: rise 322/313, 412/400, 257/256 ms; overshoot 33.7/30.0, 20.9/21.0,
23.5/20.6 %. The 5 % settling time is not reached in the 1 s window.

**Insight.** 40 vs 8 ms changes the simulated rise by 0-12 ms and overshoot by 0-4 points.
The 50 ms delay and 255 ms time constant dominate, so sample time is second order here.
Overshoot comes from the feed-forward path (PI zero near -1.7 rad/s). The model overshoots
about twice the real traces, and its target from steady PWM sits 46 mm/s above the real
plateau. Shapes were therefore also compared on each curve's own plateau.

## B. Steering backlash and pure-pursuit look-ahead

**Question.** Is lap-1 L=200 at ~1000 mm/s marginal once backlash is included, and how do
laps 2-3 (L 340-450) behave?

**Model** (`build_lateral_loop.m`, `evidence/fox_lateral_loop.slx`): kinematic bicycle,
pure pursuit `delta = atan(2*Lwb*sin(alpha)/L)` on y=0, backlash as a stiff gap integrator,
first-order servo lag, measured servo-to-wheel table.
- Wheelbase 113 mm (`twin/params.py`, `config.py`)
- Backlash 15 servo units total (sweep also 0); servo lag tau 0.08 s (commit ca22b997: total 14-16, tau 0.06-0.10)
- Table 0/8.44/17.94/29.54/53 deg at 0/15/35/60/90 units, mirrored (`TWIN_REAL_1209`)
- Not modelled: left/right gain asymmetry (0.87-0.94), servo center (81 twin, 85 code)

**Sweep** (`lateral_sweep.csv`, `lateral_lookahead_map.png`), 50 mm offset, 8 s:
- Zero backlash: every case converges (largest residual 0.28 mm, v 1300, L 150).
- Backlash 15: none converges. Amplitude 8-47 mm, growing with L and v. At 1000 mm/s:
  L150 15 mm, L200 19 mm, L250 25 mm, L300 33 mm, L350 43 mm.
- L 450 stalls at every speed: the command stays in the gap and the 50 mm offset stays.

**Real straights** (`lateral_validation.csv`, 41 windows, steering near run center):

| Metric | Real | Model (nearest grid point) |
|---|---|---|
| Servo oscillation amplitude, median | 18 units | 12.0 units |
| Oscillation frequency, median | 1.34 Hz | 0.38 Hz |

Frequency is coarse (~1 s windows, about 0.5 Hz resolution). L is 200 for lap 1 and 400
for laps 2-3, which maps to grid point 350.

**Insight.** Here backlash, not look-ahead, sets the steady amplitude. At 1000 mm/s,
lap-1 L=200 converges without backlash but limit-cycles at 19 mm with it, and shorter L
does not fix that. The task's rule `L >= 0.64 s x v` asks for 640 mm at 1000 mm/s, outside
the sweep, so the simulated boundary comes from backlash. The model predicts laps 2-3 to be
worse than lap 1, which the real laps do not show. This is an open question, not a finding.

## Limits

- Speed `pw` comes from ACK lines at ~9.4 Hz (zero-order held); the 40 ms RL stream has no
  PWM. The task said ACK at 25 Hz; the logs show otherwise.
- Straight selection (steering within 20 units of run center for >=1 s at >=400 mm/s) is
  a heuristic; gyro and heading were too noisy.
- Reproduce: `python3 models/mathworks/export_control_logs.py <runs_1208>`, then the workflow.
