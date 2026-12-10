# Race state chart (Stateflow)

`evidence/fox_race_states.slx` is a Stateflow chart of the race state the car reports. It is built by `build_race_stateflow.m` and replayed by `run_stateflow_replay.m` in CI (`.github/workflows/mathworks-stateflow.yml`, MATLAB R2025b with Simulink and Stateflow, fixed step 0.02 s).

## What the chart models

The ESP writes its state into every ACK as `est`. The chart has one state per code it reports:

| Chart state | `est` | Firmware states it covers |
| --- | --- | --- |
| INICIO | I | `INICIO` (exit maneuver) |
| SIGUIENDO | S | `SIGUIENDO` |
| CRUCERO | C | `CRUCERO` |
| GIRANDO | G | `GIRANDO`, `MANIOBRA`, `GIRO_RAPIDO` |
| ESTACIONANDO | E | `ESTACIONANDO`, `ESTACIONANDO_PUNTA` |

Inputs (from the logged ACK): `tc` turns completed, `tpr` turns per race, `fase` maneuver phase, `pkf` parking phase, `dF` front distance (cm). Output: `state_id` (1 to 5).

`RECUPERANDO` and `TERMINANDO` never appear in the 66 logged runs, so the chart does not model them.

## Transition table

Lines are in `src/ESP32/PurePursuit/PurePursuit.ino`. Guards marked "log" use only logged signals.

| From | To | Condition | Firmware |
| --- | --- | --- | --- |
| (default) | INICIO | armed with pink seen at start | `loop()`, `estado = INICIO` (~6943) |
| INICIO | SIGUIENDO | exit maneuver done; chart uses `after(2,sec)` | `finalizarInicio()` (~4612) |
| any | ESTACIONANDO | `pkf >= 0` (parking phase started), log | `iniciarEstacionando*()` (3855-3961), `pkf` ACK (6072) |
| INICIO, SIGUIENDO, CRUCERO | GIRANDO | `fase >= 0` (maneuver phase), log | `MANIOBRA` and `GIRO_RAPIDO` set in `decidirManiobra`/`entrarGiroRapido` (3044, 7893); `GIRANDO` set at 7531 |
| SIGUIENDO | CRUCERO | `tc == tpr && dF < 12`, log | `entrarCrucero()` (3408), called in `loop()` case SIGUIENDO |
| CRUCERO | SIGUIENDO | `dF >= 52`, log | `estado = SIGUIENDO` on obstacle yield (7689) |
| GIRANDO | SIGUIENDO | `fase < 0`, log | `completarTurnoObstaculos()` (4551), turn completed (7619) |

The `RECUPERANDO` entry (7425) and the `SIGUIENDO` entry on a passed obstacle are not modeled: the Pi event that drives them is not in the ACK.

## Validation

- Data: 66 real runs (`runs_1208`), 23,214 logged samples, exported by `export_state_logs.py` into `data/state_logs.csv` (830 KB). Rows are kept on state change plus ~5 Hz.
- Method: each run is replayed as a zero-order-hold staircase into the chart. The chart state at each logged time is compared with `est`.
- Result (CI run [48476541805](https://github.com/Jessebnda/WRO_FE_2026_FoxRobotics/actions/runs/48476541805)): **97.98 %** overall. Per run, the median is 98.97 % and 11 of 66 runs are below 98.5 %. Full table: `evidence/stateflow_agreement.csv`. Timeline: `evidence/stateflow_timeline.png` (run orillas1040, 99.8 %).
- Assert in the replay: overall agreement >= 95 %.

## Mismatches (known)

- **INICIO length.** INICIO lasts about 2 s in most runs, but about 6 s in runs 1087-1097, where the lateral ToF values do not change over the whole INICIO. A fixed 2 s exit mismatches those samples.
- **Runs that start mid-state.** A few logs begin in S or G, while the chart starts in INICIO. These are the first 1-2 s of those runs.
- **CRUCERO.** Entry depends on `piPriority` and the corner vigilance counters, which are not in the ACK. The guard `tc == tpr && dF < 12` is the best logged approximation; the 22 logged C samples are only partly reproduced. Dropping `tc == tpr` (front distance alone) gives about 1,200 false entries.
- **pkf guard.** `pkf >= 0` exists only in E (9,518 of 9,518 samples), so the E entry agrees by construction. The independent evidence is the order: S then E at tc 12 in race runs.

## What the replay found

Unexpected: in six runs (1086, 1087, 1092, 1093, 1095, 1096) GIRANDO stays latched with `fase = 1` until the log ends (up to 38 s with fresh ACKs), and no GIRANDO to SIGUIENDO transition appears in the logs at all. Either the maneuver exit is not being reached in those runs or the log stops early. This needs a look at those runs before the chart's exit guard is trusted. Also, the 6 s INICIO in runs 1087-1097 with frozen lateral readings should be checked against ToF health.
