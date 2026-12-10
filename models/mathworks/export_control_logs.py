"""Export real ESP32 control traces for the MathWorks control-loop studies.

Reads the telemetry runs (one *_tele.jsonl per run) and writes two small CSVs:
  data/speed_steps.csv     40 ms encoder speed around PWM steps on straights (speed loop study)
  data/straight_steering.csv  40 ms servo command on straight windows, i.e. steering within
                              +-20 units of the run center at >= 400 mm/s for >= 1 s (lateral loop study)

Sources inside each telemetry line:
  esp: [[t_pi, "RL,ms,modo,tc,x,y,h10,cte,look,i,pp10,isla10,refl10,rueda10,panic,servo,v,w10,tL,tR,perd,..."], ...]
       RL is logged every 40 ms by the ESP32 (the 40 ms speed loop). v = encoder mm/s.
  s.ack: parsed ACK fields at ~9-10 Hz (pw = motor PWM from the speed loop).

Usage: python3 export_control_logs.py [runs_dir]
"""
from __future__ import annotations

import csv
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "data")
DEFAULT_RUNS = "/Users/jesse/fox-coord.noindex/runs_1208"
KP_FF = 6.51      # firmware MOTOR_K_FWD (mm/s per PWM) used to infer the target from steady PWM
PWM0_FF = 22.9    # firmware MOTOR_PWM0_FWD
MIN_STEP_PWM = 40 # PWM change that counts as a target step
STRAIGHT_SERVO_BAND = 20  # servo units around the run's straight-line servo center (gyro/heading are too noisy)
MIN_STRAIGHT_S = 1.0


def read_run(path):
    """Return RL rows (ms, tc, servo, v, w10, t_pi) and ACK rows (t_pi, pw)."""
    rl, ack, last = [], [], None
    with open(path) as f:
        for line in f:
            d = json.loads(line)
            for item in d.get("esp") or []:
                t_pi, text = item[0], item[1]
                if not text.startswith("RL,"):
                    continue
                p = text.split(",")
                rl.append((int(p[1]), int(p[3]), float(p[15]), float(p[16]), float(p[17]), t_pi))
            s = d.get("s") or {}
            a = s.get("ack")
            if a and json.dumps(a, sort_keys=True) != last:
                last = json.dumps(a, sort_keys=True)
                if a.get("pw") is not None:
                    ack.append((s["t"], a["pw"]))
    seen, uniq = set(), []
    for r in sorted(rl):
        if r[0] not in seen:
            seen.add(r[0])
            uniq.append(r)
    return uniq, ack


def to_esp_seconds(rl, ack):
    """Map Pi wall time of ACK lines to ESP millis time, using the RL rows as the clock."""
    ms = np.array([r[0] for r in rl], float) / 1000.0
    tpi = np.array([r[5] for r in rl], float)
    a, b = np.polyfit(tpi, ms, 1)
    ack_t = np.array([x[0] for x in ack], float) * a + b
    return ms, ack_t, np.array([x[1] for x in ack], float)


def speed_events(ack_t, pw):
    """PWM steps in the ACK stream -> (index, target_before, target_after)."""
    out = []
    for i in range(len(ack_t)):
        t = ack_t[i]
        before = pw[(ack_t >= t - 0.6) & (ack_t <= t - 0.05)]
        after = pw[(ack_t >= t + 0.3) & (ack_t <= t + 0.9)]
        if len(before) < 2 or len(after) < 2:
            continue
        pb, pa = float(np.median(before)), float(np.median(after))
        if abs(pa - pb) < MIN_STEP_PWM:
            continue
        tb, ta = KP_FF * (pb - PWM0_FF), KP_FF * (pa - PWM0_FF)
        if min(tb, ta) < 300 or abs(ta - tb) < 250:
            continue
        out.append((i, tb, ta, abs(pa - pb)))
    # keep the strongest event within any 1.5 s window
    out.sort(key=lambda e: -e[3])
    kept = []
    for e in out:
        if all(abs(ack_t[e[0]] - ack_t[k[0]]) > 1.5 for k in kept):
            kept.append(e)
    return sorted(kept)


def straight_windows(servo, v):
    """Index ranges (start, stop) where steering sits near center at speed, >= MIN_STRAIGHT_S long.
    center = median servo at >= 600 mm/s in this run (the firmware center differs by run)."""
    fast = v >= 600
    if not fast.any():
        return []
    center = float(np.median(servo[fast]))
    mask = (np.abs(servo - center) <= STRAIGHT_SERVO_BAND) & (v >= 400)
    wins, start = [], None
    for i, m in enumerate(list(mask) + [False]):
        if m and start is None:
            start = i
        elif not m and start is not None:
            if (i - start) * 0.04 >= MIN_STRAIGHT_S:
                wins.append((start, i))
            start = None
    return wins


def main(runs_dir):
    os.makedirs(DATA, exist_ok=True)
    speed_rows, steer_rows = [], []
    paths = sorted(glob.glob(os.path.join(runs_dir, "*_tele.jsonl")))
    for path in paths:
        run = os.path.basename(path).replace("_tele.jsonl", "")
        rl, ack = read_run(path)
        if len(rl) < 100 or len(ack) < 20:
            continue
        ms, ack_t, pw = to_esp_seconds(rl, ack)
        t_s = ms - ms[0]
        v = np.array([r[3] for r in rl], float)
        servo = np.array([r[2] for r in rl], float)
        tc = np.array([r[1] for r in rl], int)
        for k, (i, tb, ta, _) in enumerate(speed_events(ack_t, pw)):
            t0 = ack_t[i]
            pick = (ms >= t0 - 0.4) & (ms <= t0 + 1.2)
            for j in np.where(pick)[0]:
                pw_hold = pw[max(np.searchsorted(ack_t, ms[j], side="right") - 1, 0)]
                speed_rows.append([f"{run}_{k}", run, f"{ms[j] - t0:.3f}", int(v[j]),
                                   int(pw_hold), f"{tb:.0f}", f"{ta:.0f}"])
        for k, (a, b) in enumerate(straight_windows(servo, v)):
            for j in range(a, b):
                steer_rows.append([f"{run}_{k}", run, int(tc[j]), f"{t_s[j] - t_s[a]:.3f}",
                                   int(servo[j]), int(v[j])])
    write(os.path.join(DATA, "speed_steps.csv"),
          ["seg", "run", "t_s", "v_mm_s", "pw_ack", "target_before_mm_s", "target_after_mm_s"], speed_rows)
    write(os.path.join(DATA, "straight_steering.csv"),
          ["seg", "run", "tc", "t_s", "servo", "v_mm_s"], steer_rows)
    print(f"runs read: {len(paths)}; speed step segments: {len({r[0] for r in speed_rows})}; "
          f"straight segments: {len({r[0] for r in steer_rows})}")


def write(path, header, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    print(f"{path}: {len(rows)} rows, {os.path.getsize(path) / 1024:.0f} KB")
    assert os.path.getsize(path) < 1024 * 1024, "CSV must stay under 1 MB"


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else DEFAULT_RUNS)
