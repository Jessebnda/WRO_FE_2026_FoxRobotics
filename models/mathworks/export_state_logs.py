"""Export the race state machine signals from real car telemetry for the Stateflow replay.

Reads the *_tele.jsonl runs written by the Pi dashboard. Each line holds the parsed
ACK of the ESP ("s.ack", the same keys as parse_ack in telemetry.py). Rows are kept
when a chart input or the logged state changes, plus about 5 Hz samples in between,
so the CSV stays small and every transition is present.
"""
import argparse
import csv
import glob
import json
import os

DEFAULT_RUNS = "/Users/jesse/fox-coord.noindex/runs_1208"
HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_OUT = os.path.join(HERE, "data", "state_logs.csv")
PERIOD_S = 0.2  # ~5 Hz between state changes
FIELDS = ("est", "tc", "tpr", "fase", "pkf", "dF")


def run_rows(path):
    """Yield (t_s, est, tc, tpr, fase, pkf, dF) from one run, t_s from the first armed ACK."""
    t0 = None
    with open(path) as f:
        for line in f:
            try:
                rec = json.loads(line)
            except ValueError:
                continue
            s = rec.get("s") or {}
            ack = s.get("ack")
            if not ack or not s.get("armed"):
                continue
            if t0 is None:
                t0 = rec["t"]
            values = [ack.get(k) for k in FIELDS]
            if any(v is None for v in values):
                continue  # ACK without the full state (about 21 rows in 66 runs)
            yield (round(rec["t"] - t0, 3), *values)


def decimate(rows):
    """Keep state-change rows and ~5 Hz samples in between."""
    last = None
    for row in rows:
        key = row[1:6]  # est, tc, tpr, fase, pkf
        if last is None or key != last[1:5] or row[0] - last[0] >= PERIOD_S:
            last = row
            yield row


def export(runs_dir, out_path):
    paths = sorted(glob.glob(os.path.join(runs_dir, "*_tele.jsonl")))
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    total = 0
    with open(out_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["run", "t_s", "est", "tc", "tpr", "fase", "pkf", "dF"])
        for p in paths:
            run = os.path.basename(p)[: -len("_tele.jsonl")]
            for row in decimate(run_rows(p)):
                w.writerow([run, row[0], row[1], int(row[2]), int(row[3]),
                            int(row[4]), int(row[5]), int(row[6])])
                total += 1
    print(f"{len(paths)} runs, {total} rows -> {out_path} ({os.path.getsize(out_path)} bytes)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs_dir", nargs="?", default=DEFAULT_RUNS)
    ap.add_argument("out", nargs="?", default=DEFAULT_OUT)
    a = ap.parse_args()
    export(a.runs_dir, a.out)
