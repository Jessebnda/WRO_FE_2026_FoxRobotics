"""Replica una tele real en m2.sh y escribe un JSON con métricas por tc.

Desde cualquier directorio, con el Python del gemelo:
  replica_real.py orillas731_tele.jsonl --tag replica-731 --config-rev ed1ef1cd
Usa --solo-compara para leer el banco existente, o --layout para corregir el
mapa de la tele con evidencia externa. El banco corre el parking completo.
En a8184b83 el banco local requiere DIGITAL_MAP_SIGN_PULL en config.py
(ver el brief del banco). La velocidad se deriva del encoder en ambas teles.
"""
import argparse
from collections import Counter, defaultdict
import csv
import json
import math
import os
from pathlib import Path
import random
import re
from statistics import median
import subprocess
import sys

from ghost_real import real, splits, tc_axis, twin
from seguimiento_run import analiza

WORKTREE = Path(__file__).resolve().parents[6]
CONFIG = Path("src/RASPI/cam/pure_pursuit/carrera.json")
BANK = Path.home() / "fox-coord.noindex/banco"
SEEDS = random.Random(731732).sample(range(1000, 100000), 8)


def real_layout(path):
    layout = {}
    state = {}
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            try:
                frame = json.loads(line)
            except ValueError:
                continue
            s = frame.get("s") or {}
            if not s.get("armed"):
                continue
            state.update({k: v for k, v in (s.get("ack") or {}).items() if v is not None})
            for key, value in (s.get("map") or {}).items():
                if value:
                    layout[key] = value
    direction, parking, width = (layout.get(k) for k in ("direction", "parking", "park_w"))
    signs = layout.get("confirmed") or []
    if not (direction in ("CW", "CCW") and parking in ("N", "E", "S", "W") and width and signs):
        raise ValueError("Mapa incompleto. Se requiere layout verificado por otra fuente.")
    seats = ",".join(f"{sec}/{seat}:{color[0]}" for sec, seat, color in signs)
    return f"{direction} {parking} {width} {seats}", state.get("est")


def seed_result(path):
    with path.open(encoding="utf-8", errors="replace") as stream:
        stop = [line for line in stream if line.startswith("STOP ")]
    if not stop:
        return None
    result = json.loads(stop[-1].split(" ", 2)[2])
    folder = path.with_suffix("")
    trace = folder / "trace.csv"
    result["seed"] = int(path.stem.removeprefix("s"))
    with (folder / "fw_debug.log").open(encoding="utf-8", errors="replace") as stream:
        match = re.search(r"^\s*([\d.]+) (?:G CARRERA: 2a madera|G MADERA 2 od=)", stream.read(), re.M)
    result["m2_s"] = float(match[1]) if match else None
    cte = defaultdict(list)
    times = []
    seen = {}
    with trace.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            tc = re.search(r"(?:^|,)tc=(\d+)(?:,|$)", row["ack"])
            if tc is None:
                continue
            tc = int(tc[1])
            t = float(row["t"])
            times.append((t, tc, round(float(row["x"])), round(float(row["y"]))))
            for sign in (row.get("route_confirmed") or "").split(","):
                if sign:
                    seen.setdefault(sign, {"sim_s": t, "tc": tc})
            if row["est"] == "S" and row.get("route_cte"):
                error = float(row["route_cte"])
                if abs(error) <= 400:  # mismo filtro de seguimiento_run
                    cte[tc].append(error)
    for event in result["collisions"] + result.get("sign_contacts", []):
        timestamp = event.get("t", event.get("time_s"))
        if times and timestamp is not None:
            _, event["tc"], event["x_mm"], event["y_mm"] = min(times, key=lambda r: abs(r[0] - timestamp))
    result["tc"] = tc_metrics(tc_axis(twin(str(folder))), cte)
    result["confirmed_at"] = seen
    return result


def real_observations(path):
    """Ecos cercanos como candidatos de contacto y eventos para contrastar."""
    closest, seen, loc = {}, {}, []
    wood = None
    t0 = None
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            frame = json.loads(line)
            t0 = frame["t"] if t0 is None else t0
            s = frame.get("s") or {}
            if not s.get("armed"):
                continue
            a = s.get("ack") or {}
            tc = a.get("tc")
            t = round(frame["t"] - t0, 3)
            m = s.get("map") or {}
            for sec, seat, color in m.get("confirmed") or []:
                seen.setdefault(f"{sec}/{seat}:{color}", {"tele_s": t, "tc": tc})
            if tc is not None and a.get("est") == "S":
                for sensor in ("tL", "tR", "tF"):
                    distance = a.get(sensor) or 0
                    record = closest.setdefault(int(tc), {})
                    if 0 < distance < record.get(sensor, {}).get("mm", math.inf):
                        record[sensor] = {
                            "mm": distance, "tele_s": t,
                            "pose": (s.get("loc") or {}).get("pose") or m.get("pose"),
                        }
            for te, event in frame.get("ev") or []:
                if event.startswith("[LOCUPD]"):
                    loc.append({"tele_s": round(te - t0, 3), "event": event})
            for te, event in frame.get("esp") or []:
                if "M2 tof reversa" in event or "G MADERA 2 od=" in event:
                    if wood is None:
                        wood = round(te - t0, 3)
    return {"closest_tof": closest, "confirmed_at": seen, "loc_updates": loc, "m2_tele_s": wood}


def tc_metrics(rows, cte):
    entries = splits(rows)
    if rows and rows[0].get("tc") == 0:
        entries = {0: rows[0]["t"], **entries}
    metrics = {}
    for tc, t in entries.items():
        corner = [r for r in rows if r.get("tc") == tc and 0 <= r["t"] - t <= 0.30]
        speeds = [r["v"] for r in corner]
        if tc in (0, 12):
            speeds = []  # arranque y transición al parking, respectivamente
        err = cte.get(tc, [])
        metrics[tc] = {
            "entry_s": round(t, 3),
            "from_prev_s": round(t - entries[tc - 1], 3) if tc - 1 in entries else None,
            "exit_v_mm_s": round(median(speeds)) if speeds else None,
            "rms_cte_mm": round(math.sqrt(sum(e * e for e in err) / len(err))) if err else None,
            "cte_samples": len(err),
        }
    return metrics


def summarize(real_tc, results):
    comparison = {}
    first = None
    for tc, measured in real_tc.items():
        sims = [r["tc"][tc] for r in results if tc in r["tc"]]
        row = {"real": measured, "n_twin": len(sims), "twin": {}}
        for name in ("entry_s", "from_prev_s", "exit_v_mm_s", "rms_cte_mm"):
            values = [r[name] for r in sims if r[name] is not None]
            if values:
                row["twin"][name] = {"med": median(values), "min": min(values), "max": max(values)}
        timing = row["twin"].get("entry_s")
        if first is None and timing and abs(measured["entry_s"] - timing["med"]) >= 1:
            first = tc
        comparison[tc] = row
    return comparison, first


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tele", type=Path)
    parser.add_argument("--tag", required=True)
    parser.add_argument("--config-rev", default="a8184b83")
    parser.add_argument("--ino-rev")
    parser.add_argument("--layout")
    parser.add_argument("--banco", type=Path, default=BANK)
    parser.add_argument("--solo-compara", action="store_true")
    parser.add_argument("-o", "--out", type=Path)
    args = parser.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]*", args.tag):
        parser.error("tag inválido")
    try:
        layout, state = real_layout(args.tele)
    except ValueError:
        if not args.layout:
            raise
        layout, state = args.layout, None
    if args.layout:
        layout = args.layout
    if not args.solo_compara:
        config = json.loads(subprocess.check_output(
            ["git", "show", f"{args.config_rev}:{CONFIG}"], cwd=WORKTREE))
        cfg_text = (WORKTREE / "src/RASPI/cam/pure_pursuit/config.py").read_text(encoding="utf-8")
        # llaves de commits viejos que el config.py actual ya no tiene serían no-op (costo.py aborta)
        config = {k: v for k, v in config.items() if not k.startswith("_") and re.search(rf"^{k}\s*[:=]", cfg_text, re.M)}
        if args.ino_rev:   # .ino que corría el carro ese día (el gemelo lo toma con TWIN_INO_FILE)
            ino = Path(os.environ.get("TMPDIR", "/tmp")) / f"carrera_{args.ino_rev}.ino"
            ino.write_bytes(subprocess.check_output(
                ["git", "show", f"{args.ino_rev}:src/ESP32/PurePursuitCarrera/PurePursuitCarrera.ino"], cwd=WORKTREE))
            os.environ["TWIN_INO_FILE"] = str(ino)
        env = dict(os.environ, M2_SEEDS=os.environ.get("M2_SEEDS") or " ".join(map(str, SEEDS)),
                   M2_EXTRA="," + json.dumps(config)[1:-1],
                   TWIN_TRACE_ROUTE="1", TWIN_STOP_M2="0", **({"TWIN_INO_FILE": os.environ["TWIN_INO_FILE"]} if "TWIN_INO_FILE" in os.environ else {}))
        subprocess.run(["bash", str(args.banco / "m2.sh"), str(WORKTREE), args.tag, "4", layout],
                       check=True, env=env, stdout=sys.stderr)

    cte = defaultdict(list)
    for _, tc, _, err, _, _ in analiza(args.tele):
        cte[int(tc)].append(err)
    real_tc = tc_metrics(tc_axis(real(args.tele)), cte)
    folder = args.banco / "lat.noindex/m2" / args.tag / "n1"
    results = [r for p in sorted(folder.glob("s*.out")) if (r := seed_result(p)) is not None]
    if not results:
        parser.error(f"sin resultados STOP en {folder}")
    if not args.solo_compara:
        expected = {int(seed) for seed in env["M2_SEEDS"].split()}
        missing = expected - {r["seed"] for r in results}
        if missing:
            parser.error(f"faltan resultados para semillas {sorted(missing)} en {folder}")
    outcomes = Counter((r["collisions"][0]["cause"] if r["collisions"] else r["stop_reason"]) for r in results)
    comparison, first = summarize(real_tc, results)
    report = {
        "layout": layout, "config_rev": args.config_rev, "real_final": state,
        "real_observations": real_observations(args.tele),
        "n": len(results), "outcomes": outcomes,
        "m2_count": sum(r["m2_s"] is not None for r in results),
        "first_tc_1s": first, "comparison": comparison, "seeds": results,
    }
    report_json = json.dumps(report, ensure_ascii=False, indent=2)
    if args.out:
        args.out.write_text(report_json + "\n", encoding="utf-8")
    else:
        print(report_json)


if __name__ == "__main__":
    main()
