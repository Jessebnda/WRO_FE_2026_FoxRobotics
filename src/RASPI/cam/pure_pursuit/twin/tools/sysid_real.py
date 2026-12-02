"""Identifica el Fox en lazo abierto a partir de telemetría, sin video ni firmware.

Desde src/RASPI/cam, con NumPy, SciPy y compilador C disponibles:
  python -m pure_pursuit.twin.tools.sysid_real ~/fox-coord.noindex/real_1202
  python -m pure_pursuit.twin.tools.sysid_real DATOS --fit salida.json
La primera forma valida el perfil guardado; la segunda vuelve a estimarlo.
El JSON imprime parámetros de TwinParams y métricas por corrida y estrato.
Referencias: BNO (rumbo), ToF recto (distancia independiente) y odometría
reescalada (curvas). Los saltos del localizador se informan por separado.
"""
from __future__ import annotations

import argparse
import csv
import ctypes
import json
import os
import re
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares, minimize

from ..native_vehicle import NativeVehicle
from ..params import TwinParams

DT = 0.02
KNOTS = (0, 15, 35, 60, 90)
PWM = (85, 120, 160, 200, 255)
BASE_ENV = dict(TWIN_VBAT="11.5", TWIN_REPLAY_CAL="1",
                TWIN_MOTOR_CURVA_REAL="1", TWIN_MOTOR_REAL="1")
CORRECTION = re.compile(r"dx=([+-]?[\d.]+) dy=([+-]?[\d.]+) dh=([+-]?[\d.]+)")
PROFILE = Path(__file__).resolve().parents[1] / "cal_1202.json"


def quantiles(values):
    return np.round(np.percentile(values, [50, 90]), 3).tolist() if len(values) else []


def read_run(path):
    ack, route, park, corrections = [], [], [], []
    for line in path.open():
        try:
            frame = json.loads(line)
        except json.JSONDecodeError:
            continue
        state = frame.get("s") or {}
        a = state.get("ack") or {}
        pose = (state.get("map") or {}).get("pose")
        if state.get("armed") and pose and {"yaw", "od", "srv", "pw"} <= a.keys() and state.get("ack_age", 1) == 0:
            direction = -1 if a.get("est") == "G" and a.get("rev") and a.get("fase") == 1 else 1
            try:
                ack.append([float(frame["t"]), float(a["od"]), -float(a["yaw"]), float(a["srv"]),
                            abs(float(a["pw"])), direction,
                            *(float(a.get("t" + sensor, -1)) for sensor in "LRBF"), *map(float, pose)])
            except (ValueError, TypeError):
                pass
        for t, message in frame.get("esp", []):
            v = message.split(",")
            try:
                if v[0] == "RL" and v[2] in ("E", "P"):
                    route.append([t, float(v[15]), float(v[6]) / 10, float(v[16])])
                elif v[0] == "PL":
                    park.append([t, float(v[4]), abs(float(v[6])), float(v[5]),
                                 float(v[7]) / 10, *map(float, v[11:15])])
            except (ValueError, IndexError):
                continue
        for _, message in frame.get("ev", []):
            match = CORRECTION.search(message) if "[LOCUPD]" in message else None
            if match:
                corrections.append(list(map(float, match.groups())))
    if len(ack) < 20:
        return None
    a = np.asarray(ack, dtype=float)
    a = a[np.r_[True, np.diff(a[:, 0]) > 0]]
    # La orientación absoluta la aporta el mapa; el incremento temporal viene del BNO.
    offset = np.deg2rad(a[:, 12] - a[:, 2])
    a[:, 2] += np.rad2deg(np.angle(np.mean(np.exp(1j * offset))))
    return a, np.asarray(route), np.asarray(park), np.asarray(corrections)


def wall_distance(a):
    """Desplazamiento longitudinal: proyección de los rangos sobre la normal."""
    advance = a[-1, 1] - a[0, 1]
    h = (a[:, 2] + 45) % 90 - 45
    if abs(advance) < 35 or np.max(abs(h)) > 14 or np.ptp(h) > 7:
        return np.nan, np.nan
    # Pedimos una referencia lateral persistente. Los valores 1000 son saturación.
    side_ranges = [(side > 65) & (side < 910) for side in a[:, 6:8].T]
    side_ok = [valid.sum() >= max(3, len(a) // 2) and np.ptp(side[valid]) < 80
               for side, valid in zip(a[:, 6:8].T, side_ranges)]
    if not any(side_ok):
        return np.nan, np.nan
    candidates = []
    for sensor, sign, maximum in [(9, -1, 1550), (8, 1, 940)]:
        z = a[:, sensor]
        valid = (z > 90) & (z < maximum)
        if valid.sum() < 3:
            continue
        t = a[valid, 0]
        if t[0] - a[0, 0] > .20 or a[-1, 0] - t[-1] > .20 or t[-1] - t[0] < .18:
            continue
        p = sign * z[valid] * np.cos(np.deg2rad(h[valid]))
        x = a[valid, 1] - a[0, 1]
        if abs(x[-1] - x[0]) < 30:
            continue
        slope, bias = np.polyfit(x, p, 1)
        if 0.55 < slope < 1.4 and np.max(abs(p - slope * x - bias)) < 30:
            candidates.append(slope * advance)
    if not candidates or np.ptp(candidates) > 55:
        return np.nan, np.nan
    ds = float(np.mean(candidates))
    errors = []
    for index, accepted in enumerate(side_ok):
        if accepted:
            valid = side_ranges[index]
            side = a[valid, 6 + index]
            side_delta = np.polyfit((a[valid, 1] - a[0, 1]) * ds / advance, side, 1)[0]
            wall_heading = np.rad2deg(np.arctan(side_delta * (1 if index == 0 else -1)))
            errors.append(float(np.mean(h) - wall_heading))
    error = min(errors, key=abs)
    return (ds, error) if abs(error) < 12 else (np.nan, np.nan)


def zoh(t, samples, values):
    return values[np.maximum(0, np.searchsorted(samples, t, side="right") - 1)]


def windows(run, horizon, stride):
    a, rl, pl, _ = run
    if len(pl):
        # PL trae mando, od y ToF a 25 Hz. ACK aporta el yaw continuo; el yaw
        # de PL se reinicia durante el estacionamiento.
        p = pl[(pl[:, 0] > a[0, 0]) & (pl[:, 0] < a[-1, 0])]
        if len(p):
            angle = np.interp(p[:, 0], a[:, 0], a[:, 2])
            pose = np.column_stack([np.interp(p[:, 0], a[:, 0], a[:, j]) for j in (10, 11, 12)])
            dense = np.column_stack((p[:, 0], p[:, 4], angle, p[:, 1:4], p[:, 5:9], pose))
            a = np.concatenate((a[(a[:, 0] < p[0, 0]) | (a[:, 0] > p[-1, 0])], dense))
            a = a[np.argsort(a[:, 0])]
    starts = np.arange(a[0, 0] + 0.4, a[-1, 0] - horizon - 0.1, stride)
    num = round(horizon / DT)
    for start in starts:
        t = start + DT * np.arange(num + 1)
        lo = np.searchsorted(a[:, 0], start) - 1
        hi = np.searchsorted(a[:, 0], t[-1]) + 1
        local = a[lo:hi]
        if np.max(np.diff(local[:, 0])) > 0.25:
            continue
        od, h = [np.interp(t, local[:, 0], local[:, i]) for i in (1, 2)]
        if np.max(abs(np.diff(h))) > 13 or np.max(abs(np.diff(od))) > 45:
            continue
        cmd = zoh(t[:-1], local[:, 0], local[:, 3:6]).copy()
        for samples, columns in ((rl, (0,)), (pl, (0, 1, 2))):
            if len(samples) == 0:
                continue
            i = np.searchsorted(samples[:, 0], t[:-1], side="right") - 1
            mask = (i >= 0) & (t[:-1] - samples[i, 0] < 0.075)
            for col in columns:
                cmd[mask, col] = samples[i[mask], col + 1]
        ds = np.diff(od)
        if np.sum(abs(ds)) < 30 or (np.max(abs(ds)) > 12 and np.max(abs(ds[-10:])) < 0.2 and cmd[-1, 1] >= 180):
            continue  # parado antes de empezar o choque al terminar
        v0 = (np.interp(start + 0.08, a[:, 0], a[:, 1])
              - np.interp(start - 0.08, a[:, 0], a[:, 1])) / 0.16
        servo0 = zoh(start - 0.06, a[:, 0], a[:, 3])
        wall, heading_error = wall_distance(local)
        if np.isfinite(wall):
            wall *= (od[-1] - od[0]) / (local[-1, 1] - local[0, 1])
        yield np.r_[h[0], v0, servo0], cmd, h, ds, wall, heading_error


def features(ds):
    v = np.mean(abs(ds)) / DT
    n = len(ds) // 3
    acceleration = abs(np.mean(ds[-n:]) - np.mean(ds[:n])) / (DT**2 * (len(ds) - n))
    return np.array([1., v / 1000., min(acceleration, 1500.) / 1500.])


def encoder_fit(ws):
    rows = [(features(ds), np.sum(ds) / wall) for _, _, _, ds, wall, _ in ws if np.isfinite(wall)]
    if len(rows) < 8:
        return np.array([1., 0., 0.]), len(rows)
    x, y = zip(*rows)
    x, y = np.asarray(x), np.asarray(y)
    # Cobertura limitada de ToF en el régimen rápido: regularizamos las
    # pendientes para que las pocas rectas no dicten una extrapolación grande.
    fit = least_squares(lambda k: np.r_[x @ k - y, k[1:] * 2], [1., 0., 0.],
                        loss="huber", f_scale=.06,
                        bounds=([.80, -.20, -.15], [1.25, .20, .15]))
    return fit.x, len(rows)


def pack(ws, scale):
    init, commands, truth = [], [], []
    for state, cmd, h, ds, wall, _ in ws:
        q = np.clip(features(ds) @ scale, 0.65, 1.4)
        state = state.copy()
        state[1] /= q
        displacement = ds / q
        if np.isfinite(wall) and abs(ds.sum()) > 20:
            displacement = ds * wall / ds.sum()
        theta = np.deg2rad((h[1:] + h[:-1]) / 2)
        truth.append([np.sin(theta) @ displacement, np.cos(theta) @ displacement, h[-1]])
        init.append(state)
        commands.append(cmd)
    return tuple(np.ascontiguousarray(x, dtype=np.float64) for x in (init, commands, truth))


def build_step(directory):
    """Llama al kernel de NativeVehicle en lotes, con los mismos pasos de 1 ms."""
    source = Path(__file__).resolve().parents[2] / "native/src"
    wrapper = Path(directory) / "batch.c"
    wrapper.write_text("""
#include "twin_vehicle.c"
FOX_API void batch(const double *p, const double *init, const double *cmd,
                   int count, int steps, double dt, double *out) {
  for (int i = 0; i < count; ++i) {
    const double *v = init + 3*i;
    double state[14] = {0, 0, v[0], v[1], v[2], v[2], v[1], 0, v[2], 0,
                        dt/20, 0, 0, 0};
    for (int j = 0; j < steps; ++j) {
      const double *u = cmd + 3*(i*steps+j);
      state[11] = u[0]; state[12] = u[1]; state[13] = u[2];
      for (int k = 0; k < 20; ++k) fox_twin_vehicle(state, p);
    }
    for (int j = 0; j < 3; ++j) out[3*i+j] = state[j];
  }
}
""")
    lib = Path(directory) / "batch.so"
    subprocess.run(["cc", "-O3", "-shared", "-fPIC", "-ffp-contract=off",
                    "-I", str(source), "-I", str(source.parent / "include"),
                    str(wrapper), "-o", str(lib), "-lm"], check=True)
    fn = ctypes.CDLL(str(lib)).batch
    fn.argtypes = [ctypes.c_void_p] * 3 + [ctypes.c_int, ctypes.c_int,
                                          ctypes.c_double, ctypes.c_void_p]
    fn.restype = None
    return fn


def predict(fn, params, data):
    init, commands, truth = data
    vehicle = NativeVehicle(params, 0, 0, 0)
    result = np.empty_like(truth)
    fn(vehicle._p, init.ctypes.data, commands.ctypes.data, *commands.shape[:2], DT,
       result.ctypes.data)
    return result


def overrides(x, scale):
    center, slew, lag, play, right, left, alat_r, alat_l, slow_r, slow_l, rev_r, rev_l, tau, accel, brake, rev_k, rev_zero, *speed = x
    return {
        "steering.servo_center_deg": center, "steering.servo_max_deg": 173.,
        "steering.slew_deg_per_s": slew, "steering.lag_tau_s": lag,
        "steering.backlash_deg": play, "steering.wheel_max_right_deg": 62.,
        "steering.wheel_max_left_deg": 62.,
        "steering.table_right": list(zip(KNOTS, [0, *(right * np.array([8, 17, 28, 44]))])),
        "steering.table_left": list(zip(KNOTS, [0, *(left * np.array([8, 17, 28, 44]))])),
        "motor.a_lat_right_mm_s2": alat_r, "motor.a_lat_left_mm_s2": alat_l,
        "motor.slow_forward_radii_mm": [slow_r, slow_l],
        "motor.reverse_radii_mm": [rev_r, rev_l],
        "motor.forward_curve": list(zip(PWM, speed)), "motor.forward_accel_tau_s": tau,
        "motor.forward_accel_limit_mm_s2": accel, "motor.brake_decel_mm_s2": brake,
        "motor.brake_slide_decel_mm_s2": brake, "motor.k_rev_mm_s_per_pwm": rev_k,
        "motor.pwm0_rev": rev_zero, "encoder.counts_per_mm": 7.523 * scale[0],
        "encoder.slip_c_speed": scale[1] / scale[0] / 1000.,
        "encoder.slip_c_acc": scale[2] / scale[0] / 1500.,
        "encoder.slip_c_acc_cap": abs(scale[2]) / scale[0],
        "encoder.slip_c_scrub": 0.,
    }


def apply(params, values):
    for key, value in values.items():
        group, field = key.split(".")
        setattr(getattr(params, group), field, value)
    return params


def fit_plant(fn, sets, scale):
    low = np.array([78, 240, 0, 0, .55, .55, 1500, 1500, 110, 110, 125, 125,
                    .12, 1300, 700, 2., 35., 30, 230, 500, 700, 1050])
    high = np.array([92, 1500, .20, 7, 1.45, 1.45, 5200, 5200, 260, 260, 280, 280,
                     .65, 4300, 4800, 7., 100., 290, 650, 1020, 1350, 1700])
    initial = np.array([85, 700, .05, 2, 1, 1, 3000, 2900, 155, 175, 170, 180,
                        .34, 2600, 2400, 4., 65., 150, 430, 740, 1030, 1420])
    def loss(z):
        cfg = params(overrides(low + z * (high - low), scale))
        error = np.concatenate([(predict(fn, cfg, data) - data[2]) / [42, 42, 9] for data in sets])
        return np.mean(np.sqrt(1 + error**2) - 1) + .012 * np.mean((z - start)**2)
    start = (initial - low) / (high - low)
    result = minimize(loss, start, method="Powell", bounds=[(0., 1.)] * len(start),
                      options={"maxfev": 850, "xtol": .02, "ftol": .003})
    return overrides(low + result.x * (high - low), scale)


def params(values=None):
    return apply(TwinParams(), values or {})


def summarize(fn, config, data):
    if not len(data[2]):
        return {"n": 0, "rumbo_deg": [], "pos_mm": []}
    delta = predict(fn, config, data) - data[2]
    return {"n": len(delta), "rumbo_deg": quantiles(abs(delta[:, 2])),
            "pos_mm": quantiles(np.linalg.norm(delta[:, :2], axis=1))}


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("data", type=Path)
    cli.add_argument("--fit", type=Path)
    args = cli.parse_args()
    os.environ.update(BASE_ENV)
    os.environ.pop("TWIN_CAL_1202", None)
    train, test, runs, train_tof, test_tof = [], [], [], [], []
    groups = {}
    ordinal = 0
    for row in csv.DictReader((args.data / "indice.tsv").open(), delimiter="\t"):
        number = int(row["run"])
        path = args.data / f"orillas{number}_tele.jsonl"
        run = read_run(path) if path.exists() else None
        if run is None:
            continue
        samples = list(windows(run, 1., .5))
        if not samples:
            continue
        group = f'{row["servo"]}/{row["piso"]}'
        short = list(windows(run, .5, .25))
        groups.setdefault(group, []).extend(short)
        walls = [w for w in short if np.isfinite(w[4])]
        a, rl, _, corr = run
        h_error = [abs(w[5]) for w in walls]
        rl_delta = []
        if len(rl) > 1:
            bno = np.interp(rl[:, 0], a[:, 0], a[:, 2])
            keep = (np.diff(rl[:, 0]) < .065) & (abs(np.diff(rl[:, 2])) < 12)
            rl_delta = abs((np.diff(rl[:, 2]) - np.diff(bno))[keep])
        record = dict(run=number, estrato=group, n=len(samples), tof=len(walls),
                      encoder_sobre_tof=quantiles([abs(np.sum(w[3]) / w[4]) for w in walls]),
                      rumbo_vs_pared_deg=quantiles(h_error),
                      rl_vs_ack_incremento_deg=quantiles(rl_delta),
                      avance_encoder_mm=round(float(a[-1, 1] - a[0, 1])),
                      recorrido_encoder_mm=round(float(np.sum(abs(np.diff(a[:, 1]))))),
                      avance_tof_muestreado_mm=round(float(sum(w[4] for w in walls)), 1),
                      giro_bno_deg=round(float(a[-1, 2] - a[0, 2]), 2),
                      delta_mapa_mm=np.round(a[-1, 10:12] - a[0, 10:12], 1).tolist(),
                      loc_n=len(corr), loc_mm=quantiles(np.linalg.norm(corr[:, :2], axis=1)) if len(corr) else [],
                      loc_dh_deg=quantiles(abs(corr[:, 2])) if len(corr) else [])
        if group == "nuevo/loseta":
            record["particion"] = "validacion" if ordinal % 2 else "ajuste"
            if ordinal % 2:
                test.extend(samples)
                test_tof.extend(walls)
            else:
                train_tof.extend(walls)
                for i, horizon in enumerate([.5, 1., 1.5]):
                    train.append((i, list(windows(run, horizon, 1.5))))
            ordinal += 1
        runs.append(record)
    scale, n = encoder_fit(train_tof)
    if not train or not test:
        cli.error("faltan corridas nuevo/loseta para ajuste y validación")
    with tempfile.TemporaryDirectory() as directory:
        fn = build_step(directory)
        if args.fit:
            training = [[w for j, ws in train if i == j for w in ws] for i in range(3)]
            sets = []
            for ws in training:
                reverse = [w for w in ws if np.mean(w[1][:, 2] < 0) > .4]
                forward = [w for w in ws if np.mean(w[1][:, 2] < 0) <= .4]
                selected = forward[::max(1, len(forward) // 130)] + reverse[::max(1, len(reverse) // 45)]
                sets.append(pack(selected, scale))
            values = fit_plant(fn, sets, scale)
            args.fit.write_text(json.dumps(values, indent=2) + "\n")
        else:
            values = json.loads(PROFILE.read_text())
        data = pack(test, scale)
        measured = pack([w for w in test if np.isfinite(w[4])], scale)
        measured_short = pack(test_tof, scale)
        result = dict(encoder_ajuste=scale.tolist(), n_tof_ajuste=n,
                      estratos={key: {"n": len(ws), "tof": sum(bool(np.isfinite(w[4])) for w in ws),
                                      "encoder": encoder_fit(ws)[0].tolist(),
                                      "rumbo_vs_pared_deg": quantiles([abs(w[5]) for w in ws if np.isfinite(w[4])])}
                                for key, ws in groups.items()},
                      validacion={"viejo": summarize(fn, params(), data),
                                  "ajustado": summarize(fn, params(values), data),
                                  "viejo_tof": summarize(fn, params(), measured),
                                  "ajustado_tof": summarize(fn, params(values), measured),
                                  "viejo_tof_05": summarize(fn, params(), measured_short),
                                  "ajustado_tof_05": summarize(fn, params(values), measured_short)},
                      corridas=runs, parametros=values)
        print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
