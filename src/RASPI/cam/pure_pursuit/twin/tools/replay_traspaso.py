"""Reproduce orillas1121 con parseRuta, rutaSteer y rutaSteerPuntos del ESP SIL.

Desde src/RASPI/cam: python -m pure_pursuit.twin.tools.replay_traspaso log1121.txt orillas1121_tele.jsonl
"""

import argparse
import ctypes as ct
import json
import math
import os
import re
from pathlib import Path

import numpy as np

from pure_pursuit import config as C, ring_route as RR, route_mode as RM
from pure_pursuit.localizer import raycast
from pure_pursuit.twin.firmware import build as build_mod
from pure_pursuit.twin.firmware.fw import FirmwareSIL
from pure_pursuit.twin.params import TwinParams
from pure_pursuit.twin.vehicle import Vehicle


WRAPPER = r'''
extern "C" void replay_packet(const char *line) { parseRuta(String(line)); }
extern "C" bool replay_step(double *input, const double *points, int count, double *output) {
  estado = SIGUIENDO; piRuta = rutaTfOk = direccionIzquierda = true;
  turnsCompleted = int(input[4]); rutaTh = 0; rutaTx = rutaTy = 0;
  poseXf = input[1]; poseYf = -input[0]; anguloTotal = -input[2]; odomMmF = input[3];
  encVelMmS = input[5]; gyroRate = input[6];
  tofMm[0] = int(input[7]); tofMm[1] = int(input[8]);
  int originalIndex = rutaI;
  float rueda;
  if (!rutaSteer(rueda)) return false;
  const int next = (rutaI + 1) % rutaN;
  const float tangent = atan2f(rutaX[next] - rutaX[rutaI], rutaY[next] - rutaY[rutaI]) * RAD_TO_DEG;
  output[0] = rutaCteSigno(input[0], input[1]);
  output[1] = remainderf(tangent - input[2], 360.0f);
  output[2] = rueda;
  piPqN = count;
  for (int i = 0; i < piPqN; ++i) { piPqX[i] = points[2*i]; piPqY[i] = points[2*i+1]; }
  if (count > 0) {
    rutaI = originalIndex;
    rutaSteerPuntos(rueda);
  }
  output[3] = rutaMezclaModo(count > 0 ? 'Q' : 'E', rueda);
  output[4] = rutaServo(output[3]);
  return true;
}
'''


def read_log(path):
    plans, modes, transforms, packets = {}, {}, {}, []
    plan = None
    for line in path.read_text().splitlines():
        stamp, _, msg = line.partition("\t")
        if not stamp or not msg:
            continue
        try:
            stamp = float(stamp)
        except ValueError:
            continue
        match = re.search(r'\[ROUTE\] plan#(\d+).*?señales=\[(.*?)\]', msg)
        if match:
            plan = int(match[1])
            plans[plan] = (stamp, {(item[0], item[2:4]): {"G": "Green", "R": "Red"}[item[-1]]
                                   for item in match[2].split()})
        for packet in re.findall(r'\bRT[BPE],[-\d.,]+(?=\*)', msg):
            if plan in (7, 8, 9):
                packets.append((stamp, plan, packet))
        if msg.startswith("[SERIAL] TX: V2,"):
            table = dict(re.findall(r',([a-z]+)=([^,* ]+)', msg))
            if all(key in table for key in ("rtx", "rty", "rth")):
                transforms[stamp] = tuple(float(table[key]) for key in ("rtx", "rty", "rth"))
            modes[stamp] = list(map(float, table.get("pq", "").split(";"))) if table.get("ps") == "1" and "pq" in table else []
    for number in (7, 8, 9):
        route = [packet.split(",") for _, plan, packet in packets if plan == number]
        if len(route) < 3 or route[0][0] != "RTB":
            raise ValueError(f"Falta la cabecera del plan {number}")
        total = int(route[0][1])
        slots = [int(part[1]) + index for part in route[1:-1] for index in range((len(part) - 2) // 2)]
        if route[-1] != ["RTE", str(total)] or slots != list(range(total)):
            raise ValueError(f"Paquetes incompletos para plan {number}")
    return plans, packets, sorted(modes.items()), sorted(transforms.items())


def aligned_row(series, stamp):
    return series[max(0, int(np.searchsorted([row[0] for row in series], stamp, side="right")) - 1)][1]


def read_pose(path, transforms):
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    start = next(ts for row in rows for ts, msg in row.get("ev", []) if "MANIOBRA DE SALIDA" in msg)
    poses = []
    for row in rows:
        stamp = row["t"] - start
        ack = row.get("s", {}).get("ack", {})
        if not ack or not 10.0 < stamp < 13.1:
            continue
        tx, ty, th = aligned_row(transforms, stamp)
        sn, cs = math.sin(math.radians(th)), math.cos(math.radians(th))
        px, py = ack["px"], ack["py"]
        poses.append((stamp, tx + px * sn - py * cs, ty + px * cs + py * sn, th - ack["yaw"],
                      ack["od"], ack["tc"], ack["tL"], ack["tR"], ack["srv"], ack["pw"], ack["dF"]))
    data = np.array(poses)
    data[:, 4] = np.unwrap(data[:, 4], period=65536)
    return data


def variant(plans, packets, poses, lock_mm, keep_w_unknown=False):
    result, routes = [], {}
    previous = None
    for plan in (7, 8, 9):
        stamp, seats = plans[plan]
        seats = {key: color for key, color in seats.items() if key != ("N", "T2")}
        unknown = [("W", "T1")] if plan == 8 or keep_w_unknown else []
        if keep_w_unknown:
            seats.pop(("W", "T1"), None)
        if previous is None:
            previous = RR.plan("CCW", seats, "W", park_w=1000, prm=RM._prm_for([], 3))
            result += [(t, p, msg) for t, p, msg in packets if p == 7]
            continue
        rte = next(t for t, p, msg in packets if p == plan and msg.startswith("RTE"))
        planning_t = 10.66 if plan == 8 else 10.86
        xy = [np.interp(planning_t, poses[:, 0], poses[:, index]) for index in (1, 2)]
        count = len(previous.d_stations)
        first = RR.station_of(previous, *xy)
        nlock = max(C.ROUTE_LOCK_STATIONS, 1 + math.ceil(lock_mm * count / previous.length_mm))
        lock = {(first + j) % count: previous.d_stations[(first + j) % count] for j in range(nlock)}
        previous = RR.plan("CCW", seats, "W", park_w=1000, prm=RM._prm_for(unknown, 3),
                           unknown=unknown, lock=lock)
        if not previous.report["feasible"]:
            raise ValueError(f"Plan {plan} infactible")
        routes[plan] = (stamp, rte, previous)
        result.extend((rte, plan, line) for line in RM.RouteMode._upload_lines(previous, 80))
    return result, routes


def run(label, packets, routes, modes, poses, free):
    double_ptr = ct.POINTER(ct.c_double)
    fw = FirmwareSIL(defines={"FOX_ENCODER": "1", "FOX_TOF": "1"})
    send, step = fw._lib.replay_packet, fw._lib.replay_step
    send.argtypes, send.restype = [ct.c_char_p], None
    step.argtypes, step.restype = [double_ptr, double_ptr, ct.c_int, double_ptr], ct.c_bool
    params = TwinParams()
    clock = poses[:, 0]
    interpolate = lambda t, col: float(np.interp(t, clock, poses[:, col]))
    velocity = lambda t: max(0.0, (interpolate(t + 0.05, 4) - interpolate(t - 0.05, 4)) / 0.10)
    vehicle = None
    corners = np.array([(-500, -500), (-500, 500), (500, 500), (500, -500)])
    segments = (corners, np.roll(corners, -1, axis=0), np.zeros(len(corners), dtype=int))
    cursor, frontal = 0, []
    for tick in range(1040, 1291):
        stamp = tick / 100
        switch = None
        while cursor < len(packets) and packets[cursor][0] <= stamp:
            _, plan, msg = packets[cursor]
            send(msg.encode())
            if msg.startswith("RTE") and plan in (8, 9):
                switch = plan
            cursor += 1
        xyh = [interpolate(stamp, col) for col in (1, 2, 3)]
        velo = velocity(stamp)
        if free and stamp >= 10.65:
            if vehicle is None:
                vehicle = Vehicle(params, *xyh, v=velo, servo_deg=interpolate(stamp, 8))
            xyh = [vehicle.x, vehicle.y, vehicle.heading_deg]
        rate = -(interpolate(stamp + .04, 3) - interpolate(stamp - .04, 3)) / .08
        sensor_pose = [interpolate(stamp, col) for col in (6, 7)]
        cmd = aligned_row(modes, stamp)
        if routes:
            cmd = []
            for adopted, rte, route in routes.values():
                if adopted <= stamp < rte:
                    nearest = int(np.argmin(np.hypot(route.x - xyh[0], route.y - xyh[1])))
                    step_mm = route.length_mm / len(route.x)
                    offsets = np.rint(np.asarray(C.ROUTE_UPLOAD_PI_POINTS_MM) / step_mm).astype(int)
                    indexes = (nearest + offsets) % len(route.x)
                    cmd = np.column_stack((route.x[indexes], route.y[indexes])).ravel().tolist()
        input_data = (ct.c_double * 9)(*xyh, interpolate(stamp, 4), round(interpolate(stamp, 5)),
                                       velo, rate, *sensor_pose)
        result = (ct.c_double * 5)()
        fw.set_now_us(tick * 10000)
        if not step(input_data, (ct.c_double * len(cmd))(*cmd), len(cmd) // 2, result):
            raise RuntimeError(f"SIL sin ruta en {stamp}")
        if switch:
            print(label, f"RTE{switch} {stamp:.2f}", "pose", np.round(xyh), "CTE/rumbo/rueda E/rueda activa/servo",
                  np.round(list(result), 1), "modo", "Q" if cmd else "E")
        if tick in (1082, 1104, 1109, 1121, 1134, 1136, 1145, 1160, 1265):
            print(label, f"{stamp:.2f}", np.round(xyh), np.round(list(result), 1),
                  "modo", "Q" if cmd else "E", f"servo real {interpolate(stamp, 8):.0f}")
        forward = np.array([math.sin(math.radians(xyh[2])), math.cos(math.radians(xyh[2]))])
        sensor_fwd = C.SENSOR_MOUNTS["tof_front"][1]
        distance, _, _ = raycast((np.array(xyh[:2]) + sensor_fwd * forward)[None], forward[None], segments)
        frontal.append((float(distance[0]), stamp))
        if vehicle:
            vehicle.v = vehicle.v_wheel = velo
            vehicle.step(.01, result[4], interpolate(stamp, 9), 1)
    print(label, "mínimo rayo isla mm, s", min(frontal), "rayo a 12.65", frontal[1265 - 1040])
    fw.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("tele", type=Path)
    args = parser.parse_args()
    os.environ["TWIN_INO"] = "carrera"
    os.environ["TWIN_CAL_1202"] = "1"
    load = build_mod.load_ino_text
    build_mod.load_ino_text = lambda source: load(source) + WRAPPER
    data = json.loads(Path(C.__file__).with_name("carrera.json").read_text())
    for key, value in data.items():
        if hasattr(C, key):
            setattr(C, key, value)
    plans, packets, modes, transforms = read_log(args.log)
    poses = read_pose(args.tele, transforms)
    no_ghost, routes = variant(plans, packets, poses, 0)
    prefix, prefix_routes = variant(plans, packets, poses, 400)
    w_unknown, unknown_routes = variant(plans, packets, poses, 0, keep_w_unknown=True)
    for free in (False, True):
        for label, messages, shapes in (("real", packets, {}), ("sin_NT2", no_ghost, routes),
                                        ("sin_NT2_W_desconocida", w_unknown, unknown_routes),
                                        ("sin_NT2_prefijo", prefix, prefix_routes)):
            run(f"{label}/{'libre' if free else 'pose'}", messages, shapes, modes, poses, free)
    run("solo_7/libre", [packet for packet in packets if packet[1] == 7], {}, [(0.0, [])], poses, True)


if __name__ == "__main__":
    main()
