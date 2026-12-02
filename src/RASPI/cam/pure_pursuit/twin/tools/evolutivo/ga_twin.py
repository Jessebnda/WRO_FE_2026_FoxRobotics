#!/usr/bin/env python3
"""Evolutivo ICC390 sobre el gemelo: AG binario (Gray por campo, 65 bits, 10 genes de decisión) vs ES, búsqueda al azar y por coordenadas.

Cada evaluación = los acomodos de --casos (los 3 primeros de ACOMODOS cubren 52% de las fallas sistemáticas del
gemelo) con UN ruido común por generación; el élite (AG) / los padres (ES) se reevalúan cada generación y su aptitud
es el promedio acumulado. El presupuesto se cuenta en CARRERAS (reevaluaciones incluidas).

Aptitud por caso (menor es mejor): sin falla = tiempo total al cortar; con falla = 60 - 20*fracción de pista
(--aptitud plana: 60 fijo). Falla = choque, señal por el lado equivocado, contacto ignorado, atorado o sin acabar.

Recortes: corta al terminar las vueltas (TWIN_STOP_TC), --sin-camara (TWIN_ORACULO=1, nivel barato), caché por
(genoma, acomodo, ruido), descarte temprano (si choca en el 1er acomodo y ni con los mejores tiempos le alcanzaría
para la mediana de la generación anterior, no corre los demás; se le asigna esa cota optimista).

Uso (cwd = src/RASPI/cam, Python del .venv):
  ga_twin.py ag    --out runs/evo.noindex/ag1 --pob 14 --gen 20 --sembrar          # en vivo
  ga_twin.py ag    --out .../ag_s1 --carreras 3600 --semilla 1 --sin-camara         # corrida de la noche
  ga_twin.py es | azar | coord  (mismas opciones)                                     # bases de comparación
  ga_twin.py ruido --out .../ruido --n 30                                             # desviación de la aptitud
  ga_twin.py validar --out .../val --genoma .../ag1/mejor.json --ruidos 4             # 11 acomodos, gemelo completo
  ga_twin.py ver   --out .../ag1                                                      # gráfica en vivo del log
"""
from __future__ import annotations

import argparse, hashlib, json, math, os, random, shutil, statistics as st, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

CAM = Path(__file__).resolve().parents[4]                       # src/RASPI/cam
UNO = CAM / "pure_pursuit/twin/tools/latencia/uno.sh"
CARRERA = CAM / "pure_pursuit/carrera.json"
PY = os.environ.get("FOX_PY", "/Users/jesse/Documents/GitHub/FoxRobotics/.venv/bin/python")

# 10 genes de DECISIÓN (velocidad contra riesgo), Gray por campo. No van latencia Pi->motor, retardo del freno ni
# K PWM->mm/s: son medidas físicas del carro; si se optimizan el AG le miente al modelo (latencia 0 siempre gana).
# (nombre, llave de config, min, max, bits, entero). Enteros con niveles sobrantes: clip al máximo.
GENES = [
    ("a_lat",        "ROUTE_PROFILE_A_LAT_MM_S2",   2000.0, 2900.0, 7, False),  # agarre medido 2400 izq / 2750 der
    ("frenado",      "ROUTE_PROFILE_A_BRAKE_MM_S2", 2000.0, 3500.0, 7, False),
    ("senal",        "ROUTE_PROFILE_SIGN_MM",        150.0,  320.0, 7, False),
    ("cercana",      "ROUTE_PROFILE_SIGN_NEAR_MM",   100.0,  250.0, 7, False),  # reparada a <= senal - 20
    ("pwm_ciegas",   "ROUTE_BLIND_PWM",                110,    220, 7, True),   # vuelta 1 sin mapa: 111 niveles en 128
    ("pwm_min",      "ROUTE_PROFILE_MIN_PWM",          190,    255, 7, True),   # vueltas 2-3: 66 niveles en 128
    ("holgura",      "ROUTE_HARD_CLEAR_MM",           55.0,  100.0, 6, False),  # deriva real de pose 4-8 cm
    ("w_clear",      "ROUTE_W_CLEAR",                  4.0,   24.0, 6, False),
    ("w_clear_full", "ROUTE_FULL_W_CLEAR",             1.0,    8.0, 5, False),
    ("salida_esq",   "ROUTE_CORNER_EXIT_CLEAR_MM",    50.0,  100.0, 6, False),  # con 40 rozó en el real (orillas170)
]
NBITS = sum(g[4] for g in GENES)
assert NBITS == 65
PEN, PEN_AVANCE = 60.0, 20.0
HOLGURA_SENAL_MM = 40.0          # pasar más cerca castiga 0.05 s por mm (la pose real deriva 4-8 cm)

# Acomodos escogidos por cobertura de fallas sistemáticas del gemelo (barrido base1201c, 12 227 semillas).
ACOMODOS = [
    "CCW W 1567 N/X2:R,S/T1:G,S/T2:R,E/T1:G,E/T4:R,W/X1:G",
    "CCW W 1186 E/X2:G,N/T3:R,N/T4:G,W/T1:R,S/T1:G,S/T4:R",
    "CW E 1472 N/X2:G,S/T3:G,S/T4:R,W/T3:G,W/T4:R,E/X1:R",
    "CW N 1549 W/X2:R,E/T1:G,E/T2:R,N/T2:G,S/T1:G,S/T2:R",
    "CCW W 1399 S/X2:G,N/T1:G,N/T2:R,E/T1:R,E/T2:G,W/T1:R",
    "CCW S 1272 N/X2:R,W/T3:G,W/T4:R,S/T1:G,E/T3:G,E/T2:R",
    "CW E 1224 S/X2:G,N/T1:R,N/T2:G,E/X1:R,W/T3:G,W/T2:R",
    "CCW W 1322 N/X2:R,S/T3:G,S/T4:R,W/T1:G,E/T3:G,E/T2:R",
    "CCW S 1504 N/X2:G,W/T3:R,W/T4:G,S/X1:R,E/T1:G",
    "CCW S 1690 N/X2:R,S/T1:G,S/T2:R,W/T3:R,W/T2:G,E/T1:G,E/T4:G",
    "CW N 1136 W/X2:G,E/T1:R,E/T2:G,N/T1:R,N/T2:R,S/T3:R,S/T4:G",
]

# Entorno del banco fiel (twin-fiel, mide.sh 12-02).
ENV_BANCO = {
    "TWIN_INO": "carrera", "TWIN_CAL_1202": "1", "TWIN_PARK_REAL": "1", "TWIN_TOF_ROI": "1", "TWIN_SLIP_REAL": "1",
    "TWIN_TAPE_ON_FLOOR": "1", "TWIN_REPLAY_CAL": "1", "TWIN_TOF_SHORT_K": "0.5", "TWIN_MOTOR_CURVA_REAL": "1",
    "TWIN_CAMERA_FROM_CALIB": "1", "TWIN_MOTOR_REAL": "1", "TWIN_VBAT": "11.5", "TWIN_COST_FIJO": "1",
    "TWIN_LENS_CALIB": "pure_pursuit/lens_calib.npz", "TWIN_COST_FIRST": "1.95",
    "TWIN_FW_OVER": json.dumps({"MOTOR_CURVE_LIVE": "false", "PARK_G_GEOM_CW_PLAN": "false"}),
}
PI_BANCO = {"ROUTE_MOTOR_CURVE_LIVE": False, "ROUTE_FINAL_AFTER_INSIDE": True,
            "ROUTE_FIX_FIT_MARGIN_MM": 25.0, "ROUTE_REPLAN_STALE_MAP": True}


# ── codificación ────────────────────────────────────────────────────────────
def gray_a_bin(g: int) -> int:
    b = g
    while g:
        g >>= 1
        b ^= g
    return b


def decodificar(bits: str, gray: bool = True) -> dict:
    """bits (str de '0'/'1', 71) -> {llave: valor} con la reparación de 20 mm."""
    out, i = {}, 0
    for _n, key, lo, hi, nb, entero in GENES:
        v = int(bits[i:i + nb], 2)
        i += nb
        idx = gray_a_bin(v) if gray else v
        if entero:
            out[key] = int(min(hi, lo + idx))                  # clip de los niveles sobrantes
        else:
            out[key] = round(lo + idx * (hi - lo) / ((1 << nb) - 1), 4)
    sk, nk = "ROUTE_PROFILE_SIGN_MM", "ROUTE_PROFILE_SIGN_NEAR_MM"
    out[nk] = round(min(out[nk], out[sk] - 20.0), 4)           # reparación: cercana >= 20 mm antes que señal
    return out


def codificar(valores: dict, gray: bool = True) -> str:
    s = ""
    for _n, key, lo, hi, nb, entero in GENES:
        x = min(hi, max(lo, float(valores[key])))
        idx = int(round(x - lo)) if entero else int(round((x - lo) / (hi - lo) * ((1 << nb) - 1)))
        idx = min(idx, (1 << nb) - 1)
        s += format(idx ^ (idx >> 1) if gray else idx, f"0{nb}b")
    return s


def a_unit(valores: dict) -> list[float]:
    return [(float(valores[k]) - lo) / (hi - lo) for _n, k, lo, hi, _b, _e in GENES]


def de_unit(u: list[float]) -> dict:
    """Espacio real [0,1]^8 (ES/coordenadas) -> valores, con la misma reparación y redondeo entero."""
    out = {}
    for x, (_n, k, lo, hi, _b, entero) in zip(u, GENES):
        v = lo + min(1.0, max(0.0, x)) * (hi - lo)
        out[k] = int(round(v)) if entero else round(v, 4)
    out["ROUTE_PROFILE_SIGN_NEAR_MM"] = round(min(out["ROUTE_PROFILE_SIGN_NEAR_MM"], out["ROUTE_PROFILE_SIGN_MM"] - 20.0), 4)
    return out


def base_carrera() -> dict:
    """carrera.json como lo aplica el runtime real, filtrado a llaves con default en config.py."""
    sys.path.insert(0, str(CAM))
    from pure_pursuit import config as C
    d = json.loads(CARRERA.read_text())
    out = {k: v for k, v in d.items() if not k.startswith("_") and hasattr(C, k)}
    for _n, k, *_ in GENES:                                      # genes que carrera.json no fija: default de config.py
        out.setdefault(k, getattr(C, k))
    return out


# ── evaluador ───────────────────────────────────────────────────────────────
class Evaluador:
    def __init__(self, a):
        self.out = Path(a.out).resolve()
        self.procs, self.casos = a.procs, [ACOMODOS[i] for i in a.casos]
        self.seed = a.seed or 1
        if a.seed:
            self.casos = [None]                                  # acomodo sale de la seed del gemelo
        self.stop_tc = 4 * a.vueltas
        self.plana = a.aptitud == "plana"
        self.presupuesto = a.carreras or 10**9
        self.usadas = 0
        self.cache: dict[tuple, float] = {}
        self.base = base_carrera()
        self.env = dict(os.environ, **ENV_BANCO, FOX_PY=PY, LAT_OUT=str(self.out / "carreras"),
                        TWIN_STOP_TC=str(self.stop_tc))
        if a.sin_camara:
            sim = (CAM / "pure_pursuit/twin/sim.py").read_text()
            if "TWIN_ORACULO" not in sim:
                print("AVISO: este gemelo aún no tiene TWIN_ORACULO; se corre con cámara", file=sys.stderr)
            self.env["TWIN_ORACULO"] = "1"
            self.base["SURPRISE_RULE"] = False   # shortcut: el oráculo no soporta sorpresas; los acomodos no traen ninguna

    def _carrera(self, valores: dict, caso: int, ruido: int) -> float:
        key = (json.dumps(valores, sort_keys=True), caso, ruido)
        if key in self.cache:
            return self.cache[key]
        tag = f"c{hashlib.sha1(key[0].encode()).hexdigest()[:10]}_a{caso}"
        env = dict(self.env, TWIN_PI_EXTRA=json.dumps({**self.base, **PI_BANCO, **valores}))
        if self.casos[caso]:
            env["TWIN_LAYOUT"] = self.casos[caso]
        out = self.out / "carreras" / tag / f"n{ruido}" / f"s{self.seed}.out"
        if not (out.exists() and "STOP" in out.read_text(errors="ignore")):
            self.usadas += 1                                     # caché en disco: no cuenta ni corre
            subprocess.run(["bash", str(UNO), tag, "4.28", "5.8", str(ruido), str(self.seed)], cwd=CAM, env=env,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        f = self._aptitud(out)
        shutil.rmtree(out.with_suffix(""), ignore_errors=True)   # detalle de la carrera ~5 MB: llenó el disco; queda el .out
        self.cache[key] = f
        return f

    def _aptitud(self, out: Path) -> float:
        stop = [l for l in out.read_text(errors="ignore").splitlines() if l.startswith("STOP ")] if out.exists() else []
        if not stop:
            return PEN                                           # no corrió: peor caso
        j = json.loads(stop[-1].split(" ", 2)[2])
        tc = int(j.get("turns_completed") or 0)
        malas = [c.get("t", 0) for c in j.get("collisions") or []]
        malas += [v.get("t", 0) for v in j.get("pass_side_violations") or []]
        malas += [c.get("t", 0) for c in j.get("ignored_contacts") or []]
        if not malas and j.get("stop_reason") in ("tc", "3v"):
            h = float(j.get("min_clearance_sign_mm", 999.0))
            return float(j["total_time_s"]) + 0.05 * max(0.0, HOLGURA_SENAL_MM - h)
        if self.plana:
            return PEN
        tt = float(j.get("total_time_s") or 1.0)
        t_mala = min(malas) if malas else tt
        frac = min(1.0, tc / self.stop_tc) * min(1.0, t_mala / tt)   # avance hasta la primera falla
        return PEN - PEN_AVANCE * frac

    def agotado(self) -> bool:
        return self.usadas >= self.presupuesto

    def evaluar(self, poblacion: list[dict], ruido: int, cota: float | None = None) -> list[float]:
        """Promedio sobre los casos. Descarte temprano: corre el caso 0 de todos, y los que fallan ahí y no
        pueden bajar de `cota` ni con el mejor tiempo visto se quedan con su cota optimista."""
        n = len(self.casos)
        with ThreadPoolExecutor(self.procs) as ex:
            f0 = list(ex.map(lambda v: self._carrera(v, 0, ruido), poblacion))
            tmin = min([f for f in f0 if f < PEN - PEN_AVANCE] or [PEN - PEN_AVANCE])
            sigue = [i for i, f in enumerate(f0)
                     if n == 1 or cota is None or f < PEN - PEN_AVANCE or (f + (n - 1) * tmin) / n <= cota]
            trabajos = [(i, c) for i in sigue for c in range(1, n)]
            res = dict(zip(trabajos, ex.map(lambda t: self._carrera(poblacion[t[0]], t[1], ruido), trabajos)))
        return [(f0[i] + sum(res[(i, c)] for c in range(1, n))) / n if i in sigue
                else (f0[i] + (n - 1) * tmin) / n for i in range(len(poblacion))]


class Log:
    def __init__(self, out: Path, metodo: str, args):
        out.mkdir(parents=True, exist_ok=True)
        self.f = open(out / "log.jsonl", "a")
        self.out, self.t0, self.metodo = out, time.time(), metodo
        self.f.write(json.dumps({"inicio": metodo, "args": vars(args)}) + "\n")

    def gen(self, g: int, ev: Evaluador, fits: list[float], mejor: dict, f_mejor: float, n_mejor: int):
        r = {"gen": g, "carreras": ev.usadas, "seg": round(time.time() - self.t0, 1), "mejor": round(f_mejor, 3),
             "n_mejor": n_mejor, "media": round(st.mean(fits), 3), "mediana": round(st.median(fits), 3),
             "fallan": sum(f >= PEN - PEN_AVANCE for f in fits), "valores": mejor}
        self.f.write(json.dumps(r) + "\n")
        self.f.flush()
        print(f"[{self.metodo}] gen {g:3d}  carreras {ev.usadas:5d}  {r['seg']:6.1f}s  mejor {f_mejor:6.2f} (n={n_mejor})"
              f"  mediana {r['mediana']:6.2f}  fallan {r['fallan']}/{len(fits)}", flush=True)
        (self.out / "mejor.json").write_text(json.dumps({"aptitud": f_mejor, "n": n_mejor, "valores": mejor}, indent=1))


# ── métodos ─────────────────────────────────────────────────────────────────
def ag(a):
    rng, ev, log = random.Random(a.semilla), Evaluador(a), Log(Path(a.out), "ag", a)
    gray = not a.binario
    pob = ["".join(rng.choice("01") for _ in range(NBITS)) for _ in range(a.pob)]
    if a.sembrar:
        pob[0] = codificar(base_carrera(), gray)
    acum: dict[str, list[float]] = {}                            # genoma -> [suma, n] (élite reevaluado)
    cota = None
    for g in range(a.gen):
        if ev.agotado():
            break
        ruido = rng.randrange(1, 10**6)                          # ruido común en la generación, nuevo en cada una
        unicos = list(dict.fromkeys(pob))
        fits = dict(zip(unicos, ev.evaluar([decodificar(b, gray) for b in unicos], ruido, cota)))
        for b, f in fits.items():
            s = acum.setdefault(b, [0.0, 0])
            s[0] += f
            s[1] += 1
        apt = {b: acum[b][0] / acum[b][1] for b in unicos}       # promedio acumulado
        fp = [apt[b] for b in pob]
        elite = min(unicos, key=apt.get)
        cota = st.median(fp)
        log.gen(g, ev, fp, decodificar(elite, gray), apt[elite], acum[elite][1])
        hijos = [elite]
        while len(hijos) < a.pob:
            p1 = min(rng.sample(pob, 3), key=apt.get)
            p2 = min(rng.sample(pob, 3), key=apt.get)
            if rng.random() < 0.9:                               # dos puntos, en fronteras de gen
                fr = [0] + list(__import__("itertools").accumulate(x[4] for x in GENES))
                i, j = sorted(rng.sample(fr[1:-1], 2))
                c = p1[:i] + p2[i:j] + p1[j:]
            else:
                c = p1
            c = "".join(("1" if x == "0" else "0") if rng.random() < 1.0 / NBITS else x for x in c)
            hijos.append(c)
        pob = hijos


def blx(a):
    """AG real del equipo (doc 12-01): BLX-α 0.3, torneo 2, Pc 0.9, Pm 0.10/gen, σ 0.12, élite 1, ind. 0 = base,
    aptitud = promedio de los ruidos 1 y 2 (fijos)."""
    rng, ev, log = random.Random(a.semilla), Evaluador(a), Log(Path(a.out), "blx", a)
    pob = [a_unit(base_carrera())] + [[rng.random() for _ in GENES] for _ in range(a.pob - 1)]
    for g in range(a.gen):
        unicos = list({json.dumps(u): u for u in pob}.values())
        vals = [de_unit(u) for u in unicos]
        f1, f2 = ev.evaluar(vals, 1), ev.evaluar(vals, 2)
        apt = {json.dumps(u): (x + y) / 2 for u, x, y in zip(unicos, f1, f2)}
        f = lambda u: apt[json.dumps(u)]
        elite = min(pob, key=f)
        log.gen(g, ev, [f(u) for u in pob], de_unit(elite), f(elite), 2)
        hijos = [elite]
        while len(hijos) < a.pob:
            p1, p2 = (min(rng.sample(pob, 2), key=f) for _ in range(2))
            if rng.random() < 0.9:
                c = [rng.uniform(min(x, y) - 0.3 * abs(x - y), max(x, y) + 0.3 * abs(x - y)) for x, y in zip(p1, p2)]
            else:
                c = list(p1)
            c = [x + rng.gauss(0, 0.12) if rng.random() < 0.10 else x for x in c]
            hijos.append([min(1.0, max(0.0, x)) for x in c])     # reparación: rango; de_unit redondea PWM y 20 mm
        pob = hijos


def es(a):
    """(μ+λ)-ES del equipo (2 padres, 6 hijos) en [0,1]^8 con regla de 1/5; padres reevaluados cada generación."""
    rng, ev, log = random.Random(a.semilla), Evaluador(a), Log(Path(a.out), "es", a)
    mu, lam, sigma = 2, 6, 0.15
    padres = [a_unit(base_carrera()) if a.sembrar and k == 0 else [rng.random() for _ in GENES] for k in range(mu)]
    acum: dict[str, list[float]] = {}
    for g in range(a.gen):
        if ev.agotado():
            break
        ruido = rng.randrange(1, 10**6)
        hijos = [[x + rng.gauss(0, sigma) for x in rng.choice(padres)] for _ in range(lam)]
        hijos = [[min(1.0, max(0.0, x)) for x in h] for h in hijos]
        todos = padres + hijos
        fs = ev.evaluar([de_unit(u) for u in todos], ruido)
        for u, f in zip(todos, fs):
            s = acum.setdefault(json.dumps(u), [0.0, 0])
            s[0] += f
            s[1] += 1
        apt = [acum[json.dumps(u)][0] / acum[json.dumps(u)][1] for u in todos]
        mejor_padre = min(apt[:mu])
        exitos = sum(f < mejor_padre for f in apt[mu:]) / lam
        sigma *= 1.22 if exitos > 0.2 else 0.82                  # regla de 1/5
        orden = sorted(range(len(todos)), key=lambda i: apt[i])
        padres = [todos[i] for i in orden[:mu]]
        b = orden[0]
        log.gen(g, ev, apt, de_unit(todos[b]), apt[b], acum[json.dumps(todos[b])][1])


def azar(a):
    rng, ev, log = random.Random(a.semilla), Evaluador(a), Log(Path(a.out), "azar", a)
    mejor, fm = None, 1e9
    for g in range(a.gen):
        if ev.agotado():
            break
        lote = [de_unit([rng.random() for _ in GENES]) for _ in range(a.pob)]
        fs = ev.evaluar(lote, rng.randrange(1, 10**6))
        i = min(range(len(fs)), key=fs.__getitem__)
        if fs[i] < fm:
            mejor, fm = lote[i], fs[i]
        log.gen(g, ev, fs, mejor, fm, 1)


def coord(a):
    """Búsqueda por coordenadas desde la config actual: ±paso por gen, acepta si mejora, paso/2 tras un ciclo sin mejora."""
    rng, ev, log = random.Random(a.semilla), Evaluador(a), Log(Path(a.out), "coord", a)
    x, paso, g = a_unit(base_carrera()), 0.25, 0
    while not ev.agotado() and g < a.gen and paso > 0.01:
        mejora = False
        for k in range(len(GENES)):
            ruido = rng.randrange(1, 10**6)
            cand = [x] + [[*x[:k], min(1, max(0, x[k] + d)), *x[k + 1:]] for d in (paso, -paso)]
            fs = ev.evaluar([de_unit(u) for u in cand], ruido)
            i = min(range(3), key=fs.__getitem__)
            if i:
                x, mejora = cand[i], True
            log.gen(g, ev, fs, de_unit(x), fs[i], 1)
            g += 1
        if not mejora:
            paso /= 2


def ruido(a):
    """Desviación de la aptitud de la config actual con a.n ruidos distintos (anexo A)."""
    ev = Evaluador(a)
    base = {k: base_carrera()[k] for _n, k, *_ in GENES}
    fs = []
    for r in range(1, a.n + 1):
        fs.append(ev.evaluar([base], 1000 + r)[0])
        print(f"ruido {r:2d}: {fs[-1]:.2f}", flush=True)
    print(f"media {st.mean(fs):.2f}  desviación {st.stdev(fs):.2f}  carreras {ev.usadas}")
    (Path(a.out) / "ruido.json").write_text(json.dumps({"aptitudes": fs, "sd": st.stdev(fs)}))


def validar(a):
    """Gemelo completo (con cámara, 3 vueltas) en los 11 acomodos × a.ruidos: config actual vs genoma."""
    a.casos, a.sin_camara = list(range(len(ACOMODOS))), False
    ev = Evaluador(a)
    cand = json.loads(Path(a.genoma).read_text())["valores"]
    base = {k: base_carrera()[k] for _n, k, *_ in GENES}
    for nombre, v in (("actual", base), ("evolutivo", cand)):
        fs = [ev._carrera(v, c, 5000 + r) for c in range(len(ACOMODOS)) for r in range(a.ruidos)]
        ok = [f for f in fs if f < PEN - PEN_AVANCE]
        print(f"{nombre:10s} sin falla {len(ok)}/{len(fs)}  mediana tiempo {st.median(ok) if ok else float('nan'):.2f}  "
              f"aptitud media {st.mean(fs):.2f}")


def ver(a):
    import matplotlib.pyplot as plt
    plt.ion()
    fig, ax = plt.subplots()
    while True:
        rs = [json.loads(l) for l in open(Path(a.out) / "log.jsonl") if l.startswith('{"gen"')]
        ax.clear()
        ax.plot([r["carreras"] for r in rs], [r["mejor"] for r in rs], label="mejor (promedio acumulado)")
        ax.plot([r["carreras"] for r in rs], [r["mediana"] for r in rs], label="mediana de la población")
        ax.set_xlabel("carreras simuladas")
        ax.set_ylabel("aptitud (s, menor es mejor)")
        ax.legend()
        plt.pause(2.0)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("metodo", choices=["ag", "blx", "es", "azar", "coord", "ruido", "validar", "ver"])
    p.add_argument("--out", required=True)
    p.add_argument("--pob", type=int, default=14)
    p.add_argument("--gen", type=int, default=20)
    p.add_argument("--carreras", type=int, default=0, help="presupuesto en carreras (0 = sin tope)")
    p.add_argument("--casos", type=int, nargs="+", default=[0, 1, 2], help="índices de ACOMODOS")
    p.add_argument("--vueltas", type=int, default=3)
    p.add_argument("--aptitud", choices=["avance", "plana"], default="avance")
    p.add_argument("--binario", action="store_true", help="sin Gray (comparación)")
    p.add_argument("--sembrar", action="store_true", help="mete la config actual en la población inicial")
    p.add_argument("--sin-camara", action="store_true", help="nivel barato: TWIN_ORACULO=1")
    p.add_argument("--procs", type=int, default=14)
    p.add_argument("--semilla", type=int, default=1)
    p.add_argument("--n", type=int, default=30)
    p.add_argument("--genoma")
    p.add_argument("--ruidos", type=int, default=4)
    p.add_argument("--seed", type=int, default=0, help="acomodo = seed del gemelo (en vez de --casos)")
    a = p.parse_args()
    {"ag": ag, "blx": blx, "es": es, "azar": azar, "coord": coord, "ruido": ruido, "validar": validar, "ver": ver}[a.metodo](a)


if __name__ == "__main__":
    main()
