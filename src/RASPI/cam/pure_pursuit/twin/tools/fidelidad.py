"""Tabla de fidelidad gemelo contra real: por vuelta y total, con las mismas medidas de las dos partes.

Desde src/RASPI/cam:
  python pure_pursuit/twin/tools/fidelidad.py --real 739-763 --twin 'rep1202-base-*' [--twin 'otro-*']
  --real: corridas de real_1202 (rangos "739-763,688"). --twin: patrón bajo banco/lat.noindex/m2/ (cada hit = <tag>/n*/s*/).
Por vuelta (tc1-3, 4-7, 8-11) y total: tiempo, pw medio, fracción con pw<=130 y segundos con pw<=130 por causa
(la causa sale de los logs, no de rv, que la tele real no trae): arranque (tc<1), lejos de la ruta (de "lejos" a "alcanzó"),
confirmado tarde (2.5 s tras el log), esquina (1.2 s antes de subir tc), replan (1.5 s tras plan#/replan), otra (sin causa
en logs: perfil, rampa, topes del ESP). Además episodios de "lejos de la ruta", |corr| de LOCUPD p50/p90, error lateral
contra la ruta (cte de RL; solo real, el gemelo no loguea RL), distancia de confirmación (DMVOTO 'fuerte' d, mediana y p10)
y falla (tc y tipo). Reutiliza el extractor de locupd_slip.py.
"""
from __future__ import annotations
import argparse, collections, csv, glob, json, os, re, sys
import numpy as np

ROOT = os.path.expanduser("~/fox-coord.noindex")
CAUSAS = ("arranque", "lejos", "tarde", "esquina", "replan", "otra")
LOC = re.compile(r"\[LOCUPD\] .*? dx=([+-]?\d+) dy=([+-]?\d+)")
DMV = re.compile(r"\[DMVOTO\] .*? fuerte d=(\d+)")
VUELTAS = (("v1", 1, 3), ("v2", 4, 7), ("v3", 8, 11))


def real_run(run):
    fr, ev, cte = [], [], []
    for line in open(f"{ROOT}/real_1202/orillas{run}_tele.jsonl"):
        try:
            f = json.loads(line)
        except ValueError:
            continue
        s = f.get("s") or {}
        a = s.get("ack") or {}
        if s.get("armed") and s.get("ack_age", 1) == 0 and "od" in a and a.get("est") in ("S", "E"):
            fr.append((f["t"], a["od"], abs(a.get("pw", 0)), int(a.get("tc", 0))))
        ev += [(t, m) for t, m in f.get("ev", [])]
        for t, m in f.get("esp", []):
            v = m.split(",")
            if v[0] == "RL" and len(v) > 7 and v[2] in ("E", "P"):
                try:
                    cte.append(abs(float(v[7])))
                except ValueError:
                    pass
    ev.sort(key=lambda x: x[0])
    last = fr[-1][3] if fr else 0
    # falla real: no llegó a tc 12 o terminó parado antes
    fail = None if last >= 12 else (last, "real: terminó en tc %d" % last)
    return fr, ev, cte, fail


def twin_run(d):
    rows = [r for r in csv.DictReader(open(d + "trace.csv")) if r["pi_frame"] == "True"]
    fr, ev, i = [], [], 0
    for l in open(d + "pi.log", errors="replace"):
        if "RX: ACK:V2" in l and "est=" in l:
            g = dict(x.split("=", 1) for x in l.split("RX: ACK:V2,")[1].strip().split(",") if "=" in x)
            if i < len(rows) and g.get("est") in ("S", "E"):
                try:
                    fr.append((float(rows[i]["t"]), float(g["od"]), abs(float(g.get("pw", 0))), int(g.get("tc", 0))))
                except ValueError:
                    pass
            i += 1
        elif l.startswith("["):
            ev.append((float(rows[min(i, len(rows) - 1)]["t"]) if rows else 0.0, l.strip()))
    fail = None
    try:
        m = json.loads(next(l for l in open(d.rstrip("/") + ".out") if l.startswith("STOP ")).split(" ", 2)[2])
        c = (m.get("collisions") or [{}])[0]
        if c.get("cause") or (not m.get("finished") and (m.get("turns_completed") or 0) < 12):
            fail = (m.get("turns_completed"), c.get("cause") or "no terminó")
    except (StopIteration, OSError, ValueError):
        pass
    return fr, ev, [], fail


def causas(fr, ev):
    """segundos con pw<=130 por causa, por vuelta; fr = [(t, od, pw, tc)]."""
    t = np.array([f[0] for f in fr])
    tc = np.array([f[3] for f in fr])
    win = collections.defaultdict(list)          # causa -> [(t0, t1)]
    lejos = None
    for te, m in ev:
        if "lejos de la ruta" in m and lejos is None:
            lejos = te
        elif "alcanzó la ruta" in m and lejos is not None:
            win["lejos"].append((lejos, te)); lejos = None
        elif "confirmado tarde" in m:
            win["tarde"].append((te, te + 2.5))
        elif "replan por" in m or re.search(r"\[ROUTE\] plan#", m):
            win["replan"].append((te, te + 1.5))
    if lejos is not None:
        win["lejos"].append((lejos, t[-1]))
    for k in range(1, 13):                       # esquina: 1.2 s antes de subir tc
        i = np.where(tc >= k)[0]
        if len(i):
            win["esquina"].append((t[i[0]] - 1.2, t[i[0]]))
    out = {v: collections.Counter() for v, _, _ in VUELTAS}
    for j in range(1, len(fr)):
        dt = fr[j][0] - fr[j - 1][0]
        if dt <= 0 or dt > 0.5 or fr[j][2] > 130:
            continue
        v = next((n for n, a, b in VUELTAS if a <= fr[j][3] <= b), None)
        if v is None:
            continue
        tj = fr[j][0]
        c = "arranque" if fr[j][3] < 1 else next((k for k in ("lejos", "tarde", "esquina", "replan")
                                                 if any(a <= tj <= b for a, b in win[k])), "otra")
        out[v][c] += dt
    return out


def resumen(corridas):
    """corridas = [(fr, ev, cte, fail)] -> dict de medidas (medianas por corrida)."""
    R = {v: collections.defaultdict(list) for v, _, _ in VUELTAS}
    T = collections.defaultdict(list)
    ep, corr, cte_all, dist, fails = [], [], [], [], collections.Counter()
    for fr, ev, cte, fail in corridas:
        if len(fr) < 20:
            continue
        a = np.array(fr)
        sec = causas(fr, ev)
        for v, k0, k1 in VUELTAS:
            m = (a[:, 3] >= k0) & (a[:, 3] <= k1)
            if m.sum() < 6:
                continue
            x = a[m]
            R[v]["t"].append(x[-1, 0] - x[0, 0]); R[v]["pw"].append(x[:, 2].mean()); R[v]["frac"].append(np.mean(x[:, 2] <= 130))
            for c in CAUSAS:
                R[v][c].append(sec[v][c])   # media por corrida (la mediana da 0: la mayoría de corridas no tiene el tope)
        m = (a[:, 3] >= 1) & (a[:, 3] <= 11)
        if m.sum() > 6:
            T["t"].append(a[m][-1, 0] - a[m][0, 0]); T["pw"].append(a[m][:, 2].mean())
        n = 0; prev = -9
        for te, mm in ev:
            if "lejos de la ruta" in mm:
                n += te - prev > 1.0; prev = te
            q = LOC.search(mm) if "[LOCUPD]" in mm else None
            if q:
                corr.append(max(abs(int(q[1])), abs(int(q[2]))))
            q = DMV.search(mm)
            if q:
                dist.append(int(q[1]))
        ep.append(n)
        cte_all += cte
        if fail:
            fails["tc%s %s" % fail] += 1
    f = lambda L, p=50: round(float(np.percentile(L, p)), 2) if len(L) else None
    res = {"n": len(corridas), "episodios_lejos_por_corrida": round(float(np.mean(ep)), 2) if ep else None,
           "LOCUPD_p50_p90": [f(corr, 50), f(corr, 90)], "cte_p50_p90": [f(cte_all, 50), f(cte_all, 90)] if cte_all else "n/d",
           "confirmacion_d_med_p10": [f(dist, 50), f(dist, 10)], "total_t_pw": [f(T["t"]), f(T["pw"])], "fallas": dict(fails)}
    for v, _, _ in VUELTAS:
        res[v] = {k: f(R[v][k]) for k in ("t", "pw", "frac") if R[v][k]}
        res[v].update({"s_" + c: round(float(np.mean(R[v][c])), 2) for c in CAUSAS if R[v][c]})
    return res


def runs(spec):
    out = []
    for part in spec.split(","):
        a, _, b = part.partition("-")
        out += range(int(a), int(b or a) + 1)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--real", required=True)
    p.add_argument("--twin", action="append", default=[])
    args = p.parse_args()
    tables = {}
    R = []
    for r in runs(args.real):
        try:
            R.append(real_run(r))
        except OSError:
            pass
    tables["real " + args.real] = resumen(R)
    for pat in args.twin:
        T = [twin_run(d) for d in glob.glob(f"{ROOT}/banco/lat.noindex/m2/{pat}/n*/s*/")]
        tables["gemelo " + pat] = resumen(T)
    print(json.dumps(tables, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
