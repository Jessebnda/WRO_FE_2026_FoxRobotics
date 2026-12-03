import sys,os,json,re,subprocess,statistics as st
from concurrent.futures import ThreadPoolExecutor
ROOT=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); W=ROOT+"/banco_nube"; PY=sys.executable
os.makedirs(W+"/res",exist_ok=True); os.makedirs(W+"/tmp",exist_ok=True)
ACOMODOS = [
    "CCW W 1567 N/X2:R,S/T1:G,S/T2:R,E/T1:G,E/T4:R,W/X1:G",       # 24 %
    "CCW W 1186 E/X2:G,N/T3:R,N/T4:G,W/T1:R,S/T1:G,S/T4:R",       # 38 %
    "CW E 1472 N/X2:G,S/T3:G,S/T4:R,W/T3:G,W/T4:R,E/X1:R",        # 52 %
    "CW N 1549 W/X2:R,E/T1:G,E/T2:R,N/T2:G,S/T1:G,S/T2:R",        # 61 %
    "CCW W 1399 S/X2:G,N/T1:G,N/T2:R,E/T1:R,E/T2:G,W/T1:R",       # 67 %
    "CCW S 1272 N/X2:R,W/T3:G,W/T4:R,S/T1:G,E/T3:G,E/T2:R",       # 72 %
    "CW E 1224 S/X2:G,N/T1:R,N/T2:G,E/X1:R,W/T3:G,W/T2:R",        # 77 %
    "CCW W 1322 N/X2:R,S/T3:G,S/T4:R,W/T1:G,E/T3:G,E/T2:R",       # 81 %
    "CCW S 1504 N/X2:G,W/T3:R,W/T4:G,S/X1:R,E/T1:G",              # 85 %
    "CCW S 1690 N/X2:R,S/T1:G,S/T2:R,W/T3:R,W/T2:G,E/T1:G,E/T4:G",  # 88 %
    "CW N 1136 W/X2:G,E/T1:R,E/T2:G,N/T1:R,N/T2:R,S/T3:R,S/T4:G", # 90 %
]
A=ACOMODOS
ENVBASE={"PYTHONPATH":".","PYTHONUTF8":"1","OMP_NUM_THREADS":"1","OPENBLAS_NUM_THREADS":"1","MKL_NUM_THREADS":"1","FOX_PARK_POS":"random","TWIN_GEAR":"1.25",
"TWIN_FW_PARAMS":"serial2_us_per_char=21.7,serial_us_per_char=10.85","TWIN_PI_UART_US_PER_BYTE":"21.7","TWIN_INO":"carrera","TWIN_CAL_1202":"1","TWIN_PARK_REAL":"1","TWIN_TOF_ROI":"1","TWIN_SLIP_REAL":"1","TWIN_TAPE_ON_FLOOR":"1","TWIN_REPLAY_CAL":"1","TWIN_TOF_SHORT_K":"0.5","TWIN_MOTOR_CURVA_REAL":"1","TWIN_CAMERA_FROM_CALIB":"1","TWIN_MOTOR_REAL":"1","TWIN_VBAT":"11.5","TWIN_LENS_CALIB":"pure_pursuit/lens_calib.npz","TWIN_FW_OVER":json.dumps({"MOTOR_CURVE_LIVE":"false","PARK_G_GEOM_CW_PLAN":"false"}),"TWIN_COST_FIJO":"1","TWIN_COST_FIRST":"1.95","TWIN_COST_FRAME":"4.28","TWIN_COST_DP":"5.8","TWIN_STOP_TC":"12","TWIN_ORACULO":"1"}
def wt(c): return os.path.abspath(c)
def prep(c):
    cam=f"{wt(c)}/src/RASPI/cam/pure_pursuit/"; cj=json.load(open(cam+"carrera.json")); cfg=open(cam+"config.py",encoding="utf-8").read()
    pi={k:v for k,v in cj.items() if not k.startswith("_") and re.search(rf"^{k}\s*[:=]",cfg,re.M)}
    pi.update({"ROUTE_MOTOR_CURVE_LIVE":False,"ROUTE_FINAL_AFTER_INSIDE":True,"ROUTE_FIX_FIT_MARGIN_MM":25.0,"ROUTE_REPLAN_STALE_MAP":True,"SURPRISE_RULE":False})
    return pi
def run(a):
    c,i,n=a; d=f"{W}/tmp/ac_{os.path.basename(c)}_{i}_{n}"
    e={**os.environ,**ENVBASE,"TWIN_NOISE_SEED":str(n),"TWIN_LAYOUT":A[i],"TWIN_PI_EXTRA":json.dumps(PI[c])}
    p=subprocess.run([PY,"pure_pursuit/twin/tools/latencia/costo.py","1",d],cwd=f"{wt(c)}/src/RASPI/cam",env=e,capture_output=True,text=True,stdin=subprocess.DEVNULL)
    subprocess.run(["rm","-rf",d])
    for l in p.stdout.splitlines():
        if l.startswith("STOP "): return a,json.loads(l[l.index("{"):])
    return a,None
cs=sys.argv[1:]; PI={c:prep(c) for c in cs}
jobs=[(c,i,n) for c in cs for i in range(len(A)) for n in range(1,int(os.environ.get("ACOM_N","6"))+1)]
with ThreadPoolExecutor(int(os.environ.get("ACOM_P","14"))) as ex: R=list(ex.map(run,jobs))
out=open(W+"/res/"+os.environ.get("ACOM_OUT","acomodos.tsv"),"w")
for (c,i,n),j in R:
    if j is None: out.write(f"{c}\t{i}\t{n}\tERROR\n"); continue
    v=j['lap_times_s'][:3]; fin=sum(v)
    ch=[x for x in j['collisions']+j.get('ignored_contacts',[]) if x.get('t',1e9)<fin] if len(v)==3 else [{'cause':'sin 3 vueltas '+str(j['stop_reason'])}]
    ok=len(v)==3 and not ch and not j['pass_side_violations']
    out.write("\t".join(map(str,[c,i,n,"OK" if ok else "FALLA",v,j['min_clearance_sign_mm'],j['turns_completed'],[(x.get('cause'),round(x.get('t',0),1)) for x in j['collisions']],[x.get('cause') for x in ch] if ch else j['pass_side_violations']]))+"\n")
