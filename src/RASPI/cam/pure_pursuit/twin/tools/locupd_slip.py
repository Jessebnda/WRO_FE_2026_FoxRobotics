"""Patinaje del encoder a lo largo de la recta con [LOCUPD] de la tele real; desde src/RASPI/cam: python pure_pursuit/twin/tools/locupd_slip.py."""
import json,re,sys,glob,csv,numpy as np
R=re.compile(r'\[LOCUPD\] (\w+) z=(-?\d+) esp=(-?\d+) nu=([+-]?\d+) sup=(\S+)(?: cos=([\d.]+))? dx=([+-]?\d+) dy=([+-]?\d+) dh=([+-][\d.]+) pose=\((-?\d+),(-?\d+),(-?\d+)\) tc=([\d.]+)')
def real_stream(run):
    fr=[];ev=[]
    for l in open(f'/Users/jesse/fox-coord.noindex/real_1202/orillas{run}_tele.jsonl'):
        try:f=json.loads(l)
        except:continue
        s=f.get('s') or {};a=s.get('ack') or {}
        if s.get('armed') and s.get('ack_age',1)==0 and 'od' in a and a.get('est') in('S','E'):
            fr.append((f['t'],a['od'],a['yaw'],a.get('pw',0),a.get('tc',0)))
        for t,m in f.get('ev',[]):
            if '[LOCUPD]' in m:
                mm=R.match(m)
                if mm: ev.append((t,mm[1],mm[5],int(mm[7]),int(mm[8]),float(mm[12]),float(mm[13])))
    return fr,ev
def estimates(fr,ev,minpath=800):
    if len(fr)<20 or len(ev)<3: return []
    fr=np.array(fr);T=fr[:,0]
    ev=[e for e in ev if e[0]>=T[0] and e[0]<=T[-1]]
    # signo/offset de heading
    best=None
    for sg in (1,-1):
        o=np.array([e[5]-sg*np.interp(e[0],T,fr[:,2]) for e in ev]);o=np.degrees(np.angle(np.exp(1j*np.radians(o))))
        v=np.var(np.unwrap(np.radians(o)))
        if best is None or v<best[0]: best=(v,sg,o)
    _,sg,o=best
    out=[]
    last={}
    for i,e in enumerate(ev):
        ax=0 if e[3]!=0 else (1 if e[4]!=0 else None)
        if ax is None: continue
        if ax in last:
            j,_=last[ax]
            m=(T>=ev[j][0])&(T<=e[0])
            if m.sum()>5:
                od=fr[m,1];yaw=fr[m,2]
                th=np.radians(sg*yaw+o[i])  # offset del evento actual (tramo corto)
                d=np.diff(od)
                u=np.cos(th[1:]) if ax==0 else np.sin(th[1:])
                path=np.sum(d*u);tot=np.sum(np.abs(d))
                corr=e[3] if ax==0 else e[4]
                # excluye correcciones lateral-tipo grande (>150)
                if abs(path)>=minpath and abs(corr)<150:
                    out.append((-corr/path,e[0],tot/(e[0]-ev[j][0]),int(e[6]),corr,path))
        last[ax]=(i,e)
    return out
if __name__=='__main__':
    idx={int(r['run']):r for r in csv.DictReader(open('/Users/jesse/fox-coord.noindex/real_1202/indice.tsv'),delimiter='\t')}
    runs=sorted(int(re.search(r'orillas(\d+)_',p).group(1)) for p in glob.glob('/Users/jesse/fox-coord.noindex/real_1202/orillas*_tele.jsonl'))
    G={}
    for r in runs:
        try:fr,ev=real_stream(r)
        except Exception:continue
        piso='tapete' if r<648 else 'loseta'
        era='viejo' if r<688 else 'nuevo'
        for s,t,v,tc,corr,path in estimates(fr,ev):
            G.setdefault((piso,era,'v1' if tc<=3 else 'v23'),[]).append(s)
    for k,v in sorted(G.items()):
        v=np.array(v);print(k,len(v),'p10/50/90',np.round(np.percentile(v,[10,50,90]),3))
