import json,sys,re,glob,csv,numpy as np
def stats(fr):
    # fr: list of (t, od, yaw, tF, tL, tR, tB) in est=I
    if len(fr)<3: return None
    a=np.array(fr,float); y0=a[0,2]
    m=np.abs(a[:,2]-y0)<45
    tf=a[m,3]; tf=tf[(tf>0)&(tf<1500)]
    return dict(tF0=a[0,3],tB0=a[0,6],tFmin=tf.min() if len(tf) else np.nan,dur=a[-1,0]-a[0,0],od=a[-1,1]-a[0,1],yawmax=np.abs(a[:,2]-y0).max(),
                v=np.mean(np.abs(np.diff(a[:,1]))/np.maximum(np.diff(a[:,0]),1e-3)) )
def real(path):
    fr=[]
    for l in open(path):
        try:f=json.loads(l)
        except: continue
        a=((f.get('s') or {}).get('ack')) or {}
        if a.get('est')=='I' and 'od' in a:
            fr.append((f['t'],a['od'],a['yaw'],a['tF'],a['tL'],a['tR'],a['tB']))
    return stats(fr)
def twin(d):
    rows=list(csv.DictReader(open(d+'/trace.csv')))
    ack=[]
    for l in open(d+'/pi.log'):
        if 'RX: ACK:V2' in l and 'est=' in l:
            g=dict(x.split('=',1) for x in l.split('RX: ACK:V2,')[1].strip().split(',') if '=' in x)
            ack.append(g)
    # tiempo: de trace filas con pi_frame True en orden
    ts=[float(r['t']) for r in rows if r['pi_frame']=='True']
    fr=[]
    for i,g in enumerate(ack):
        if g.get('est')=='I' and i<len(ts):
            try: fr.append((ts[i],float(g['od']),float(g['yaw']),float(g['tF']),float(g['tL']),float(g['tR']),float(g['tB'])))
            except: pass
    return stats(fr)
def summ(name,L):
    L=[x for x in L if x]
    print(name,len(L),{k:np.round(np.nanpercentile([x[k] for x in L],[10,50,90]),1).tolist() for k in L[0]})
if __name__=='__main__':
    R=[real(p) for p in glob.glob('/Users/jesse/fox-coord.noindex/real_1202/orillas*_tele.jsonl') if 688<=int(re.search(r'orillas(\d+)_',p).group(1))<=755]
    summ('real',R)
    for tag in sys.argv[1:]:
        summ(tag,[twin(d) for d in glob.glob('/Users/jesse/fox-coord.noindex/banco/lat.noindex/m2/%s/n1/s*/'%tag)])
