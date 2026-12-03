import sys,ast,statistics as st,collections
R=collections.defaultdict(list)
for l in open(sys.argv[1]):
    f=l.rstrip('\n').split('\t'); R[f[0]].append(f)
for c,r in R.items():
    ok=[ast.literal_eval(x[4]) for x in r if x[3]=='OK']; pa=collections.Counter(int(x[1]) for x in r if x[3]!='OK')
    print(c.split('/')[-1],f"fallas {len(r)-len(ok)}/{len(r)} mediana3v {st.median(map(sum,ok)):.2f} media {st.mean(map(sum,ok)):.2f} v1 {st.mean(x[0] for x in ok):.2f} v23 {st.mean(x[1]+x[2] for x in ok):.2f} min_cono {min(float(x[5]) for x in r if x[3]=='OK'):.0f} por_acomodo {dict(sorted(pa.items()))}")
