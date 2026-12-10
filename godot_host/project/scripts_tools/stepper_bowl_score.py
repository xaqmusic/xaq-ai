"""stepper_bowl_score.py <dir> — score a bowl bench (stepper_bowl.sh): per arm mean ± std, then per run.
  rmax farthest radius before the first reset (m); climb the bowl floor rise there (m, the terrain gym bowl profile);
  t_last minutes to the last 3 cm gain; alive minutes before the first reset; falls belly-down resets; land landings;
  longest same-leg landing run; loops runs reaching 20; esc/esc_step/esc_ref escape fired / freed leg stepped / refused;
  ex explore episodes; hang, tmo phase hangs and timeouts.  Moved from a session scratchpad 2026-12-10."""
import sys,gzip,json,glob,math,statistics as st,os
def bowl(r): return 0.0 if r<14.5 else 1.5/(math.exp(3.0)-1)*(math.exp((min(r,26)-14.5)/3.5)-1)
def run(f):
    rows=[]
    for l in gzip.open(f,'rt',errors='replace'):
        if l.startswith('{') and '"fwd_v"' in l:
            try: rows.append(json.loads(l))
            except Exception: pass
    rows=[r for r in rows if math.hypot(r['x'],r['z'])>13]   # after the spawn
    n=len(rows); rr=[math.hypot(r['x'],r['z']) for r in rows]
    resets=[r.get('auto_reset_count',0) for r in rows]; first=next((i for i in range(n) if resets[i]>resets[0]),n)
    rmax=max(rr[:first]); best=rr[0]; tb=0
    for i in range(first):
        if rr[i]>best+0.03: best=rr[i]; tb=i
    # landings: leg at each increase of ps_land
    legs=[]; pl=rows[0].get('ps_land',0)
    for r in rows[:first]:
        if r.get('ps_land',0)>pl: pl=r['ps_land']; legs.append(r.get('ps_leg'))
    longest=cur=0; prev=None; loops=0
    for g in legs:
        cur=cur+1 if g==prev else 1; prev=g
        if cur==20: loops+=1
        longest=max(longest,cur)
    e=rows[first-1]; esc=e.get('ps_esc') or [0,0,0,0]; ex=e.get('ps_ex') or [0]
    return dict(rmax=rmax, climb=bowl(rmax), rend=rr[first-1], t_last=tb*5/52/60, alive=first*5/52/60, falls=resets[-1]-resets[0], land=len(legs), longest=longest, loops=loops,
                esc=esc[0], esc_step=esc[1], esc_ref=esc[3], ex=ex[0], hang=sum(e.get('ps_hang') or [0]), tmo=e.get('ps_tmo',0), skm=sum(e.get('ps_skm') or [0]),
                rate=max(abs(r.get('gyro_mag',0) or 0) for r in rows) if 'gyro_mag' in rows[0] else float('nan'))
D=sys.argv[1]; res={}
for f in sorted(glob.glob(D+'/*_s*.jsonl.gz')):
    a,s=os.path.basename(f).split('.')[0].split('_'); res.setdefault(a,{})[s]=run(f)
keys=['rmax','climb','t_last','alive','falls','land','longest','loops','esc','esc_step','esc_ref','ex','hang','tmo','skm']
for a in res:
    print(a,' '.join('%s %.2f±%.2f'%(k,st.mean([v[k] for v in res[a].values()]),st.pstdev([v[k] for v in res[a].values()])) for k in keys))
print()
for a in res:
    for s,v in sorted(res[a].items()): print(a,s,' '.join('%s %.2f'%(k,v[k]) for k in keys))
