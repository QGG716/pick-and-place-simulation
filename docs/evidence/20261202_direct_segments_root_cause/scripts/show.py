import json,sys,re
for l in open(sys.argv[1]):
    r=json.loads(l)
    par={k:v for k,v in r.items() if k not in('k','targets','S_deg','S_ok','tag')}
    head=f"{r['k']:3d} {r.get('tag',''):10s} {json.dumps(par)[:70]:70s} S J1 {r['S_deg'][0]:5.1f}"
    if not r['S_ok']: print(head,'NO_START'); continue
    for t in r['targets']:
        if t['ok']:
            s=t['send']; print(head,f"y{t['y']:+.2f} OK  appr {s['approach']:4.1f} ret {s['return']:4.1f} total {sum(s.values()):5.1f}  payload {t['payload'][0]} {'' if t['payload'][1] is None else round(t['payload'][1]*100,1)}")
        else:
            w=(t.get('why') or [t.get('err') or ''])[0]
            m=re.search(r"'pair': \[([^\]]*)\]",w); st=re.match(r"(\w+):(\w+)",w); fr=re.search(r"'fraction': ([0-9.]+)",w)
            print(head,f"y{t['y']:+.2f} FAIL",(st.group(1)+':'+st.group(2)) if st else w[:120], (m.group(1).replace('site_layout_layout_','').replace("'",'')[-60:] if m else ''))
