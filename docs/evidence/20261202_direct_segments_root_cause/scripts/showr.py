import sys,json,re
for l in open(sys.argv[1]):
    r=json.loads(l)
    if r['ok']: print(r['task'],r['release_xy'],'OK plan %.1fs'%r['plan_s'],'appr %.1f ret %.1f total %.1f'%(r['send']['approach'],r['send']['return'],sum(r['send'].values())),r['target'],r['payload'][0],None if r['payload'][1] is None else round(r['payload'][1]*100,1),'qr',r.get('qr'))
    else:
        w=(r['why'][0] if r['why'] else '').replace('\\','')
        m=re.search(r"'pair': \[([^\]]*)\]",w); st=re.findall(r'(approach|contact|detach|return):([A-Z_]+)',w)
        print(r['task'],r['release_xy'],'FAIL plan %.1fs'%r['plan_s'],st[-1] if st else w[:150],(m.group(1).replace('site_layout_layout_','')[-64:] if m else ''))
