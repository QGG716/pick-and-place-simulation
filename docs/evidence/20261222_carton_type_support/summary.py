import json,glob,collections,sys
R=[json.loads(l) for f in glob.glob(sys.argv[1]+'/fast-*.jsonl') for l in open(f)];B=[(r['f'].split('/')[-2][:8],b) for r in R for b in r['boxes']]
print('frames',len(R),'errors',[r['error'] for r in R if 'error' in r][:4],'calls complete',all(r.get('expected')==len(r['boxes']) for r in R),'boxes',len(B),'typed',sum(bool(b['off']) for _,b in B),'pose/size/bounds same',all(b['rest_same'] for _,b in B))
print(collections.Counter((b['off'],b['on'],b['type_same'],b['result']) for _,b in B))
A=[(f,b) for f,b in B if b['act'] and b['off']]
for n in ('SMALL_175','LARGE_213','LARGE_233'):
    m=[b for f,b in A if b['off']==n];print('rule applicable',n,len(m),'unchanged',sum(b['on']==n for b in m),'smallest margins',sorted(min(b['margin']) for b in m)[:5],'reach max',max([b['reach'] for b in m if b['reach'] is not None],default=None))
for f,b in B:
    if b['result']:print(f,b)
P=[json.loads(l) for q in ('onoff','recheck') for f in glob.glob(sys.argv[1]+f'/{q}-*.jsonl') for l in open(f)];print('full scenes on/off: distinct frames',len({r['f'] for r in P}),'planning world identical',all(r.get('world_same') for r in P if 'error' not in r),'errors',sum('error' in r for r in P))
