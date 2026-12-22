import json,os
L={}
for k in('base','off','on'):
    p=f'/tmp/sw-{k}.json'; print(k,open(f'/tmp/sw-{k}.txt').read()[-200:].strip(), os.path.exists(p))
    if os.path.exists(p): L[k]=json.load(open(p))
if len(L)==3:
    b,off,on=L['base'],L['off'],L['on']
    print('errors',{k:sum('error' in v for v in L[k].values()) for k in L}, [v['error'] for v in b.values() if 'error' in v][:3])
    print('frames differing base/off',sum(b[p]!=off[p] for p in b))
    nb=lost=chg=new=chrej=0; frames=0
    for p in b:
        if 'error' in b[p]: continue
        x,y=b[p],on[p]; nb+=len(x['box']); frames+=x!=y
        for i,v in x['box'].items():
            if i not in y['box']: lost+=1; print('LOST',p[-60:-16],i,v['meas'],y['rej'].get(i))
            elif y['box'][i]!=v: chg+=1; print('CHANGED',p.split('/')[-2][:8],i,v['meas'],v['env'],'->',y['box'][i]['meas'],y['box'][i]['env'])
        for i,v in y['box'].items():
            if i not in x['box']: new+=1; print('NEW',p.split('/')[-2][:8],i,'meas',v['meas'],'env',v['env'],'type',v['type'],{k:(round(z,3) if isinstance(z,float) else z) for k,z in v['np'].items() if 'fitted' not in k},'was',x['rej'].get(i))
        chrej+=sum(i in y['rej'] and y['rej'][i][0]!=r[0] for i,r in x['rej'].items())
    print('boxes base',nb,'lost',lost,'changed',chg,'new',new,'reject reason changed',chrej,'frames differing',frames)
