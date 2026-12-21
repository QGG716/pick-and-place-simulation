"""Validate all deferred diagnostics in one dedicated run with the real offline record worker."""
from pathlib import Path
import sys
from replay import read,save
from study_report import HERE,row,compare,totals
from audit import proof

def main(root):
    expected=read(HERE/'study.json')['r6']['rows']
    data={}
    for key,baseline in expected.items():
        folder=root/'background/r6/main'/key
        r=row(folder)
        compare(baseline,r)
        if r['status']=='PLAN_READY':
            assert r['record'] and not r['record']['error']
            assert not r['record']['results'].get('RECORD_FAILED_NOT_A_DECISION')
            assert r['audit']['record_only']['incomplete']==0
            r['evidence']=proof(folder)
            assert len(r['evidence'])==r['audit']['record_only']['reused']
        data[key]=r
    result=totals(data)
    save(HERE/'background.json',dict(totals=result,rows=data))
    print(result['groups']['record'])

if __name__=='__main__':
    main(Path(sys.argv[1]))
