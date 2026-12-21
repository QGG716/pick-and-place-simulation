"""Stage only the two lift-camera variants and Gemini template. Keep fixed-height configs unchanged."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
from variant import variant

BASE=Path('/home/jd/eco65-field')
OLD=BASE/'20261221-3be47c8'
WORK=Path('outputs/workbench')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def stage(new,sha):
    if new!=BASE/('20261221-'+sha[:7]) or new==OLD or (new/'start-field.sh').exists():
        raise ValueError('Staging requires a fresh field tree')
    manifest=json.loads((OLD/WORK/'field-build-20261221.json').read_text())
    assert digest(new/WORK/'lift_calibration.local.json')==manifest['calibration_sha256']
    assert not manifest['automatic_lift']
    files=[v['config'] for v in manifest['variants'].values()]
    files.extend([name.split('.calib-')[0]+'.json' for name in files if '.calib-' in name])
    assert len(files)==6
    for name in files:
        p=new/WORK/name
        assert not p.is_symlink() and not p.samefile(OLD/WORK/name) and digest(p)==digest(OLD/WORK/name)
        stamp=p.stat()
        cfg=json.loads(p.read_text())
        if '20261221_layered_lift' in name:
            cfg=variant(cfg)
        if cfg.get('camera_extrinsics'):
            src=Path(cfg['camera_extrinsics'])
            dst=new/src.relative_to(OLD)
            assert digest(src)==digest(dst)
            cfg['camera_extrinsics']=str(dst)
        p.write_text(json.dumps(cfg,ensure_ascii=False,indent=2)+'\n')
        os.utime(p,ns=(stamp.st_atime_ns,stamp.st_mtime_ns))
    for src,name,expected in [
            (OLD/'start-field.sh','start-field.sh','fb134f9d951c616dabd9cf2619a89b287359ff9ee4eacaee691de3d72f959243'),
            (BASE/'start.sh','start.sh.staged','234c5b06ae43626d6399332bfd5e6045e60f1fc6d0183e4247095cdfdd3d0224')]:
        if digest(src)!=expected:
            raise ValueError('Recheck source launcher '+str(src))
        code=src.read_text().replace(OLD.name,new.name).replace('3be47c8e',sha[:8]).replace('20261221-6ef8dfe',OLD.name)
        code=code.replace('codex/eco65-vacuum-debug-review-20261221','codex/eco65-low-carton-zx-20261221')
        code=code.replace('#!/bin/bash\n','#!/bin/bash\n# 升降配置对低层箱优先尝试机械臂沿 +Z 抬升再沿 +X 外拉，升降台保持停稳。\n',1)
        dst=new/name
        with dst.open('x') as handle:
            handle.write(code)
        shutil.copymode(src,dst)
        subprocess.run(['bash','-n',str(dst)],check=True)


if __name__=='__main__':
    stage(Path.cwd(),subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
