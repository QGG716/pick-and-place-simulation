"""Stage local configuration and launchers in a fresh 21 Dec field tree only."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess

OLD = Path('/home/jd/eco65-field/20261221-6ef8dfe')
WORK = Path('outputs/workbench')
DEBUG = dict(mode='DEBUG_EXTERNAL_CARTON_REMOVAL',
             basis='2026-12-21 用户确认关泵调试期间由现场移走上一箱，按已移走规划，照常发阀指令，真空故障只记录。')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def stage(tree, sha):
    if tree != OLD.parent/('20261221-'+sha[:7]) or tree == OLD or (tree/'start-field.sh').exists():
        raise ValueError('Only a fresh field tree can be staged')
    manifest = json.loads((OLD/WORK/'field-build-20261221.json').read_text())
    assert not manifest['automatic_lift']
    assert digest(tree/WORK/'lift_calibration.local.json') == manifest['calibration_sha256']
    configs = {entry['config'] for entry in manifest['variants'].values()}
    configs.update(name.split('.calib-')[0]+'.json' for name in list(configs) if '.calib-' in name)
    assert len(configs)==6
    for name in sorted(configs):
        path=tree/WORK/name
        if path.is_symlink() or path.samefile(OLD/WORK/name) or digest(path)!=digest(OLD/WORK/name):
            raise ValueError(name)
        stat=path.stat()
        cfg=json.loads(path.read_text())
        vacuum=cfg['vacuum']
        assert vacuum['pressure_record_only']['mode']=='RECORD_ONLY_SHORT_DWELL'
        assert 'debug_carton_removal' not in vacuum
        vacuum['debug_carton_removal']=DEBUG
        if cfg.get('camera_extrinsics'):
            old=Path(cfg['camera_extrinsics'])
            local=tree/old.relative_to(OLD)
            assert digest(local)==digest(old)
            cfg['camera_extrinsics']=str(local)
        path.write_text(json.dumps(cfg,ensure_ascii=False,indent=2)+'\n')
        os.utime(path,ns=(stat.st_atime_ns,stat.st_mtime_ns))
        print(name)
    for src,name,expected in [
        (OLD/'start-field.sh','start-field.sh','3288c6be07f90070e8d2b3a701f5c45c829f45fb287c4fd1d99a51f32ab1ebce'),
        (OLD.parent/'start.sh','start.sh.staged','564b0b2c0fa10bf92d6917853c8f0c4af5acd7f6ca0fe2e6dec8391b692375b4')]:
        if digest(src)!=expected:
            raise ValueError('Recheck source launcher '+str(src))
        code=src.read_text().replace(OLD.name,tree.name).replace('6ef8dfec',sha[:8]).replace('20261221-d7a9aa2',OLD.name)
        code=code.replace('codex/eco65-stop-frame-home-20261221','codex/eco65-vacuum-debug-review-20261221')
        code=code.replace('仅记录模式下若压力为 −1000 kPa，','关泵调试时，')
        notice='关泵调试。现场移走上一箱，照常发阀指令，真空故障仅记录。请确保人员远离机械臂运动区域。'
        code=''.join('# '+line[2:].split('压力仅记录')[0]+notice+'\n' if line.startswith('# ') and
                     '缺少吸放确认' in line else line for line in code.splitlines(keepends=True))
        if name=='start-field.sh':
            code=code.replace('echo "配置：$CFG"','echo "配置：$CFG"\necho "'+notice+'"')
        dst=tree/name
        with dst.open('x') as stream:
            stream.write(code)
        shutil.copymode(src,dst)
        subprocess.run(['bash','-n',dst],check=True)


if __name__=='__main__':
    stage(Path.cwd(),subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
