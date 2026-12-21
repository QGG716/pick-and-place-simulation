"""Generate a local layered configuration. No sensor, speed or safety setting is changed."""
from pathlib import Path
import json
import sys


def variant(cfg):
    assert cfg['layered_pick']['mode']=='FIELD_LAYERED_PICK'
    option=dict(mode='BASE_Z_THEN_BASE_X',max_top_m=0.,raised_top_m=.06,clearance_m=.06,
                basis='用户 2026-12-21 第五、六层允许先沿基座 +Z 再沿 +X 脱垛。以实测箱顶不高于基座原点识别低层。先抬至箱顶 60 mm，再拉包络 X 投影加 60 mm，参数为离线验证值。')
    return dict(cfg,layered_pick=dict(cfg['layered_pick'],low_carton_detach=option))


if __name__=='__main__':
    src,dst=map(Path,sys.argv[1:])
    with dst.open('x') as f:
        json.dump(variant(json.loads(src.read_text())),f,indent=2,ensure_ascii=False)
