"""2026-12-18 merged-trunk variant (offline, for the before/after replays and the 3D viewer; no field tree).

single_carton.field_obsR_20261218_merged{...}.json = _order_preplan_window (= clipped_right + top_lazy_screen + the three
12-18 switches, made by the two make_variant.py of 20261217_top_lazy_screen / 20261218_region_point_window) + the native
pairs switch (20261217_native_pairs, needs install/moveit-dev24) + the three third-layer settings (20261216_third_layer).
The scissor lift is not set (offline frames have no lift height).
Usage: python make_variant.py DIR   (DIR holds the _order_preplan_window files)
"""
import importlib.util, json, os, sys
from pathlib import Path
HERE = Path(__file__).resolve().parent
def mod(p):
    s = importlib.util.spec_from_file_location(p.stem + p.parent.name, p); m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
NP = mod(HERE.parent / '20261217_native_pairs/make_variant.py'); TL = mod(HERE.parent / '20261216_third_layer/make_variant.py')
OLD, NEW = 'single_carton.field_obsR_20261218_order_preplan_window', 'single_carton.field_obsR_20261218_merged'
for src in sorted(Path(sys.argv[1]).glob(OLD + '*.json')):
    c = json.loads(src.read_text(encoding='utf-8'))
    assert 'allowed_pairs_derivation' not in c and 'transfer_line_coarse_check' not in c
    c['allowed_pairs_derivation'] = NP.DERIVATION
    c = TL.third_layer(c)
    c['field_variant_basis'] = ('2026-12-18 merged trunk (user "把几个对话的改动都合并…然后把所有改动都做到三维查看器里给我看"): '
                                'order_preplan_window + native pairs + third-layer settings; ' + c['field_variant_basis'])
    o = src.with_name(src.name.replace(OLD, NEW)); assert not o.exists(), o
    o.write_text(json.dumps(c, ensure_ascii=False, indent=1), encoding='utf-8')
    st = src.stat(); os.utime(o, (st.st_atime, st.st_mtime))
    print(o)
