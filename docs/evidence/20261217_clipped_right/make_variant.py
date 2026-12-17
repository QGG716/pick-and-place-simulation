"""Add the measured connected side of a bottom-clipped top face to its consistency check."""
import json
import sys
from pathlib import Path

OLD = 'single_carton.field_obsR_20261217_gate80_right'
NEW = 'single_carton.field_obsR_20261217_clipped_right'
POLICY = {
    'mode': 'ACCEPT_CONNECTED_SIDE_SUPPORT_BEFORE_UNION',
    'basis': ('USER_2026_12_17_CAMERA_FIXED; yellow frame 2 right carton has a '
              'measured connected front plane although its top mask ends at the image bottom'),
}


def build(directory):
    directory = Path(directory)
    sources = [directory / f'{OLD}.json', directory / f'{OLD}_gemini335l.json']
    sources += sorted(directory.glob(f'{OLD}_gemini335l.calib-*.json'))
    written = []
    for source in sources:
        old = json.loads(source.read_text(encoding='utf-8'))
        assert 'clipped_side_consistency' not in old['geometry']
        new = json.loads(json.dumps(old))
        new['geometry']['clipped_side_consistency'] = POLICY
        new['field_variant_basis'] += '; 2026-12-17 fixed-camera clipped right carton side support'
        assert {key for key in set(old) | set(new) if old.get(key) != new.get(key)} == {
            'geometry', 'field_variant_basis'}
        target = directory / source.name.replace(OLD, NEW)
        if target.exists():
            raise FileExistsError(target)
        target.write_text(json.dumps(new, ensure_ascii=False, indent=1), encoding='utf-8')
        if '.calib-' in source.name:
            import os
            stat = source.stat()
            os.utime(target, (stat.st_atime, stat.st_mtime))
        written.append(target)
    return written


if __name__ == '__main__':
    for path in build(sys.argv[1]):
        print(path)
