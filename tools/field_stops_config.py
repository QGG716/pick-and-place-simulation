"""Write a copy of a field configuration with the 2026-12-24 field-stop options switched on, and print its path.

usage: python tools/field_stops_config.py CONFIG [--retry]
The copy goes to <config folder>/field-stops/, where tools/field_camera.py of no field tree looks for calibrations.
Not switched on without --retry: unmeasurable_frame_retry, because people are not detected and the job goes on by
itself once they leave the picture. Physical acceptance NOT_RUN."""
import json
import sys
from pathlib import Path

BASIS = 'field test 2026-12-24 (start-field.sh --field-stops); docs/evidence/20261224_field_stops'


def switched_on(config, retry=False):
    config['geometry'].update(
        far_edge_length_policy=dict(mode='FAR_EDGE_FROM_THE_MASK_OUTLINE', basis=BASIS),
        type_height_from_seam_policy=dict(mode='FRONT_SEAM_PICKS_THE_TYPE_HEIGHT', basis=BASIS),
        lone_top_type_height_policy=dict(mode='WHOLE_TOP_FACE_GIVES_THE_TYPE_HEIGHT_WITHOUT_A_SIDE', basis=BASIS))
    job = config['continuous_job']
    job['target_order']['unresolved_outside_channel'] = dict(mode='WHOLLY_OUTSIDE_THE_CHANNEL_IS_NOT_OF_THE_LAYER', basis=BASIS)
    if retry:
        job['unmeasurable_frame_retry'] = dict(mode='WAIT_AND_CAPTURE_AGAIN', attempts=3, wait_s=5, basis=BASIS)
    return config


if __name__ == '__main__':
    source = Path(sys.argv[1])
    out = source.parent/'field-stops'/source.name
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps(switched_on(json.loads(source.read_text(encoding='utf-8-sig')), '--retry' in sys.argv[2:]), ensure_ascii=False, indent=1))
    print(out)
