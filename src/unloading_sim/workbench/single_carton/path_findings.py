"""Keep the native request's local coordinates and the parent path coordinates separate."""


def finding(scope, count, start, end, failure=None, status=None):
    out = dict(scope=scope, path_states=count, checked_range=[start, end],
               status=status or ('REJECTED' if failure else 'PASS'))
    if isinstance(failure, dict):
        out.update({k: failure[k] for k in ('pair', 'fraction', 'surface_distance_m', 'reason') if k in failure})
        if 'edge' in failure:
            out['local_edge'] = int(failure['edge'])
            out['edge_in_path'] = failure.get('edge_in_path', start + out['local_edge'])
    return out


def complete_check(count, parts, valid):
    for a, b, reply in sorted(parts, key=lambda part: part[0]):
        bad = reply.get('path_failure') or reply.get('failure')
        if reply.get('path_failure') is not None or not (reply.get('native_valid') and reply.get('legacy_intersection_valid')):
            result = finding('FULL_PATH', count, a, b, bad, 'REJECTED')
            result['failing_chunk'] = result['checked_range']
            result['checked_range'] = [0, count - 1]
            return result
    return finding('FULL_PATH', count, 0, count - 1, status='PASS' if valid else 'REJECTED')


def profile_report(segment):
    stop = segment.get('stopped_by')
    count = len(segment['prepared']['collision_path'])
    return dict(segment=segment['record'], stopped_by=stop, tail=segment.get('tail_check'),
                full=segment.get('full_check', dict(scope='FULL_PATH', path_states=count, status='INCOMPLETE')),
                queued_chunks_skipped=segment.get('skipped_chunks', 0))
