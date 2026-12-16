"""Append-only, pose-scoped verification evidence; never grants Drive authority.

Failures are retained alongside successes. A map/vehicle change does not inherit
old validation. A certified point is not an interval or a whole Lanelet.
"""
import hashlib
import json
import math
from pathlib import Path

RANK = {'UNTESTED': 0, 'GEOMETRY_VALID': 1, 'ROUTE_VALIDATED': 2,
        'PLANNER_VALIDATED': 3, 'LIVE_VALIDATED': 4}


def merge(records, additions):
    merged = {r['evidence_id']: r for r in records}
    for r in additions:
        r = json.loads(json.dumps(r, allow_nan=False))
        old = merged.get(r['evidence_id'])
        if old is not None and old != r:
            raise ValueError('Evidence ID collision: immutable evidence changed')
        if r.get('status') in ('PLANNER_VALIDATED', 'LIVE_VALIDATED'):
            p = r.get('pose')
            if not p or len(p) != 3 or not all(math.isfinite(v) for v in p):
                raise ValueError('Successful spatial evidence needs an exact pose')
            if r.get('scope') != 'RECORDED_POSE_ONLY':
                raise ValueError('A point does not certify a Lanelet interval')
        merged[r['evidence_id']] = r
    return sorted(merged.values(), key=lambda r: r['evidence_id'])


def summary(records, map_sha256, vehicle_sha256):
    states = {}
    for r in records:
        if (r.get('map_sha256'), r.get('vehicle_sha256')) != (map_sha256, vehicle_sha256):
            continue
        status = r.get('status', 'UNTESTED')
        lid = str(r['lanelet_id'])
        if RANK.get(status, -1) > RANK.get(states.get(lid, 'UNTESTED'), 0):
            states[lid] = status
    return states


def source_record(root, source, pointer, **values):
    root, source = Path(root), Path(source)
    raw = source.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    # Phase summaries may be regenerated later. Keep the bytes this record
    # actually cites, so an old success cannot silently acquire new evidence.
    archive = root / 'data/pull_over/validation_evidence' / (digest + source.suffix)
    archive.parent.mkdir(parents=True, exist_ok=True)
    if not archive.exists():
        archive.write_bytes(raw)
    elif hashlib.sha256(archive.read_bytes()).hexdigest() != digest:
        raise ValueError('Archived evidence checksum mismatch')
    identity = hashlib.sha256((str(source.relative_to(root)) + ':' + digest + ':' + pointer).encode()).hexdigest()
    return dict(evidence_id=identity, source=str(source.relative_to(root)),
                archived_source=str(archive.relative_to(root)),
                source_sha256=digest, source_pointer=pointer, **values)


def save(path, records, **metadata):
    path = Path(path)
    previous = json.loads(path.read_text()).get('records', []) if path.exists() else []
    output = dict(schema_version=1, **metadata, records=merge(previous, records))
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(output, indent=2, ensure_ascii=False) + '\n')
    temporary.replace(path)
    return output
