"""Give unspecified road speed limits an explicit value in an isolated OSM copy.

Lanelet2's German urban fallback is 50 km/h even when planning.max_vel is 60.
Existing lanelet limits and speed-limit regulatory elements take precedence.
Nodes, ways, connectivity, signal IDs and explicit limits are preserved.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def with_default_speed_limit(source, output, speed_kmh):
    source, output = Path(source), Path(output)
    if source.resolve() == output.resolve():
        raise ValueError('Speed-limit output must differ from the source map')
    if not math.isfinite(speed_kmh) or speed_kmh <= 0:
        raise ValueError('Speed limit must be finite and positive')
    tree = ET.parse(source)
    relations = {r.get('id'): r for r in tree.getroot().findall('relation')}
    tags = lambda r: {t.get('k'): t.get('v') for t in r.findall('tag')}
    regulated = {i for i, r in relations.items() if tags(r).get('subtype') == 'speed_limit'}
    changed = []
    for lane_id, relation in relations.items():
        attrs = tags(relation)
        if attrs.get('type') != 'lanelet' or attrs.get('subtype') != 'road':
            continue
        if any(k == 'speed_limit' or k.startswith('speed_limit:') for k in attrs):
            continue
        if any(m.get('role') == 'regulatory_element' and m.get('ref') in regulated
               for m in relation.findall('member')):
            continue
        ET.SubElement(relation, 'tag', k='speed_limit', v=f'{speed_kmh:g} km/h')
        changed.append(int(lane_id))
    output.parent.mkdir(parents=True, exist_ok=True)
    tree.write(output, encoding='utf-8', xml_declaration=True)
    report = {'source_map': str(source), 'source_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
              'output_map': str(output), 'output_sha256': hashlib.sha256(output.read_bytes()).hexdigest(),
              'default_speed_kmh': speed_kmh, 'changed_lanelets': sorted(changed)}
    output.with_suffix('.speed-limit.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source')
    parser.add_argument('output')
    parser.add_argument('--speed-kmh', type=float, required=True)
    parser.add_argument('--signal-manifest')
    args = parser.parse_args()
    manifest = json.loads(Path(args.signal_manifest).read_text()) if args.signal_manifest else None
    if manifest and manifest['output_sha256'] != hashlib.sha256(Path(args.source).read_bytes()).hexdigest():
        raise ValueError('Source map does not match signal manifest')
    report = with_default_speed_limit(args.source, args.output, args.speed_kmh)
    if manifest:
        manifest['speed_limit_source_sha256'] = manifest['output_sha256']
        manifest['output_sha256'] = report['output_sha256']
        Path(args.output).with_suffix('.manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
