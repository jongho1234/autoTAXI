"""Select the audited Town03 v2 only when the generated base is identical.

Keeps the signal manifest bound to the exact resulting map; never edits a source.
"""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

BASE_SHA256 = '4aa0044faf8191f2bc82facbdef60ee6451efe38ce459a2e1e2d6554f8bef7d5'
CORRECTED_SHA256 = 'deb678435d74ba6a83031f9ee9833ed45499ee7186a25505fb83a5a7b734c4dd'
RUNTIME_SHA256 = 'f030dfe9dd5c226f60248f195d95c8abdf8751598c971f5454657e8688e35adf'


def join_7473_to_1027(data):
    """Reuse one coincident endpoint; CARLA verifies road 526/1 -> 0/-2.

    No coordinate, lane-change marking or regulatory element is changed.
    The original audited map stays intact; only the runtime copy is repaired.
    """
    root = ET.fromstring(data)
    nodes = {n.get('id'): n for n in root.findall('node')}
    a, b = nodes['1024'], nodes['1016']
    attrs = lambda n: ({k: v for k, v in n.attrib.items() if k != 'id'},
                       [(t.get('k'), t.get('v')) for t in n.findall('tag')])
    if attrs(a) != attrs(b):
        raise ValueError('7473/1027 endpoints no longer coincide; map left unchanged')
    if data.count(b'<nd ref="1024"') != 1:
        raise ValueError('Unexpected endpoint references; map left unchanged')
    return data.replace(b'<nd ref="1024"', b'<nd ref="1016"')

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base', type=Path)
    parser.add_argument('corrected', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--manifest', type=Path, required=True)
    args = parser.parse_args()
    if args.output.resolve() in (args.base.resolve(), args.corrected.resolve()):
        raise ValueError('Output must be a separate file')
    if sha(args.base) != BASE_SHA256 or sha(args.corrected) != CORRECTED_SHA256:
        raise ValueError('Town03 map differs from the audited v2 input or output; refusing to apply')
    manifest = json.loads(args.manifest.read_text())
    if manifest['output_sha256'] != BASE_SHA256:
        raise ValueError('Signal manifest does not match the audited input map')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    runtime = join_7473_to_1027(args.corrected.read_bytes())
    if hashlib.sha256(runtime).hexdigest() != RUNTIME_SHA256:
        raise ValueError('Runtime map differs from the audited exact-node repair')
    args.output.write_bytes(runtime)
    manifest['output_sha256'] = RUNTIME_SHA256
    manifest['exact_forward_join'] = {'source': 7473, 'target': 1027,
                                     'duplicate_node': 1024, 'canonical_node': 1016}
    manifest['lane_change_variant'] = 'corrected_v2'
    args.output.with_suffix('.manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(json.dumps({'variant':'corrected_v2', 'base_sha256':BASE_SHA256,
                      'output_sha256':RUNTIME_SHA256, 'output':str(args.output)}))

if __name__ == '__main__':
    main()
