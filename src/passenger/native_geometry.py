"""Passenger Local-map geometry through the installed Autoware Local map loader.

Never substitutes geographic projection for explicit local coordinates. No
map changes, footprint buffers, partial-map recovery, or runtime compilation.
"""
import hashlib,json,math,subprocess
from pathlib import Path
import xml.etree.ElementTree as ET
from .native.build_map_geometry import build_directory,source_hashes


def load_local_geometry(map_path):
    path=Path(map_path);digest=hashlib.sha256(path.read_bytes()).hexdigest()
    # Local maps must carry complete coordinates; do not silently mix frames.
    expected={}
    for node in ET.parse(path).getroot().findall('node'):
        tags={tag.get('k'):tag.get('v') for tag in node.findall('tag')}
        if not all(k in tags for k in ('local_x','local_y','ele')):
            raise RuntimeError('COMPLETE_LOCAL_MAP_COORDINATES_REQUIRED')
        point=tuple(float(tags[k]) for k in ('local_x','local_y','ele'))
        if not all(math.isfinite(v) for v in point):raise RuntimeError('FINITE_LOCAL_MAP_COORDINATES_REQUIRED')
        expected[node.get('id')]=point
    if not expected:raise RuntimeError('LOCAL_MAP_POINTS_REQUIRED')
    binary=build_directory()/'passenger_native_map_geometry'
    if not binary.exists():raise RuntimeError('PASSENGER_NATIVE_GEOMETRY_BUILD_REQUIRED')
    manifest=json.loads(binary.with_suffix('.build.json').read_text())
    if (manifest['sources']!=source_hashes() or
        manifest['binary_sha256']!=hashlib.sha256(binary.read_bytes()).hexdigest()):
        raise RuntimeError('PASSENGER_NATIVE_GEOMETRY_BUILD_MISMATCH')
    result=subprocess.run([str(binary),'--local-osm',str(path)],capture_output=True,text=True,timeout=15,check=True)
    data=json.loads(result.stdout)
    if data.get('source')!='AUTOWARE_LOCAL_MAP_LOADER' or data.get('projector_type')!='Local':
        raise RuntimeError('AUTOWARE_LOCAL_PARSER_REQUIRED')
    if set(data['points'])!=set(expected):raise RuntimeError('NATIVE_LOCAL_POINT_SET_MISMATCH')
    for key,p in expected.items():
        q=data['points'][key]
        if len(q)!=3 or not all(math.isfinite(v) for v in q) or math.dist(p,q)>1e-8:
            raise RuntimeError('AUTOWARE_LOCAL_COORDINATE_MISMATCH: '+key)
    if hashlib.sha256(path.read_bytes()).hexdigest()!=digest:raise RuntimeError('MAP_CHANGED_DURING_NATIVE_LOAD')
    data['map_sha256']=digest
    data['binary_sha256']=manifest['binary_sha256']
    return data


def passenger_road_graph(map_path):
    """Coordinate adapter only; existing Lanelet2 determines ALL legal relations.

    Dijkstra graph/code is untouched. Restore authoritative Local coordinates
    before querying Native topology or deriving road centre lines.
    """
    import lanelet2
    import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401  (roundabout element)
    from types import SimpleNamespace
    authoritative=load_local_geometry(map_path)
    native=lanelet2.io.load(str(map_path),lanelet2.projection.LocalCartesianProjector(lanelet2.io.Origin(0,0)))
    for p in native.pointLayer:
        p.x,p.y,p.z=authoritative['points'][str(p.id)]
    rules=lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,lanelet2.traffic_rules.Participants.Vehicle)
    routing=lanelet2.routing.RoutingGraph(native,rules)
    lanes={int(l.id):l for l in native.laneletLayer if 'subtype'in l.attributes and l.attributes['subtype']=='road'and rules.canPass(l)}
    lines={lid:[(float(p.x),float(p.y),float(p.z))for p in lane.centerline]for lid,lane in lanes.items()}
    return SimpleNamespace(lanelet_map=native,routing=routing,lanelets=lanes,lines=lines,map_sha256=authoritative['map_sha256'])
