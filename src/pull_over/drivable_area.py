"""Exact drivable-area union from the active Lanelet2 OSM boundaries.

This uses the corrected map's unbuffered local_x/local_y coordinates. It is
an area-containment check only; native path bounds, Route, scene, and selected
shoulder checks remain separate mandatory gates.
"""
import hashlib
import math
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

from shapely.geometry import Polygon
from shapely.ops import unary_union


def drivable_area(path):
    p=Path(path)
    stat=p.stat()
    digest=hashlib.sha256(p.read_bytes()).hexdigest()
    return _load(str(p.resolve()),stat.st_mtime_ns,stat.st_size,digest)


@lru_cache(maxsize=4)
def _load(path,mtime_ns,size,digest):
    root=ET.parse(path).getroot()

    def tags(element):
        return {item.get('k'):item.get('v') for item in element.findall('tag')}

    nodes={}
    for node in root.findall('node'):
        values=tags(node)
        try:
            x=float(values['local_x']);y=float(values['local_y'])
        except (KeyError,TypeError,ValueError):
            continue
        if math.isfinite(x) and math.isfinite(y):
            nodes[node.get('id')]=(x,y)
    ways={}
    for way in root.findall('way'):
        try:
            ways[way.get('id')]=[nodes[item.get('ref')] for item in way.findall('nd')]
        except KeyError:
            continue

    areas=[];invalid=[]
    for relation in root.findall('relation'):
        attributes=tags(relation)
        if attributes.get('type')!='lanelet' or attributes.get('subtype') not in ('road','road_shoulder'):
            continue
        members={item.get('role'):item.get('ref') for item in relation.findall('member')}
        if members.get('left') not in ways or members.get('right') not in ways:
            invalid.append(int(relation.get('id')));continue
        polygon=Polygon(ways[members['left']]+list(reversed(ways[members['right']])))
        if not polygon.is_valid or polygon.is_empty or polygon.area<=0:
            invalid.append(int(relation.get('id')));continue
        areas.append(polygon)
    if not areas:
        raise ValueError('NO_VALID_DRIVABLE_LANELET_POLYGONS')
    return unary_union(areas),tuple(sorted(invalid)),digest
