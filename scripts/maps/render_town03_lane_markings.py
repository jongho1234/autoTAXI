#!/usr/bin/env python3
"""Render actual OSM boundary subtypes; no simulator or vehicle access.

Uses the same XML/local-coordinate and Pillow rendering approach as
render_town03_parking_map.py. Unspecified boundaries remain visibly distinct.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw, ImageFont


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('osm', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--policy', type=Path)
    args = parser.parse_args()
    root = ET.parse(args.osm).getroot()
    tags = lambda e: {t.get('k'):t.get('v') for t in e.findall('tag')}
    nodes = {n.get('id'):(float(tags(n)['local_x']),float(tags(n)['local_y']))
             for n in root.findall('node') if 'local_x' in tags(n)}
    ways = {w.get('id'):([nodes[n.get('ref')] for n in w.findall('nd')],tags(w))
            for w in root.findall('way')}
    used, polygons = set(), []
    ring = set(json.loads(args.policy.read_text())['roundabout_lanelets']) if args.policy else set()
    for lane in root.findall('relation'):
        if tags(lane).get('subtype')!='road':
            continue
        members = {m.get('role'):m.get('ref') for m in lane.findall('member') if m.get('type')=='way'}
        if not all(k in members for k in ['left','right']):
            continue
        used.update(members[k] for k in ['left','right'])
        polygons.append((ways[members['left']][0]+list(reversed(ways[members['right']][0])),int(lane.get('id')) in ring))
    points = [p for wid in used for p in ways[wid][0]]
    extent = [min(p[0] for p in points)-8,max(p[0] for p in points)+8,
              min(p[1] for p in points)-8,max(p[1] for p in points)+8]
    W,H,S = 2000,1450,2
    image = Image.new('RGB',(W*S,H*S),'#f4f7fb')
    draw = ImageDraw.Draw(image)
    font_path='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    def font(size):
        return ImageFont.truetype(font_path,int(size*S))
    def text(x,y,value,size=24,color='#172b4d'):
        draw.text((x*S,y*S),value,font=font(size),fill=color)
    def rect(box,fill,outline=None,width=1,radius=0):
        f=draw.rounded_rectangle if radius else draw.rectangle
        kw={'radius':radius*S} if radius else {}
        f(tuple(v*S for v in box),fill=fill,outline=outline,width=int(width*S),**kw)
    def line(points,color,width=2):
        draw.line([(x*S,y*S) for x,y in points],fill=color,width=max(1,int(width*S)),joint='curve')
    def dashed(points,color,width=2,dash=10,gap=7):
        remaining,on=dash,True
        for a,b in zip(points,points[1:]):
            length=math.dist(a,b)
            if length==0:continue
            pos=0
            while pos<length:
                distance=min(remaining,length-pos)
                if on:
                    ends=[(a[0]+(b[0]-a[0])*t/length,a[1]+(b[1]-a[1])*t/length) for t in [pos,pos+distance]]
                    line(ends,color,width)
                pos+=distance;remaining-=distance
                if remaining<1e-7:
                    on=not on;remaining=dash if on else gap
    colors={'solid':'#1268ba','dashed':'#ed8c16','solid_solid':'#8a49b3','unknown':'#9ca9b8'}
    def pane(box,bounds,title):
        rect(box,'#ffffff','#d6dfe9',1,16)
        text(box[0]+20,box[1]+12,title,27)
        left,top,right,bottom=box[0]+30,box[1]+64,box[2]-30,box[3]-28
        scale=min((right-left)/(bounds[1]-bounds[0]),(bottom-top)/(bounds[3]-bounds[2]))
        cx,cy=(left+right)/2,(top+bottom)/2
        mx,my=(bounds[0]+bounds[1])/2,(bounds[2]+bounds[3])/2
        project=lambda p:(cx+(p[0]-mx)*scale,cy-(p[1]-my)*scale)
        layer=Image.new('RGB',(W*S,H*S),'#ffffff');ld=ImageDraw.Draw(layer)
        for poly,is_ring in polygons:
            ld.polygon([(x*S,y*S) for x,y in map(project,poly)],fill='#e0f2ec' if is_ring else '#edf1f5')
        # Render the geometry onto a clipped layer so inset roads cannot leak
        # into the legend or neighboring pane.
        old=draw
        for kind in ['unknown','solid','solid_solid','dashed']:
            for wid in sorted(used,key=int):
                pts,attrs=ways[wid];sub=attrs.get('subtype','unknown')
                if sub!=kind:continue
                xy=[project(p) for p in pts]
                if kind=='dashed':
                    # Use a transparent temporary line canvas for dash strokes.
                    tmp=Image.new('RGBA',image.size);td=ImageDraw.Draw(tmp)
                    rem,on=10.,True
                    for a,b in zip(xy,xy[1:]):
                        length=math.dist(a,b);pos=0.
                        if not length:continue
                        while pos<length:
                            d=min(rem,length-pos)
                            if on:td.line([(int((a[0]+(b[0]-a[0])*t/length)*S),int((a[1]+(b[1]-a[1])*t/length)*S)) for t in (pos,pos+d)],fill=colors[kind],width=3*S)
                            pos+=d;rem-=d
                            if rem<1e-7:on=not on;rem=10. if on else 7.
                    layer.paste(tmp,mask=tmp.getchannel('A'))
                elif kind=='solid_solid':
                    for sign in [-1,1]:
                        shifted=[]
                        for i,p in enumerate(xy):
                            a,b=xy[max(0,i-1)],xy[min(len(xy)-1,i+1)]
                            dx,dy=b[0]-a[0],b[1]-a[1];norm=math.hypot(dx,dy) or 1
                            shifted.append(((p[0]-sign*dy/norm*2)*S,(p[1]+sign*dx/norm*2)*S))
                        ld.line(shifted,fill=colors[kind],width=2*S,joint='curve')
                else:
                    ld.line([(x*S,y*S) for x,y in xy],fill=colors[kind],width=(3 if kind=='solid' else 1)*S,joint='curve')
        crop=(int(left*S),int(top*S),int(right*S),int(bottom*S))
        image.paste(layer.crop(crop),(crop[0],crop[1]))
        return project,scale

    rect((0,0,W,112),'#122841')
    text(38,18,'Town03 v4 · OSM 실선 / 점선 표시',40,'#ffffff')
    text(40,75,'현재 수정 지도 속성 기준 | 도로 형상은 원본 좌표 그대로 표시',21,'#c7d9eb')
    project,scale=pane((30,133,1362,1375),extent,'전체 도로망')
    pane((1386,133,1970,789),[-43,43,-43,43],'회전교차로 확대')
    corners=[project((-43,-43)),project((43,-43)),project((43,43)),project((-43,43)),project((-43,-43))]
    dashed(corners,'#17876d',1.8,9,6)
    x,y=project((-43,43));text(x-4,y-33,'회전교차로 확대 영역',19,'#146d59')
    bar=50*scale;line([(77,1329),(77+bar,1329)],'#263c56',3)
    text(78,1294,'50 m',19)
    rect((1386,811,1970,1375),'#ffffff','#d6dfe9',1,16)
    text(1410,831,'범례 · OSM 경계 속성',27)
    counts=Counter(ways[w][1].get('subtype','unknown') for w in used)
    for y,kind,label in [(901,'solid','실선'),(970,'dashed','점선'),(1039,'solid_solid','이중 실선'),(1108,'unknown','선 종류 미지정')]:
        if kind=='dashed':dashed([(1413,y+19),(1495,y+19)],colors[kind],3)
        elif kind=='solid_solid':
            for offset in [-3,3]:line([(1413,y+19+offset),(1495,y+19+offset)],colors[kind],2)
        else:line([(1413,y+19),(1495,y+19)],colors[kind],3 if kind=='solid' else 1.5)
        text(1514,y,label,25)
        text(1514,y+32,f'{counts[kind]}개 경계',18,'#68798f')
    rect((1406,1192,1950,1348),'#edf7f3',radius=10)
    text(1423,1205,'회전교차로: 차선 변경 금지',25,'#12674f')
    text(1423,1250,'녹색 바탕 = 조사한 회전 구간',21,'#356b5a')
    text(1423,1284,'금지 속성은 선 종류와 별도입니다.',20,'#356b5a')
    text(40,1393,'회색 보조선은 실제 실선을 뜻하지 않습니다. 점선 간격은 도식 표현입니다.',20,'#52667d')
    digest=hashlib.sha256(args.osm.read_bytes()).hexdigest()
    text(1430,1400,'OSM SHA: '+digest[:16],17,'#6a7d91')
    args.output.parent.mkdir(parents=True,exist_ok=True)
    image.resize((W,H),Image.Resampling.LANCZOS).save(args.output)
    print(json.dumps({'output':str(args.output),'sha256':digest,'boundary_counts':dict(counts)}))


if __name__=='__main__':
    main()
