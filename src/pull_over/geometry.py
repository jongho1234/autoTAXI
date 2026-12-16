"""Dependency-free conservative static footprint checks (metres, ROS map).

Not a swept-path validator. Segment contact with the boundary is rejected.
"""
import math

def cross(a,b,c): return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
def edges(p): return zip(p,p[1:]+p[:1])
def distance(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1];d=dx*dx+dy*dy
    t=max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/d)) if d else 0
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)
def intersects(a,b,c,d):
    if min(distance(a,c,d),distance(b,c,d),distance(c,a,b),distance(d,a,b))<1e-8:return True
    return cross(a,b,c)*cross(a,b,d)<0 and cross(c,d,a)*cross(c,d,b)<0

def inside(p,poly):
    if min(distance(p,a,b) for a,b in edges(poly))<1e-8:return False
    x,y=p;hit=False
    for a,b in edges(poly):
        if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:hit=not hit
    return hit

def valid_polygon(poly):
    if len(poly)<3:return False
    e=list(edges(poly))
    for i,(a,b) in enumerate(e):
        for j,(c,d) in enumerate(e):
            if j<=i+1 or (i==0 and j==len(e)-1):continue
            if intersects(a,b,c,d):return False
    return abs(sum(a[0]*b[1]-b[0]*a[1] for a,b in e))>1e-6

def footprint(x,y,yaw,front=4.0164,rear=1.36,half_width=.948,margin=.15):
    # Autoware base_link at rear axle. Never assume pose is body centre.
    cs,sn=math.cos(yaw),math.sin(yaw)
    return [(x+cs*a-sn*b,y+sn*a+cs*b) for a,b in
        ((front+margin,half_width+margin),(-rear-margin,half_width+margin),
         (-rear-margin,-half_width-margin),(front+margin,-half_width-margin))]

def contained(body,poly,polygon_valid=None):
    return (valid_polygon(poly) if polygon_valid is None else polygon_valid) and all(inside(p,poly) for p in body) and not any(intersects(a,b,c,d) for a,b in edges(body) for c,d in edges(poly))

def clearance(body,boundary):
    return min(min(distance(a,c,d),distance(b,c,d),distance(c,a,b),distance(d,a,b)) for a,b in edges(body) for c,d in zip(boundary,boundary[1:]))
