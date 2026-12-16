"""Read-only shoulder-body evidence; no map edits or vehicle placement commands."""
import math
from pull_over.shoulder_segments import map_inventory
from pull_over.geometry import footprint,contained
from .npc import rear_right_target


class ShoulderBoardingSites:
    def __init__(self,map_path):
        from .native_geometry import load_local_geometry
        from shapely.geometry import Polygon
        self.Polygon=Polygon
        # Reuse the existing map/vehicle-hash-checked Pull Over inventory.
        # A direct constructor rebuilt it inside every Route observer's first
        # callback, blocking API responses past the unchanged client deadline.
        self.shoulders=map_inventory(map_path)
        native=load_local_geometry(map_path)
        self.native_geometry_evidence={k:native[k] for k in ('source','projector_type','map_sha256','binary_sha256')}
        self.native={key:Polygon([(p[0],p[1]) for p in lane['polygon']])
            for key,lane in native['lanelets'].items() if lane['subtype']=='road_shoulder'}

    def _containing(self,pose,*,margin=.15):
        body=footprint(*pose,margin=margin)
        result=[]
        for key,row in self.shoulders.rows.items():
            polygon=self.native.get(key)
            if (row['polygon_valid'] and polygon is not None and polygon.is_valid and
                contained(body,row['polygon'],True) and polygon.contains(self.Polygon(body))):result.append(key)
        return result

    def verify_ego(self,ego):
        t=ego.get_transform();yaw=math.radians(t.rotation.yaw)
        # The live bridge defines base_link 1.14294m behind CARLA actor origin.
        # The model guard in ShoulderMap checks the existing Ford vehicle YAML.
        pose=(t.location.x-1.14294*math.cos(yaw),-t.location.y+1.14294*math.sin(yaw),-yaw)
        ids=self._containing(pose)
        if not ids:raise RuntimeError('EGO_FULL_FOOTPRINT_NOT_INSIDE_NATIVE_SHOULDER')
        return dict(state='SHOULDER_BODY_CONFIRMED',lanelets=ids,map_sha256=self.shoulders.sha256,
                    vehicle_sha256=self.shoulders.vehicle_sha256,pose=list(pose),margin_m=.15,
                    legal_permission='UNCONFIRMED_GEOMETRY_ONLY')

    def candidates(self,ego,nav_points,*,limit=10):
        """Geometry + sampled walking access, never a Route/placement approval."""
        b=ego.bounding_box;out=[];current=ego.get_location()
        for key,row in self.shoulders.rows.items():
            for i in row['valid_indices'][::5]:
                p=row['centre'][i];a=row['centre'][i-1];z=row['centre'][i+1]
                yaw=math.atan2(z[1]-a[1],z[0]-a[0]);pose=(p[0],p[1],yaw)
                if key not in self._containing(pose):continue
                # Convert rear axle ROS pose back to CARLA actor origin.
                actor=(p[0]+1.14294*math.cos(yaw),-p[1]-1.14294*math.sin(yaw),p[2],-yaw)
                target=rear_right_target((b.location.x,b.location.y,b.location.z),
                    (b.extent.x,b.extent.y,b.extent.z),actor)
                near=[n for n in nav_points if math.hypot(n.x-target.waiting[0],n.y-target.waiting[1])<=1. and
                    math.hypot(n.x-target.anchor[0],n.y-target.anchor[1])<=2.5 and abs(n.z-p[2])<1.5]
                if not near:continue
                n=min(near,key=lambda n:math.hypot(n.x-target.waiting[0],n.y-target.waiting[1]))
                out.append(dict(state='SITE_CANDIDATE_NOT_EXECUTION_AUTHORIZED',lanelet_id=key,
                    carla_road=row['carla_road'],carla_lane=row['carla_lane'],rear_axle_ros=pose,
                    actor_carla=actor,door_target=target.__dict__,nav_point=(n.x,n.y,n.z),
                    distance_from_current_m=math.hypot(actor[0]-current.x,actor[1]-current.y),
                    map_sha256=self.shoulders.sha256,legal_permission='UNKNOWN',
                    scene_clearance='NOT_TESTED',walking_corridor='NOT_TESTED'))
        return sorted(out,key=lambda c:c['distance_from_current_m'])[:limit]
