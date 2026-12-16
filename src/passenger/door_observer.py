"""Conservative reference-image RR observer for a calibrated stationary trial.

No CARLA commands. References must be independently visually verified, not
labelled merely because an open/close call returned. This is not a universal
camera-based door/latch detector: a different camera/actor/view needs calibration.
"""
from collections import deque
from dataclasses import dataclass
import math
import time
from .door_controller import DoorObservation, DoorState


def rmse(a,b):
    if len(a)!=len(b) or not a:raise ValueError('matching nonempty image features required')
    return math.sqrt(sum((x-y)**2 for x,y in zip(a,b))/len(a))


@dataclass(frozen=True)
class DoorImage:
    features: tuple
    session_id: str
    world_id: int
    actor_id: int
    camera_id: int
    view_signature: str
    frame: int
    observed_at: float


class ReferenceDoorObserver:
    def __init__(self,*,closed_samples,open_samples,latest_image,session_id,world_id,
                 actor_id,camera_id,view_signature,clock=time.monotonic,max_age_s=1.,required_frames=3):
        if required_frames<3 or not 0<max_age_s<=1.:raise ValueError('fresh three-frame evidence required')
        self.latest_image=latest_image;self.identity=(session_id,world_id,actor_id,camera_id,view_signature)
        self.clock,self.max_age_s,self.required_frames=clock,max_age_s,required_frames
        self.samples={DoorState.CLOSED:closed_samples,DoorState.OPEN:open_samples}
        self.centers={};self.radii={}
        shape=None
        for state,samples in self.samples.items():
            if len(samples)<3:raise ValueError('at least three verified reference frames per state required')
            for a in samples:
                if not a or any(not math.isfinite(v)or not 0<=v<=1 for v in a):raise ValueError('normalized finite image features required')
                if shape is None:shape=len(a)
                if len(a)!=shape:raise ValueError('inconsistent image dimensions')
            center=tuple(sum(a[i]for a in samples)/len(samples)for i in range(shape))
            self.centers[state]=center
            # Empirical within-state variation plus one 8-bit quantization step.
            self.radii[state]=max(rmse(a,center)for a in samples)+1./255.
        self.separation=rmse(self.centers[DoorState.CLOSED],self.centers[DoorState.OPEN])
        if self.separation<=2*sum(self.radii.values()):raise ValueError('OPEN/CLOSED reference classes overlap')
        self.history=deque(maxlen=required_frames);self.command=None;self.last_diagnostics={}

    def __call__(self,command_id,after_frame,after_time):
        if self.command!=command_id:self.history.clear();self.command=command_id
        image=self.latest_image()
        if not isinstance(image,DoorImage):self.history.clear();return None
        if ((image.session_id,image.world_id,image.actor_id,image.camera_id,image.view_signature)!=self.identity or
                not math.isfinite(image.observed_at) or not after_time<=image.observed_at<=self.clock() or
                not 0<=self.clock()-image.observed_at<self.max_age_s or image.frame<=after_frame):
            self.history.clear();return None
        if not image.features or any(not math.isfinite(x)or not 0<=x<=1 for x in image.features):
            self.history.clear();return None
        try:distances={s:rmse(image.features,c)for s,c in self.centers.items()}
        except ValueError:self.history.clear();return None
        accepted=[s for s,d in distances.items()if d<=self.radii[s]]
        self.last_diagnostics=dict(frame=image.frame,distances={s.value:d for s,d in distances.items()},
            radii={s.value:d for s,d in self.radii.items()},separation=self.separation)
        if len(accepted)!=1:self.history.clear();return None
        state=accepted[0]
        if self.history and image.frame<self.history[-1][0]:self.history.clear();return None
        if not self.history or image.frame!=self.history[-1][0]:self.history.append((image.frame,state))
        if len(self.history)<self.required_frames or any(s!=state for _,s in self.history):return None
        return DoorObservation(state,*self.identity[:3],command_id,image.frame,image.observed_at,
                               'CALIBRATED_RR_REFERENCE_CAMERA_TRIAL',door='RR')
