"""Wall-clock liveness of simulator observations; zero velocity is not liveness."""
import math
class SimulationProgressWatchdog:
    def __init__(self,wall_now,timeout=1.):
        self.last_progress=wall_now;self.timeout=timeout;self.frame=None;self.sim=None;self.stalled=False
    def observe(self,frame,sim,wall_now):
        advanced=(frame is not None and sim is not None and math.isfinite(sim) and
                  (self.frame is None or (frame>self.frame and sim>self.sim)))
        if advanced:
            self.frame=frame;self.sim=sim;self.last_progress=wall_now
        self.stalled=wall_now-self.last_progress>=self.timeout
        return not self.stalled
