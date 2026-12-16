"""Observer only: estimate sustained acceleration on simulation time.

Keep the independent actual-speed ceiling. A one-frame derivative of speed norm
is not a sustained acceleration model when wheel/vehicle motion oscillates at
standstill. Fit the last 0.30 s (six CARLA 50 ms intervals), retaining the raw
one-frame value as evidence. Missing/reversed time is a hard observation error.
"""
import math

def forecast_speed(samples, *, window=.30, horizon=.6):
    if len(samples)<2:raise ValueError('insufficient speed observations')
    t,v=samples[-1]
    if any(not math.isfinite(x) for pair in samples for x in pair):raise ValueError('nonfinite speed observation')
    if any(b[0]<=a[0] for a,b in zip(samples,samples[1:])):raise ValueError('nonmonotonic simulation time')
    raw=(v-samples[-2][1])/(t-samples[-2][0])
    tail=[p for p in samples if t-p[0]<=window+1e-6]
    if len(tail)<5 or tail[-1][0]-tail[0][0]<window-.06:
        return {'ready':False,'raw_acceleration':raw,'prediction':None}
    tm=sum(x for x,y in tail)/len(tail);vm=sum(y for x,y in tail)/len(tail)
    acc=sum((x-tm)*(y-vm)for x,y in tail)/sum((x-tm)**2 for x,y in tail)
    return {'ready':True,'raw_acceleration':raw,'sustained_acceleration':acc,'prediction':v+horizon*max(acc,0.)}
