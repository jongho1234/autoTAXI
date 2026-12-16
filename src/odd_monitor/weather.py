"""Weather branch shared with ODDPolicy; never claims overall driving safety."""
import math

def weather_reasons(observation, thresholds):
    checks = (("sun_altitude_deg", "min_sun_altitude_deg", True),
              ("cloudiness", "max_cloudiness", False), ("precipitation", "max_precipitation", False),
              ("wetness", "max_wetness", False), ("fog_density", "max_fog_density", False))
    reasons=[]
    for field,key,minimum in checks:
        value=observation.get(field)
        if not isinstance(value,(int,float)) or not math.isfinite(value):
            raise ValueError('missing/nonfinite weather observation: '+field)
        if (value<thresholds[key]) if minimum else (value>thresholds[key]):
            reasons.append(dict(code='WEATHER_'+field.upper(),group='odd',severity='STOP',
                                detail=f'observed={value}, threshold={thresholds[key]}'))
    return reasons
