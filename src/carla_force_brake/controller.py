"""Force-only moving brake experiment for a dedicated CARLA server."""
from math import hypot, sqrt


def pedal_deceleration(pedal):
    """Trial targets, not an estimate of native wheel-brake deceleration."""
    curve = ((0., 0.), (.18, 3.), (.284, 4.), (.8, 6.), (1., 7.))
    for (p0, a0), (p1, a1) in zip(curve, curve[1:]):
        if pedal <= p1:
            return a0 + (a1-a0)*(pedal-p0)/(p1-p0)
    return curve[-1][1]


class ForceController:
    def __init__(self, mass):
        self.mass = mass
        self.previous_speed = None
        self.measured = 0.
        self.effort = 0.
        self.trim = 0.

    def step(
        self, *, vx, vy, forward, throttle, brake, target_speed,
        target_acceleration=None, dt, enabled, downhill=0.
    ):
        speed = hypot(vx, vy)
        if self.previous_speed is not None:
            # The command is an effort that already allows for the grade, so compare
            # it with the deceleration the brake itself produces, without gravity.
            observed = (self.previous_speed-speed)/dt + downhill
            self.measured += .35*(observed-self.measured)
        self.previous_speed = speed
        if not enabled or throttle > 0. or brake <= 0. or speed <= .08 or forward <= .08:
            self.effort = 0.
            self.trim = 0.
            return brake, (0., 0., 0.), 0.

        target = pedal_deceleration(brake)
        if target_acceleration is not None and target_acceleration < 0.0:
            # Control and actuation are paired by the exact command stamp.
            # The converted pedal can be much stronger than the requested
            # acceleration, so it is only an upper bound in force mode.
            target = min(target, -target_acceleration)
        elif target_speed is not None and target_acceleration is None:
            # The braking request remains authoritative. Speed error only
            # contributes a bounded correction to the requested deceleration.
            target += max(-.35*target, min(.5, .35*(speed-target_speed)))
        target = min(7., target)
        # Closed-throttle engine braking adds 1-2 m/s^2 of its own. Learn that
        # excess and take it out of the force; never push beyond the request.
        # Give it back quickly: a slow recovery left a downhill stop without brakes.
        error = target-self.measured
        self.trim = max(-1.5, min(0., self.trim + (6. if error > 0. else 2.)*dt*error))
        desired = max(.05, min(target, target + .65*(target-self.measured) + self.trim))
        self.effort += max(-12.*dt, min(12.*dt, desired-self.effort))
        # Cap the one-step impulse as longitudinal speed approaches zero.
        magnitude = self.mass * min(self.effort, max(0., (forward-.06)/dt))
        return 0., (-magnitude*vx/speed, -magnitude*vy/speed, 0.), target


def project(points, p):
    best = (float('inf'), 0.)
    station = 0.
    for a,b in zip(points, points[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1]
        length2=dx*dx+dy*dy
        if length2 == 0.:
            continue
        ratio=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/length2))
        error=hypot(p[0]-a[0]-dx*ratio,p[1]-a[1]-dy*ratio)
        length=sqrt(length2)
        best=min(best,(error,station+length*ratio))
        station+=length
    return best


def apply_brake(
    actor, command, policy, dt, target_speed=None,
    target_acceleration=None, allow_force=True
):
    """Apply one command at the bridge's existing actuation point."""
    import carla

    velocity = actor.get_velocity()
    heading = actor.get_transform().get_forward_vector()
    forward = velocity.x * heading.x + velocity.y * heading.y
    downhill = -9.81 * heading.z  # gravity along the car, positive when it pushes forward
    if abs(heading.z) < .035:
        downhill = 0.  # below 2 deg this is mostly body pitch
    if (downhill > 0. and forward <= .08 and not command.reverse and not command.hand_brake
            and target_speed is not None and target_speed >= .2
            and target_acceleration is not None and target_acceleration <= 0.
            and downhill + target_acceleration > .3):
        # Moving off downhill: gravity is meant to start the car, but the light
        # static pedal held it at standstill for good. CARLA keeps undriven wheels
        # stuck even without the brake, so give a light pedal until they turn.
        command = carla.VehicleControl(
            throttle=.15, brake=0., steer=command.steer,
            hand_brake=command.hand_brake, reverse=command.reverse,
            manual_gear_shift=command.manual_gear_shift, gear=command.gear,
        )
    brake, force, target = policy.step(
        vx=velocity.x, vy=velocity.y, forward=forward, throttle=command.throttle,
        brake=command.brake, target_speed=target_speed,
        target_acceleration=target_acceleration, dt=dt, downhill=downhill,
        enabled=(
            allow_force
            and not command.reverse and not command.hand_brake
        ),
    )
    if any(force):
        command = carla.VehicleControl(
            throttle=command.throttle, brake=brake, steer=command.steer,
            hand_brake=command.hand_brake, reverse=command.reverse,
            manual_gear_shift=command.manual_gear_shift, gear=command.gear,
        )
        actor.apply_control(command)
        actor.add_force(carla.Vector3D(*force))
    else:
        actor.apply_control(command)
    return force, target
