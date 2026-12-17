# Town03 V4 presets in RViz

Select one or more presets in the Town03 dock and press **세팅 적용**. This works
while the Ego is stopped or driving. It only places vehicles: the Ego pose, Route
and driving mode are never changed. Set the Start with RViz **2D Pose Estimate**.

Applying shows exactly the selected presets. Presets that were already applied
stay as they are, deselected ones are removed, and applying the same selection
again places everything anew.

- A vehicle whose place is too close to the Ego (within its stopping distance) or
  occupied waits and is placed once the place is free.
- Stationary cars take precedence over the moving cars of preset 2: a moving car
  within 7 m of a stationary car's place is left out or removed.
- While preset 2's rain response is active, preset 2 cannot be removed or placed anew.

| Preset | Placement |
|---|---|
| 1. Roundabout (회전교차) | North entry with two cars circulating in the outer lane at 5 m/s. Once Ego circulates inside, the car behind closes up so that Ego lets it pass before changing lanes. Goal: (8, 57), heading north |
| 2. Vehicle traffic (차량 소환) | Road 6 approach, 40 NPC vehicles with a Traffic Manager target of 3 m/s, and a passenger weather event in standby |
| 3. Obstacle avoidance (장애물 회피) | Four stationary cars 45 m apart, alternating between the two lanes, with an optional car that closes both lanes beside the second one. Goal used for verification: (180, 204.4), heading west |
| 4. Cars on road 56 (56번 도로 차량소환) | Five stationary cars per direction in the outer lanes, 7 m apart, the first 28 m after the second lane begins. |
| 5. Cars on road 9 (9번도로 차량소환) | Five stationary cars per direction in the outer lanes, 7 m apart, the first 28 m after the second lane begins. |

Road numbers are the `Road ID` shown in the Dijkstra map, not CARLA road IDs. A
circle after the name marks every selected preset; its drive evidence is in the
button tooltip.

Use the ordinary Goal and Drive controls. Use the Passenger controls for the
call, pickup and boarding. The presets do not set a destination, speed limit,
traffic signal, pedestrian or road restriction. The **초기화** button also
works while driving. It removes vehicles whose IDs and roles belong to
the preset and restores weather that the preset changed. It does not remove
manually added actors or clear road restrictions.

## Manual road restrictions

Double-click a road in the Dijkstra map, then press **통행 불가 지정** or
**통행 불가 해제**. The selected road and acknowledged restriction are shown
above the map controls. The native Dijkstra node uses the current vehicle
position and mission destination to request a viable replacement via the
existing Route Ownership and Autoware approval path. A restriction may be
confirmed even when a new Route is still pending or rejected. The existing map
and reroute status report those states separately.

## Passenger weather event

Preset 2 waits for an onboard passenger's final destination leg, the current
accepted Route and physical departure. The configured trigger is three metres
of observed travel on that Route. One rain event is bound to the current call,
Goal, Route and Coordinator epoch. The weather executor uses its existing
shoulder or safety fallback and requires its existing dry-weather clearance
and physical HOLD. Recovery validates the unchanged destination and submits a
fresh request via normal GUI Drive admission. User STOP, a replacement Goal,
safety failure and an uncertain route request invalidate automatic recovery.

The [verification ledger](../../config/demos/town03_scenario_verification.json)
records previous full-drive evidence. Placement does not start a new drive or
reuse another drive's approval.
