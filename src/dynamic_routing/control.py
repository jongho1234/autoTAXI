"""Edit only the experiment's JSON cost overrides, without touching Autoware."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("state_file", type=Path)
    parser.add_argument("action", choices=("block", "unblock", "traffic", "obstacle", "reset", "block-road", "unblock-road", "traffic-road", "preview", "live", "reroute"))
    parser.add_argument("lanelet_id", nargs="?", type=int)
    parser.add_argument("value", nargs="?")
    args = parser.parse_args()
    if args.action not in ("reset", "live", "reroute") and args.lanelet_id is None:
        parser.error("lanelet_id is required")
    state = {"blocked_lanelets": [], "traffic_counts": {}, "partial_obstacles": []}
    if args.state_file.exists():
        state.update(json.loads(args.state_file.read_text(encoding="utf-8")))
    network_path = args.state_file.parent / "display_network.json"
    if args.action in ("block-road", "unblock-road", "traffic-road"):
        network = json.loads(network_path.read_text())
        if str(args.lanelet_id) not in network["edges"]:
            parser.error("unknown road edge; use dynamic_routing.sh roads")
    if args.action == "preview":
        metadata = json.loads((args.state_file.parent / "road-metadata.json").read_text())
        if (not args.value or str(args.lanelet_id) not in metadata["lanes"] or
                args.value not in metadata["lanes"]):
            parser.error("preview requires two valid lanelet IDs")
    blocked = set(state["blocked_lanelets"])
    partial = set(state["partial_obstacles"])
    lane_id = args.lanelet_id
    roads = set(state.get("blocked_roads", []))
    if args.action == "reroute":
        if args.lanelet_id not in (0,1):
            parser.error("reroute requires 0 (off) or 1 (on)")
        state['enable_dynamic_reroute'] = bool(args.lanelet_id)
    elif args.action == "block-road":
        roads.add(lane_id)
    elif args.action == "unblock-road":
        roads.discard(lane_id)
    elif args.action == "traffic-road":
        if args.value is None or not args.value.isdigit():
            parser.error("traffic-road requires a nonnegative vehicle count")
        counts = state.setdefault("road_traffic_counts", {})
        if int(args.value):
            counts[str(lane_id)] = int(args.value)
        else:
            counts.pop(str(lane_id), None)
    elif args.action == "preview":
        state["preview"] = {"start": lane_id, "goal": int(args.value)}
    elif args.action == "live":
        state.pop("preview", None)
    elif args.action == "block":
        blocked.add(lane_id)
    elif args.action == "unblock":
        blocked.discard(lane_id)
    elif args.action == "traffic":
        if args.value is None or not args.value.isdigit():
            parser.error("traffic requires a nonnegative vehicle count")
        count = int(args.value)
        if count:
            state["traffic_counts"][str(lane_id)] = count
        else:
            state["traffic_counts"].pop(str(lane_id), None)
    elif args.action == "obstacle":
        if args.value == "partial":
            partial.add(lane_id)
            blocked.discard(lane_id)
        elif args.value == "full":
            blocked.add(lane_id)
            partial.discard(lane_id)
        elif args.value == "clear":
            blocked.discard(lane_id)
            partial.discard(lane_id)
        else:
            parser.error("obstacle requires partial, full, or clear")
    elif args.action == "reset":
        enabled = state.get('enable_dynamic_reroute')
        state = {"blocked_lanelets": [], "traffic_counts": {}, "partial_obstacles": []}
        if enabled is not None:
            state['enable_dynamic_reroute'] = enabled
        blocked.clear()
        partial.clear()
        roads.clear()
    state["blocked_roads"] = sorted(roads)
    state["blocked_lanelets"] = sorted(blocked)
    state["partial_obstacles"] = sorted(partial)
    args.state_file.parent.mkdir(parents=True, exist_ok=True)
    temporary = args.state_file.with_name(f"{args.state_file.name}.tmp.{os.getpid()}")
    temporary.write_text(json.dumps(state, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    temporary.replace(args.state_file)
    print(json.dumps(state, sort_keys=True))


if __name__ == "__main__":
    main()
