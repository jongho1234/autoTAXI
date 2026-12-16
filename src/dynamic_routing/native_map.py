"""Load/restore an isolated verified map through installed ROS composition APIs.

Explicit test operation: requires stationary Ego in STOP, clears its route,
replaces only the vector-map loader, and checks the live RouteHandler graph.
Original files, pointcloud map, bridge and Autoware core remain unchanged.
"""
import argparse
import json
from pathlib import Path
from time import monotonic

from dynamic_routing.lanelet_graph import LaneletGraph
from dynamic_routing.map_repairs import sha256, validate_repaired_graph
from dynamic_routing.network_validation import native_request


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-path', required=True)
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--restore', action='store_true')
    parser.add_argument('--speed-limit-kmh', type=float)
    args=parser.parse_args()
    path=Path(args.map_path)
    graph=LaneletGraph(str(path))
    if not args.restore:
        report=json.loads(path.with_suffix('.repairs.json').read_text())
        if report['output_sha256']!=sha256(path) or report['source_sha256']!=sha256(report['source_map']):
            raise ValueError('Map repair evidence does not match current files')
        validate_repaired_graph(LaneletGraph(report['source_map']), graph, report)
    speed_report = None
    if args.speed_limit_kmh is not None:
        from dynamic_routing.speed_limits import with_default_speed_limit
        path = Path(args.output_dir) / 'Town03' / 'lanelet2_map.osm'
        speed_report = with_default_speed_limit(args.map_path, path, args.speed_limit_kmh)
        speed_graph = LaneletGraph(str(path))
        if (speed_graph.edges != graph.edges or speed_graph.lines != graph.lines or
                speed_graph.lengths != graph.lengths):
            raise ValueError('Speed-limit copy changed geometry or connectivity')
        graph = speed_graph
    import carla
    import rclpy
    from autoware_adapi_v1_msgs.msg import OperationModeState
    from autoware_adapi_v1_msgs.srv import ClearRoute
    from composition_interfaces.srv import ListNodes,UnloadNode,LoadNode
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile,DurabilityPolicy
    rclpy.init();node=rclpy.create_node('experimental_map_validation_loader');modes=[]
    node.create_subscription(OperationModeState,'/api/operation_mode/state',modes.append,
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    record={'requested_map':str(path),'restore':args.restore,'result':'NOT_PROVEN'}
    if speed_report is not None:
        record['speed_limit'] = speed_report
    out=Path(args.output_dir);out.mkdir(parents=True,exist_ok=True)
    def call(cls,name,request):
        client=node.create_client(cls,name)
        try:
            if not client.wait_for_service(timeout_sec=5):raise RuntimeError('Service unavailable: '+name)
            future=client.call_async(request);deadline=monotonic()+30
            while not future.done() and monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
            if not future.done():raise TimeoutError(name)
            return future.result()
        finally:node.destroy_client(client)
    try:
        deadline=monotonic()+10
        while not modes and monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
        if not modes or modes[-1].mode!=OperationModeState.STOP or modes[-1].is_in_transition:
            raise ValueError('Map loading requires STOP mode')
        carla_client=carla.Client('127.0.0.1',2000);carla_client.set_timeout(5);world=carla_client.get_world()
        if 'Town03' not in world.get_map().name:raise ValueError('Town03 required')
        world.wait_for_tick(2)  # Observe the bridge-owned tick; never advance it.
        egos=[a for a in world.get_actors().filter('vehicle.*') if a.attributes.get('role_name')=='ego_vehicle']
        if len(egos)!=1 or egos[0].get_velocity().length()>.1:raise ValueError('Real Ego must be stationary')
        response=call(ClearRoute,'/api/routing/clear_route',ClearRoute.Request())
        if not response.status.success:raise ValueError(response.status.message)
        names=['use_sim_time','allow_unsupported_version','center_line_resolution','use_waypoints','lanelet2_map_path']
        request=GetParameters.Request();request.names=names
        values=call(GetParameters,'/map/lanelet2_map_loader/get_parameters',request).values
        from rcl_interfaces.msg import Parameter as ParameterMsg
        previous=[ParameterMsg(name=name,value=value) for name,value in zip(names,values)]
        record['previous_map']=values[-1].string_value
        active=call(ListNodes,'/map/map_container/_container/list_nodes',ListNodes.Request())
        index=list(active.full_node_names).index('/map/lanelet2_map_loader')
        request=UnloadNode.Request();request.unique_id=active.unique_ids[index]
        unloaded=call(UnloadNode,'/map/map_container/_container/unload_node',request)
        if not unloaded.success:raise RuntimeError(unloaded.error_message)
        request=LoadNode.Request();request.package_name='autoware_map_loader'
        request.plugin_name='autoware::map_loader::Lanelet2MapLoaderNode'
        request.node_name='lanelet2_map_loader';request.node_namespace='/map'
        request.remap_rules=['output/lanelet2_map:=vector_map',
            'output/lanelet2_map_metadata:=/map/vector_map_metadata',
            'service/get_selected_lanelet2_map:=/map/get_selected_vector_map']
        request.parameters=previous[:-1]+[Parameter('lanelet2_map_path',value=str(path)).to_parameter_msg()]
        loaded=call(LoadNode,'/map/map_container/_container/load_node',request)
        if not loaded.success:
            request.parameters=previous
            restored=call(LoadNode,'/map/map_container/_container/load_node',request)
            record['rollback_success']=restored.success
            raise RuntimeError(loaded.error_message)
        record['component_id']=loaded.unique_id
    except Exception as error:
        record.update(result='FAIL', reason=str(error))
        raise
    finally:
        node.destroy_node();rclpy.shutdown()
        (out/'map-load.json').write_text(json.dumps(record,indent=2))
    expected={(a,b) for a,targets in graph.edges.items() for b in targets}
    deadline=monotonic()+20
    while monotonic()<deadline:
        native=native_request({'audit':True})
        actual={(r['source'],r['target']) for r in native.get('connections',[])}
        if set(native.get('lanelets',[]))==set(graph.lanelets) and actual==expected:
            record.update(result='PASS_NATIVE_GRAPH',lanelets=len(graph.lanelets),connections=len(expected))
            break
    else:record.update(result='FAIL',reason='Live Autoware map differs from requested map')
    (out/'map-load.json').write_text(json.dumps(record,indent=2))
    print(json.dumps(record,indent=2))
    return 0 if record['result']=='PASS_NATIVE_GRAPH' else 1


if __name__=='__main__':
    raise SystemExit(main())
