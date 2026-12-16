"""Session-bound deployment receipts; file existence alone never enables Drive.

The verifier is not a security boundary against arbitrary external ROS clients.
Deployment requires a fresh server session, identified code, a guarded STOP,
fresh physical HOLD and the explicit preflight tool's successful checks.
"""
import hashlib,json,os,time
from pathlib import Path

ROOT=Path(__file__).resolve().parent
FILES=('drive_stop_coordinator.py','mode_command.py','mode_observation.py',
       'coordinator_deployment.py','interactive_pose_manager.py','verify_mode_deployment.py',
       'low_speed_validation.py','persistent_carla_interface.py',
       'bridge_spawn_hold.py','bridge_hold_policy.py','carla_runtime_profile.py',
       'road_goal_alignment.py')
# Additive manager attestation keeps the existing Bridge receipt schema intact.
# The GUI entry points verify these helpers before admitting any new Drive.
GUI_FILES=('interactive_drive_admission.py','interactive_gui_mode.py','front_vehicle_admission.py',
           '../../src/front_vehicle_response/policy.py',
           '../../src/front_vehicle_response/__init__.py',
           '../../src/front_vehicle_response/ros_adapter.py',
           '../../src/front_vehicle_response/live_inputs.py',
           '../../src/front_vehicle_response/native_evidence.py',
           '../../src/front_vehicle_response/native_worker.py',
           '../../config/front_vehicle_response.yaml','../../config/maps/town03_v4_markings.json')
# Passenger execution is part of future source attestation, never a permit bypass.
GUI_FILES += tuple('../../src/passenger/'+p.name for p in sorted((ROOT/'../../src/passenger').resolve().glob('*.py')))
GUI_FILES += ('../../config/passenger_virtual_service.yaml','route_goal_identity.py','weather_odd_monitor.py','../../config/odd.yaml','../../config/passenger_pickup_approach.yaml',
              '../../src/pull_over/native_swept_validation.py','../../src/pull_over/passenger_workflow.py',
              'passenger_virtual_ros_adapter.py','../../src/passenger/native/map_geometry.cpp',
              '../../src/passenger/native/map_geometry_build/CMakeLists.txt','../../src/passenger/native/build_map_geometry.py')
GUI_FILES += ('../../src/dynamic_routing/dynamic_route_node.py','../../config/dynamic_routing.yaml')
MODE_SERVICES=('change_to_autonomous','change_to_stop','change_to_local',
               'change_to_remote','enable_autoware_control','disable_autoware_control')
def rviz_mode_calls_disabled(argv):
    """Endpoint discovery alone can miss lazy RViz plugin clients."""
    return all('/api/operation_mode/'+s+':=/interactive/disabled_rviz_mode/'+s in argv
               for s in MODE_SERVICES)
def hashes():return {f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in FILES}
def gui_hashes():return {f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in GUI_FILES}
def identity(pid):
    p=Path('/proc')/str(pid)
    stat=(p/'stat').read_text().split(') ',1)[1].split()
    return {'pid':int(pid),'start_ticks':int(stat[19])}
def atomic(path,data):
    p=Path(path);tmp=p.with_suffix(p.suffix+'.tmp')
    tmp.write_text(json.dumps(data,indent=2));os.replace(tmp,p)
def record_new_session(log_dir):
    log=Path(log_dir);session=identity(1)
    age=time.monotonic()-session['start_ticks']/os.sysconf('SC_CLK_TCK')
    if age>120 or (log/'mode-coordinator.json').exists():
        raise RuntimeError('requires new container and unused coordinator journal')
    atomic(log/'mode-session.json',{'init':session,'recorded':time.monotonic(),'schema':1})
def attest_manager(log_dir):
    atomic(Path(log_dir)/'mode-manager-loaded.json',{'process':identity(os.getpid()),'hashes':hashes(),'gui_hashes':gui_hashes()})
def shutdown_session_verified(log_dir):
    """Verify the live session/manager identity for STOP confirmation.

    A source update after a manager was launched revokes Drive permits, but it
    must not prevent a fresh physical STOP from being confirmed at shutdown.
    The recorded process identities still bind this check to the same session.
    """
    log=Path(log_dir);r=json.loads((log/'mode-session.json').read_text())
    if r['init']!=identity(1):raise RuntimeError('session identity changed')
    a=json.loads((log/'mode-manager-loaded.json').read_text())
    if a['process']!=identity(a['process']['pid']):raise RuntimeError('manager process identity changed')
    if not isinstance(a.get('hashes'),dict) or not a['hashes']:
        raise RuntimeError('manager source attestation missing')
    if a['process']['start_ticks']<r['init']['start_ticks']:
        raise RuntimeError('manager predates session')
    return r,a

def session_verified(log_dir):
    r,a=shutdown_session_verified(log_dir)
    if a['hashes']!=hashes():raise RuntimeError('manager code/process not current')
    if a.get('gui_hashes')!=gui_hashes():raise RuntimeError('GUI admission helpers not current')
    return r,a
def verify_permit(log_dir,epoch=None):
    try:
        r,a=session_verified(log_dir);p=json.loads((Path(log_dir)/'mode-coordinator.enabled').read_text())
        return bool(p['init']==r['init'] and p['manager']==a['process'] and p['hashes']==hashes()
                    and 0<=time.monotonic()-p['created']<600
                    and (epoch is None or p['epoch']==epoch) and p['checks_passed'] is True)
    except (OSError,ValueError,KeyError,RuntimeError):return False

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('action',choices=['record-session']);p.add_argument('--log-dir',default='/interactive_logs')
    a=p.parse_args();record_new_session(a.log_dir)
