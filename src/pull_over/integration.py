"""Prepare a disabled execution proposal, never call Operation Mode services."""
import hashlib,json
from pathlib import Path

def prepare_execution(request_id, phase4_directory, map_path, vehicle_config):
    root=Path(phase4_directory)
    result=json.loads((root/'manager_result.json').read_text())
    evidence=json.loads((root/'footprint_validation.json').read_text())['wide_selected_output']
    scope=evidence['validation_from_initial_pose']
    if result.get('candidate_id')!='SH-10204921' or result.get('status')!='PLANNER_VALIDATED':
        raise ValueError('unsupported or unvalidated evidence bundle')
    if not evidence['final_shoulder_margin015'] or scope['margin015_outside_native_area']!=0 or scope['margin015_outside_map_union']!=0:
        raise ValueError('static forward-path validation failed')
    if not request_id:raise ValueError('request_id required')
    def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
    return {'request_id':request_id,'candidate_id':result['candidate_id'],
        'state':'PREPARED_DISABLED','execution_authorized':False,
        'executor':'shared Drive/STOP Coordinator only; no independent ROS mode call',
        'map_sha256':sha(map_path),'vehicle_config_sha256':sha(vehicle_config),
        'path_sha256':sha(root/'validated_planner_path.csv'),
        'verification_scope':result['scope'],
        'pending':['coordinator deployment and ROS adapter validation','live route acceptance',
                   'real obstacle safety','stopping legality','physical HOLD verification'],
        'note':'Hashes identify inputs; this is not proof they match a future loaded map or scene.'}
