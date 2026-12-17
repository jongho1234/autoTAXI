"""Non-driving regression tests for session entrypoint/version handling."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
HELPER = ROOT / 'scripts/run/interactive_session_runtime.sh'


class SessionRuntimeManifestTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        (self.root / 'scripts/run').mkdir(parents=True)
        (self.root / 'docker/autoware-carla/patches').mkdir(parents=True)
        for name in (
            'interactive_demo.sh', 'interactive_persistent_demo.sh',
            'interactive_persistent_demo_v4.sh', 'interactive_session_runtime.sh',
            'mode_command.py',
            'interactive_pose_manager.py', 'preemptive_lane_change.py',
            'interactive_drive_trace.py', 'ros2_lane_change_debug_prefix.sh',
            'build_bpp_lane_change_diagnostics.sh', 'build_bpp_frenet_kink_fix.sh',
            'verify_bpp_frenet_kink_runtime.py',
            'persistent_carla_interface.py', 'carla_lidar_mapping.py',
            'carla_runtime_profile.py', 'verify_carla_lidar_profile.py',
            'front_vehicle_admission.py',
            'gui_braking_distance_guard.py', 'carla_ego_torque.py',
        ):
            (self.root / 'scripts/run' / name).write_text(name + '\n')
        for name in ('__init__.py','policy.py','live_inputs.py','native_evidence.py','native_worker.py','ros_adapter.py','lane_return.py'):
            path=self.root/'src/front_vehicle_response'/name
            path.parent.mkdir(parents=True,exist_ok=True)
            path.write_text(name+'\n')
        (self.root/'config').mkdir()
        (self.root/'config/front_vehicle_response.yaml').write_text('enabled: false\n')
        (self.root/'config/candidates').mkdir(parents=True)
        (self.root/'config/candidates/town03_front_vehicle_long_range_lidar.yaml').write_text('candidate: true\n')
        (self.root/'config/maps').mkdir()
        (self.root/'config/maps/town03_v4_markings.json').write_text('{}\n')
        (self.root / 'docker/autoware-carla/patches' /
         'autoware-universe-0.52.0-lane-change-rejection-diagnostics.patch').write_text('patch\n')
        (self.root / 'docker/autoware-carla/patches' /
         'autoware-universe-0.52.0-frenet-kink-fix.patch').write_text('frenet patch\n')
        for relative in ('scripts/run/drive_stop_coordinator.py',
                         'src/route_ownership.py','src/passenger/route_contract.py',
                         'src/passenger/virtual_ros_adapter.py','src/passenger/virtual_service.py',
                         'src/pull_over/weather_execution.py','src/pull_over/passenger_workflow.py',
                         'src/dynamic_routing/dynamic_route_node.py','config/dynamic_routing.yaml',
                         'src/dynamic_routing/autoware_reroute.py','scripts/run/gui_weather_executor.py',
                         # Added to the manifest with the LiDAR-only perception and RViz scenarios.
                         'scripts/run/unrecognized_obstacle_points.py','scripts/run/interactive_gui_mode.py',
                         'scripts/run/carla_traffic_manager.py','scripts/run/interactive_scenarios.py',
                         'scripts/run/roundabout_traffic.py','scripts/run/start_interactive_scenarios.sh',
                         'config/demos/town03_scenarios.json','config/demos/town03_scenario_verification.json',
                         'src/passenger/weather_handoff.py'):
            target=self.root/relative;target.parent.mkdir(parents=True,exist_ok=True)
            target.write_text(relative+'\n')
        self.manifest = self.root / 'runtime-code-versions.sha256'

    def tearDown(self):
        self.temp.cleanup()

    def call_helper(self, command):
        return subprocess.run(
            ['bash', '-c', f'set -euo pipefail; source "{HELPER}"; {command}'],
            capture_output=True, text=True,
        )

    def test_ordinary_wrapper_manifest_applies_only_to_ordinary_engine(self):
        entry = self.root / 'scripts/run/interactive_demo.sh'
        engine = self.root / 'scripts/run/interactive_persistent_demo.sh'
        result = self.call_helper(
            f'interactive_record_runtime_code_versions "{self.root}" "{entry}" '
            f'"{engine}" "{self.manifest}"; '
            f'interactive_verify_runtime_code_versions "{self.root}" "{entry}" '
            f'"{engine}" "{self.manifest}"'
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        manifest = self.manifest.read_text()
        self.assertIn('scripts/run/interactive_demo.sh', manifest)
        self.assertIn('scripts/run/interactive_persistent_demo.sh', manifest)
        mismatch = self.call_helper(
            f'interactive_verify_runtime_code_versions "{self.root}" "{entry}" '
            f'"{self.root}/scripts/run/interactive_persistent_demo_v4.sh" "{self.manifest}"'
        )
        self.assertNotEqual(mismatch.returncode, 0)

    def test_v4_manifest_passes_and_rejects_runtime_or_source_changes(self):
        entry = self.root / 'scripts/run/interactive_persistent_demo_v4.sh'
        result = self.call_helper(
            f'interactive_record_runtime_code_versions "{self.root}" "{entry}" '
            f'"{entry}" "{self.manifest}"; '
            f'interactive_verify_runtime_code_versions "{self.root}" "{entry}" '
            f'"{entry}" "{self.manifest}"'
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('scripts/run/interactive_persistent_demo_v4.sh', self.manifest.read_text())
        for path in (
            'src/route_ownership.py',
            'src/passenger/virtual_ros_adapter.py',
            'scripts/run/drive_stop_coordinator.py',
            'scripts/run/persistent_carla_interface.py',
            'scripts/run/carla_lidar_mapping.py',
            'scripts/run/carla_runtime_profile.py',
            'scripts/run/verify_carla_lidar_profile.py',
            'config/candidates/town03_front_vehicle_long_range_lidar.yaml',
        ):
            self.assertIn(path, self.manifest.read_text())
        for path in (
            'scripts/run/build_bpp_frenet_kink_fix.sh',
            'scripts/run/verify_bpp_frenet_kink_runtime.py',
            'docker/autoware-carla/patches/autoware-universe-0.52.0-frenet-kink-fix.patch',
        ):
            self.assertIn(path, self.manifest.read_text())
        ordinary_entry = self.root / 'scripts/run/interactive_persistent_demo.sh'
        ordinary_manifest = self.root / 'ordinary.sha256'
        ordinary = self.call_helper(
            f'interactive_record_runtime_code_versions "{self.root}" "{ordinary_entry}" '
            f'"{ordinary_entry}" "{ordinary_manifest}"'
        )
        self.assertEqual(ordinary.returncode, 0, ordinary.stderr)
        self.assertNotIn('frenet-kink-fix.patch', ordinary_manifest.read_text())
        changed = self.root / 'scripts/run/preemptive_lane_change.py'
        changed.write_text('changed after start\n')
        result = self.call_helper(
            f'interactive_verify_runtime_code_versions "{self.root}" "{entry}" '
            f'"{entry}" "{self.manifest}"'
        )
        self.assertNotEqual(result.returncode, 0)

    def test_entrypoint_allowlist_rejects_unknown_script(self):
        result = self.call_helper(
            f'interactive_resolve_session_entrypoint "{self.root}" '
            f'"{self.root}/scripts/run/not-a-session.sh"'
        )
        self.assertNotEqual(result.returncode, 0)

    @unittest.skipUnless(shutil.which("jq"), "jq is required by the drive trace launcher")
    def test_shared_drive_trace_uses_unique_id_and_cleans_up_exact_process(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            fake_bin = root / 'bin'
            container = root / 'container/interactive_logs'
            fake_bin.mkdir(); container.mkdir(parents=True)
            docker = fake_bin / 'docker'
            docker.write_text(r'''#!/usr/bin/env bash
set -euo pipefail
[[ "$1" == exec ]] || exit 2
shift
if [[ "$1" == -d ]]; then
  shift; shift; shift # -d, container, bash
  [[ "$1" == -lc ]]; shift
  command="$1"
  output="$(sed -n 's/.*--output \/interactive_logs\/\([^ ]*\).*/\1/p' <<<"$command")"
  run_id="${output%-drive-trace.jsonl}"
  printf '4321\n' >"$FAKE_CONTAINER/interactive_logs/$run_id-drive-trace.pid"
  printf '{"kind":"sample"}\n' >"$FAKE_CONTAINER/interactive_logs/$run_id-drive-trace.jsonl"
  printf 'python3 /project/scripts/run/interactive_drive_trace.py --output /interactive_logs/%s-drive-trace.jsonl\n' "$run_id" >"$FAKE_CONTAINER/process.args"
  exit 0
fi
container_name="$1"; shift
command="$1"; shift
case "$command" in
  test) [[ "$1" == -s ]]; test -s "$FAKE_CONTAINER$2" ;;
  cat) cat "$FAKE_CONTAINER$1" ;;
  ps) cat "$FAKE_CONTAINER/process.args" 2>/dev/null || true ;;
  kill) output="$(sed -n 's/.*--output \/interactive_logs\/\([^ ]*\).*/\1/p' "$FAKE_CONTAINER/process.args")"; rm -f "$FAKE_CONTAINER/process.args"; printf '{"kind":"trace_stopped"}\n' >>"$FAKE_CONTAINER/interactive_logs/$output" ;;
  rm) rm -f "$FAKE_CONTAINER$2" ;;
  grep) shift; pattern="$1"; path="$2"; grep -Fq "$pattern" "$FAKE_CONTAINER$path" ;;
  *) exit 3 ;;
esac
''')
            docker.chmod(0o755)
            env = dict(os.environ, PATH=str(fake_bin)+os.pathsep+os.environ['PATH'],
                       FAKE_CONTAINER=str(root / 'container'))
            script = f'''set -euo pipefail
source "{HELPER}"
LOG_DIR="$1"; AW_CONTAINER=fake; DRIVE_TRACE_RUN_ID=""; DRIVE_ACTION_ACTIVE=0
container_running() {{ return 0; }}
ros_exec() {{ :; }}
start_drive_trace iteration-2-goal-7-attempt-test-4321
test -s "$LOG_DIR/drive-trace-active.json"
stop_drive_trace
test ! -e "$LOG_DIR/drive-trace-active.json"
'''
            result = subprocess.run(['bash', '-c', script, 'test', str(root)], env=env,
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            files = list(container.glob('iteration-2-goal-7-attempt-test-4321-drive-trace*'))
            self.assertTrue(any(p.name.endswith('.jsonl') and 'trace_stopped' in p.read_text()
                                for p in files))
            self.assertFalse(any(p.name.endswith('.pid') for p in files))

    def test_both_runners_persist_and_dispatch_the_selected_entrypoint(self):
        for name in ('interactive_persistent_demo.sh', 'interactive_persistent_demo_v4.sh'):
            source = (ROOT / 'scripts/run' / name).read_text()
            self.assertIn('INTERACTIVE_SESSION_ENTRYPOINT=$(printf', source)
            self.assertIn('interactive_resolve_session_entrypoint "$ROOT_DIR" "${INTERACTIVE_SESSION_ENTRYPOINT:-}"', source)
            self.assertIn('"$entrypoint" "$LOG_DIR" "$AW_CONTAINER"', source)
            self.assertIn('verify_runtime_code_versions\n', source.split('apply_start() {', 1)[1].split('\n}', 1)[0])
            self.assertIn('verify_runtime_code_versions\n', source.split('drive_demo() {', 1)[1].split('\n}', 1)[0])

            stop = source.split('stop_demo() {', 1)[1].split('\n}', 1)[0]
            self.assertIn('mode_command.py stop', stop)
            self.assertIn('COORDINATED_STOP_UNCONFIRMED', stop)
            self.assertNotIn('verify_runtime_code_versions', stop)

            self.assertIn('attempt_id="$run_id-attempt-$(date +%Y%m%dT%H%M%S%N)-$$"', source)
            self.assertIn('source "$ROOT_DIR/scripts/run/interactive_session_runtime.sh"', source)
            self.assertIn("trap 'handle_drive_trace_signal TERM' TERM", source)


if __name__ == '__main__':
    unittest.main()
