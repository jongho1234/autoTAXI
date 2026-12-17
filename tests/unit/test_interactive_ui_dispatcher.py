"""Exercise host STOP interruption with fake actions, never Docker or ROS."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
import unittest


class DispatcherTest(unittest.TestCase):
    @unittest.skipUnless(shutil.which('jq'), 'host start script requires jq')
    def test_weather_stop_cancellation_is_not_a_drive_failure(self):
        source = (Path(__file__).resolve().parents[2] /
                  'scripts/run/interactive_persistent_demo.sh').read_text()
        function = 'wait_demo() {' + source.split('wait_demo() {', 1)[1].split('\nstop_all_processes()', 1)[0]
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'route-response.json').write_text('{"goal_generation":2}')
            (root / 'mode-coordinator.json').write_text('{"epoch":7}')
            script = '''set -Eeuo pipefail
trap 'echo UNEXPECTED_FAILURE; exit 99' ERR
load_state() { :; }
ros_exec() { echo '{"event":"wait-arrived","result":"CANCELLED"}'; return 2; }
write_state() { echo "phase=$INTERACTIVE_PHASE"; }
stop_collision_guard() { echo UNEXPECTED_ARRIVAL; }
# wait_demo now also records and closes the drive trace.
drive_trace_event() { :; }
stop_drive_trace() { :; }
INTERACTIVE_PHASE=DRIVING
INTERACTIVE_ITERATION=1
LOG_DIR="$1"
''' + function + '\nwait_demo\n'
            result = subprocess.run(['bash', '-c', script, 'test', directory],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('phase=STOPPED', result.stdout)
            self.assertNotIn('UNEXPECTED', result.stdout)

    def test_hold_interrupts_drive_but_keeps_dispatcher_and_next_command(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            docker = root / 'docker'
            docker.write_text('#!/bin/sh\necho true\n')
            entry = root / 'entry'
            entry.write_text('#!/bin/sh\ncase "$1" in\ndrive) exec sleep 30;;\nhold|status) exit 0;;\nesac\n')
            docker.chmod(0o755); entry.chmod(0o755)
            env = dict(os.environ, PATH=str(root)+os.pathsep+os.environ['PATH'])
            script = Path(__file__).resolve().parents[2] / 'scripts/run/interactive_ui_command_server.sh'
            process = subprocess.Popen(['bash', str(script), str(entry), str(root), 'fake'], env=env,
                                       stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            def wait_for(text):
                deadline = time.monotonic()+5
                while time.monotonic()<deadline:
                    status = root / 'ui-command.status'
                    if status.exists() and text in status.read_text():
                        return
                    if process.poll() is not None:
                        self.fail(process.stderr.read().decode())
                    time.sleep(.05)
                self.fail('dispatcher did not reach '+text)
            try:
                wait_for('READY')
                (root / 'ui-command.request').write_text('drive\n')
                wait_for('RUNNING drive')
                (root / 'ui-command.request').write_text('hold\n')
                wait_for('DONE hold')
                self.assertIsNone(process.poll())
                self.assertIn('drive interrupted by hold', (root / 'ui-command-history.log').read_text())
                (root / 'ui-command.request').write_text('status\n')
                wait_for('DONE status')
            finally:
                process.terminate(); process.wait(timeout=5); process.stderr.close()


if __name__ == '__main__':
    unittest.main()
