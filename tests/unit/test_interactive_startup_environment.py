"""Exercise real shell functions with a fake Docker boundary; no containers."""
import json
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile
import unittest

import pytest

SOURCE = (Path(__file__).resolve().parents[2] / 'scripts/run/interactive_persistent_demo.sh').read_text()

needs_jq = unittest.skipUnless(shutil.which('jq'), 'host start script requires jq')


def function(name):
    start = SOURCE.index('\n' + name + '() {') + 1
    return SOURCE[start:SOURCE.index('\n}\n', start)+3]


class EnvironmentTests(unittest.TestCase):
    def launch(self, display, auth, running=False):
        with tempfile.TemporaryDirectory() as d:
            cmd = ['/bin/bash', './CarlaUE4.sh', '-vulkan', '-nosound', '-quality-level=Low',
                   '-windowed', '-ResX=800', '-ResY=450', '-norhithread', '-ExecCmds=t.MaxFPS 30']
            env = ['DISPLAY='+display, 'XAUTHORITY=/tmp/interactive.Xauthority']
            mounts = ([{'Source': d+'/auth', 'Destination': '/tmp/interactive.Xauthority', 'RW': False}]
                      if auth else [])
            mutations = Path(d) / 'mutations'
            script = '\n'.join([
                'set -e', 'CARLA_RES_X=800; CARLA_RES_Y=450; CARLA_RHI_THREAD=0; CARLA_MAX_FPS=30',
                'CARLA_RENDER_MODE=gui; CARLA_CONTAINER_DEFAULT=carla_test; INTERACTIVE_DISPLAY=:0',
                'XAUTHORITY_PATH='+shlex.quote(d+'/auth'),
                'die() { echo "ERROR: $*"; exit 17; }',
                'container_running() { return '+('0' if running else '1')+'; }',
                'docker() { if [[ "$1" == inspect ]]; then case "$3" in',
                "'{{json .Config.Cmd}}') printf '%s' "+shlex.quote(json.dumps(cmd, separators=(',', ':')))+';;',
                "'{{json .Config.Env}}') printf '%s' "+shlex.quote(json.dumps(env))+';;',
                "'{{json .Mounts}}') printf '%s' "+shlex.quote(json.dumps(mounts))+';;',
                "'{{.HostConfig.NetworkMode}}') echo host;; esac; else echo \"MUTATION $*\" >>"+shlex.quote(str(mutations))+"; fi; }",
                function('ensure_carla_launch_config'), 'ensure_carla_launch_config'])
            result = subprocess.run(['bash'], input=script, text=True, capture_output=True)
            result.stdout += mutations.read_text() if mutations.exists() else ''
            return result

    @needs_jq
    def test_same_command_with_stale_display_is_recreated(self):
        r = self.launch(':1', True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn('MUTATION rename', r.stdout)
        self.assertIn('DISPLAY=:0', r.stdout)
        self.assertIn('XAUTHORITY=/tmp/interactive.Xauthority', r.stdout)

    @needs_jq
    def test_same_command_without_current_auth_mount_is_recreated(self):
        self.assertIn('MUTATION rename', self.launch(':0', False).stdout)

    @needs_jq
    @pytest.mark.xfail(strict=True, reason='interactive_persistent_demo.sh returns 1 when the CARLA container '
                       'already matches; preflight calls it bare under set -e, so start aborts (V4 returns 0)')
    def test_matching_configuration_is_reused(self):
        r = self.launch(':0', True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertNotIn('MUTATION', r.stdout)

    @needs_jq
    def test_incompatible_running_container_is_preserved(self):
        r = self.launch(':1', True, running=True)
        self.assertEqual(r.returncode, 17)
        self.assertNotIn('MUTATION', r.stdout)

    def test_unconfirmed_stop_never_reaches_container_shutdown(self):
        with tempfile.TemporaryDirectory() as d:
            script = '\n'.join([
                'LOG_DIR='+shlex.quote(d), 'AW_CONTAINER=aw; CARLA_CONTAINER=carla',
                'load_state() { :; }; container_running() { return 0; }',
                'ros_exec() { return 1; }; sync_logs() { :; }',
                'stop_all_processes() { echo UNSAFE_HELPER_SHUTDOWN; }',
                'docker() { echo UNSAFE_CONTAINER_SHUTDOWN; }',
                function('stop_demo'), 'stop_demo'])
            r = subprocess.run(['bash'], input=script, text=True, capture_output=True)
            self.assertEqual(r.returncode, 1)
            self.assertNotIn('UNSAFE_', r.stdout)
            self.assertTrue((Path(d)/'STOP_FAILED').exists())
            self.assertIn('STOP_UNCONFIRMED', r.stderr)

    def test_running_carla_without_autoware_is_not_force_stopped(self):
        with tempfile.TemporaryDirectory() as d:
            script = '\n'.join([
                'LOG_DIR='+shlex.quote(d), 'AW_CONTAINER=aw; CARLA_CONTAINER=carla',
                'load_state() { :; }; container_running() { [[ "$1" == carla ]]; }',
                'docker() { echo UNSAFE_CONTAINER_SHUTDOWN; }',
                function('stop_demo'), 'stop_demo'])
            r = subprocess.run(['bash'], input=script, text=True, capture_output=True)
            self.assertEqual(r.returncode, 1)
            self.assertNotIn('UNSAFE_', r.stdout)
            self.assertIn('STOP_UNCONFIRMED', r.stderr)


if __name__ == '__main__':
    unittest.main()
