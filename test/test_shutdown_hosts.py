"""Offline tests for host command construction and shutdown ordering."""

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from k9_system_pkg.shutdown_hosts import (  # noqa: E402
    ShutdownHostSpec,
    build_host_command,
    check_shutdown_ready,
    request_shutdown,
)


SPEC = ShutdownHostSpec(
    jetson_helper_path='/home/hopkira/.local/share/k9-controller/host.sh',
    pi_helper_path='/home/hopkira/.local/share/k9-controller/host.sh',
)


class FakeRunner:
    def __init__(self, fail_on=None):
        self.calls = []
        self.fail_on = fail_on

    def __call__(self, command, **kwargs):
        self.calls.append(command)
        key = (command[-2], command[-1])
        if self.fail_on == key:
            return SimpleNamespace(returncode=1, stdout='', stderr='denied')
        return SimpleNamespace(returncode=0, stdout='', stderr='')


class ShutdownHostsTest(unittest.TestCase):
    def test_command_shapes(self):
        jetson = build_host_command(SPEC, 'jetson', 'check-off')
        self.assertEqual(
            jetson,
            [
                '/home/hopkira/.local/share/k9-controller/host.sh',
                'jetson',
                'check-off',
            ],
        )
        pi = build_host_command(SPEC, 'pi', 'off')
        self.assertEqual(pi[0], 'ssh')
        self.assertIn('BatchMode=yes', pi)
        self.assertIn('hopkira@k9-ros2-ubuntu.local', pi)
        self.assertEqual(pi[-3:], [SPEC.pi_helper_path, 'pi', 'off'])
        with self.assertRaises(ValueError):
            build_host_command(SPEC, 'unknown', 'off')

    def test_check_checks_both_hosts(self):
        runner = FakeRunner()
        ok, message = check_shutdown_ready(SPEC, runner=runner)
        self.assertTrue(ok)
        self.assertIn('authorised', message)
        self.assertEqual(
            [(c[-2], c[-1]) for c in runner.calls],
            [('pi', 'check-off'), ('jetson', 'check-off')],
        )

    def test_shutdown_order_pi_then_jetson(self):
        runner = FakeRunner()
        ok, message = request_shutdown(SPEC, runner=runner)
        self.assertTrue(ok)
        self.assertIn('scheduled', message)
        self.assertEqual(
            [(c[-2], c[-1]) for c in runner.calls],
            [
                ('pi', 'check-off'),
                ('jetson', 'check-off'),
                ('pi', 'off'),
                ('jetson', 'off'),
            ],
        )

    def test_failure_prevents_shutdown(self):
        runner = FakeRunner(fail_on=('pi', 'check-off'))
        ok, message = request_shutdown(SPEC, runner=runner)
        self.assertFalse(ok)
        self.assertIn('pi check-off failed', message)
        self.assertNotIn('off', [c[-1] for c in runner.calls])

    def test_pi_off_failure_prevents_jetson_off(self):
        runner = FakeRunner(fail_on=('pi', 'off'))
        ok, message = request_shutdown(SPEC, runner=runner)
        self.assertFalse(ok)
        self.assertIn('pi off failed', message)
        self.assertEqual(
            [c[-1] for c in runner.calls],
            ['check-off', 'check-off', 'off'],
        )


if __name__ == '__main__':
    unittest.main()
