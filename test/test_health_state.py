"""Offline tests for deduplicated system health state."""

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from k9_system_pkg.health_state import (  # noqa: E402
    HealthLogStore,
    build_health_snapshot,
    camera_health,
)


class HealthStateTest(unittest.TestCase):
    def test_warn_and_error_entries_are_deduplicated(self):
        store = HealthLogStore()
        self.assertFalse(store.add('camera', 20, 'ignored info'))
        self.assertTrue(store.add(
            'camera',
            30,
            'frame timeout',
            stamp='2026-12-30T10:00:00+00:00',
        ))
        self.assertTrue(store.add(
            'camera',
            30,
            '  frame   timeout ',
            stamp='2026-12-30T10:00:02+00:00',
        ))
        self.assertTrue(store.add(
            'motor',
            40,
            'controller fault',
            stamp='2026-12-30T10:00:03+00:00',
        ))
        entries = {
            entry['node']: entry for entry in store.entries()
        }
        self.assertEqual(len(entries), 2)
        self.assertEqual(entries['motor']['severity'], 'ERROR')
        self.assertEqual(entries['camera']['severity'], 'WARN')
        self.assertEqual(entries['camera']['count'], 2)
        self.assertEqual(
            entries['camera']['last_seen'],
            '2026-12-30T10:00:02+00:00',
        )

        store.add('ears', 30, 'Ear poll 9770 timed out')
        store.add('ears', 30, 'Ear poll 9780 timed out')
        ear_entries = [
            entry for entry in store.entries()
            if entry['node'] == 'ears'
        ]
        self.assertEqual(len(ear_entries), 1)
        self.assertEqual(ear_entries[0]['count'], 2)

    def test_camera_health_reports_ok_and_problems(self):
        ok = camera_health(
            [],
            ['eye_camera', 'face_detector'],
            present_nodes=['eye_camera', 'face_detector'],
        )
        self.assertEqual(ok['status'], 'ok')
        self.assertEqual(ok['missing'], [])

        degraded = camera_health(
            [
                {
                    'severity': 'ERROR',
                    'severity_value': 40,
                    'node': 'face_detector',
                    'message': 'camera failed',
                    'count': 1,
                },
            ],
            ['eye_camera', 'face_detector'],
            present_nodes=['eye_camera'],
        )
        self.assertEqual(degraded['status'], 'degraded')
        self.assertEqual(degraded['missing'], ['face_detector'])
        self.assertEqual(len(degraded['issues']), 1)

    def test_snapshot_keeps_distinct_and_total_counts(self):
        store = HealthLogStore()
        store.add('a', 30, 'same')
        store.add('a', 30, 'same')
        store.add('b', 40, 'other')
        snapshot = build_health_snapshot(
            store,
            ['eye_camera'],
            present_nodes=['eye_camera'],
            camera_check_ready=True,
        )
        self.assertEqual(snapshot['distinct_count'], 2)
        self.assertEqual(snapshot['total_count'], 3)
        self.assertEqual(snapshot['cameras']['status'], 'ok')


if __name__ == '__main__':
    unittest.main()
