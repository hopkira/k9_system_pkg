"""Offline tests for the SQLite persistent memory store."""

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from k9_system_pkg.memory_store import MemoryStore  # noqa: E402


class MemoryStoreTest(unittest.TestCase):
    def setUp(self):
        self.temp_dir = tempfile.TemporaryDirectory()
        self.db_path = str(Path(self.temp_dir.name) / 'memory.sqlite3')
        self.store = MemoryStore(self.db_path)

    def tearDown(self):
        self.store.close()
        self.temp_dir.cleanup()

    def test_exchange_persists_across_reopen(self):
        exchange_id, _ = self.store.record_exchange(
            session_id='1',
            person_id='Richard',
            user_text='My favourite fruit is strawberry.',
            assistant_text='Affirmative. I will remember that.',
            timestamp='2026-12-23T10:00:00+00:00',
        )
        self.store.close()
        self.store = MemoryStore(self.db_path)
        recent = self.store.recent_exchanges('Richard')
        self.assertEqual(len(recent), 1)
        self.assertEqual(recent[0].id, exchange_id)
        self.assertIn('strawberry', recent[0].user_text)
        if self.store.fts_enabled:
            results = self.store.search_exchanges(
                'strawberry',
                person_id='Richard',
            )
            self.assertEqual([item.id for item in results], [exchange_id])

    def test_recent_exchanges_can_exclude_current_session(self):
        self.store.record_exchange(
            session_id='old',
            person_id='Richard',
            user_text='Earlier question',
            assistant_text='Earlier answer',
            timestamp='2026-12-22T10:00:00+00:00',
        )
        self.store.record_exchange(
            session_id='current',
            person_id='Richard',
            user_text='Current question',
            assistant_text='Current answer',
            timestamp='2026-12-23T10:00:00+00:00',
        )
        recent = self.store.recent_exchanges(
            'Richard',
            exclude_session_id='current',
        )
        self.assertEqual([item.user_text for item in recent], [
            'Earlier question'
        ])

    def test_fact_update_preserves_history_and_deduplicates(self):
        value_blue = json.dumps('blue')
        first = self.store.record_fact(
            subject_type='person',
            subject_id='Richard',
            predicate='favourite colour',
            value_json=value_blue,
            timestamp='2026-12-22T10:00:00+00:00',
        )
        self.assertTrue(first.created)
        duplicate = self.store.record_fact(
            subject_type='person',
            subject_id='Richard',
            predicate='favourite colour',
            value_json=value_blue,
            timestamp='2026-12-22T10:05:00+00:00',
        )
        self.assertFalse(duplicate.created)
        self.assertEqual(duplicate.memory_id, first.memory_id)

        second = self.store.record_fact(
            subject_type='person',
            subject_id='Richard',
            predicate='favourite colour',
            value_json=json.dumps('red'),
            timestamp='2026-12-23T10:00:00+00:00',
        )
        self.assertTrue(second.created)
        old_id = int(first.memory_id.split(':', 1)[1])
        self.assertEqual(second.superseded_ids, [old_id])
        self.assertEqual(
            self.store.get_fact(old_id).valid_until,
            '2026-12-23T10:00:00+00:00',
        )
        active = self.store.active_facts_for_person('Richard')
        self.assertEqual(len(active), 1)
        self.assertEqual(MemoryStore.value_to_text(active[0].value_json), 'red')

        household = self.store.record_fact(
            subject_type='household',
            subject_id='household',
            predicate='wifi name',
            value_json=json.dumps('K9House'),
        )
        self.assertTrue(household.created)
        scoped = self.store.active_facts_for_person('Richard')
        self.assertEqual(len(scoped), 2)
        self.assertEqual(
            {fact.predicate for fact in scoped},
            {'favourite colour', 'wifi name'},
        )

    def test_forget_single_and_all_for_person(self):
        exchange_id, _ = self.store.record_exchange(
            session_id='1',
            person_id='Richard',
            user_text='Private note',
            assistant_text='Understood',
        )
        self.store.record_exchange(
            session_id='1',
            person_id='Sarah',
            user_text='Other note',
            assistant_text='Understood',
        )
        self.store.record_fact(
            subject_type='person',
            subject_id='Richard',
            predicate='allergy',
            value_json=json.dumps('nuts'),
        )
        self.store.record_fact(
            subject_type='household',
            subject_id='household',
            predicate='wifi name',
            value_json=json.dumps('K9House'),
        )
        result = self.store.forget_memory_id(
            f'exchange:{exchange_id}',
            person_id='Richard',
        )
        self.assertEqual(result.deleted_count, 1)
        self.assertEqual(result.exchange_ids, [exchange_id])

        result = self.store.forget_all_for_person('Richard')
        self.assertEqual(result.deleted_count, 1)
        self.assertEqual(len(result.fact_ids), 1)
        self.assertEqual(
            len(self.store.recent_exchanges('Sarah')),
            1,
        )
        self.assertEqual(
            len(self.store.active_facts_for_person('Richard')),
            1,
        )

    def test_forget_last_exchange(self):
        self.store.record_exchange(
            session_id='1',
            person_id='Richard',
            user_text='First',
            assistant_text='One',
        )
        self.store.record_exchange(
            session_id='1',
            person_id='Richard',
            user_text='Second',
            assistant_text='Two',
        )
        result = self.store.forget_last_exchange('Richard')
        self.assertEqual(result.deleted_count, 1)
        remaining = self.store.recent_exchanges('Richard')
        self.assertEqual([item.user_text for item in remaining], ['First'])


if __name__ == '__main__':
    unittest.main()
