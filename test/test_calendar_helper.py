"""Offline tests for read-only ICS calendar access."""

import datetime
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from k9_system_pkg import calendar_helper as cal  # noqa: E402


SAMPLE_ICS = b"""BEGIN:VCALENDAR
VERSION:2.0
PRODID:-//K9 Test//EN
BEGIN:VEVENT
UID:past
DTSTART:20261230T090000Z
DTEND:20261230T100000Z
SUMMARY:Past event
END:VEVENT
BEGIN:VEVENT
UID:dentist
DTSTART:20261230T140000Z
DTEND:20261230T150000Z
SUMMARY:Dentist
END:VEVENT
BEGIN:VEVENT
UID:allday
DTSTART;VALUE=DATE:20261231
DTEND;VALUE=DATE:20270101
SUMMARY:All day event
END:VEVENT
BEGIN:VEVENT
UID:weekly
DTSTART:20261228T090000Z
DTEND:20261228T100000Z
RRULE:FREQ=WEEKLY;COUNT=3
SUMMARY:Weekly event
END:VEVENT
END:VCALENDAR
"""


class CalendarHelperTest(unittest.TestCase):
    def setUp(self):
        self.now = datetime.datetime(
            2026, 12, 30, 12, 0,
            tzinfo=datetime.timezone.utc,
        )

    def test_upcoming_events_filter_and_sort(self):
        events = cal.parse_upcoming_events(
            SAMPLE_ICS,
            max_results=10,
            now=self.now,
        )
        self.assertEqual(
            events,
            [
                ('Dentist', '2026-12-30T14:00:00+00:00'),
                ('All day event', '2026-12-31'),
                ('Weekly event', '2027-01-04T09:00:00+00:00'),
                ('Weekly event', '2027-01-11T09:00:00+00:00'),
            ],
        )

    def test_structured_event_records(self):
        records = cal.parse_upcoming_event_records(
            SAMPLE_ICS,
            max_results=10,
            now=self.now,
        )
        dentist = next(
            record for record in records
            if record['summary'] == 'Dentist'
        )
        self.assertEqual(
            dentist['start_utc'],
            '2026-12-30T14:00:00+00:00',
        )
        self.assertEqual(
            dentist['end_utc'],
            '2026-12-30T15:00:00+00:00',
        )
        self.assertFalse(dentist['all_day'])
        all_day = next(
            record for record in records
            if record['summary'] == 'All day event'
        )
        self.assertTrue(all_day['all_day'])
        self.assertEqual(all_day['start'], '2026-12-31')
        self.assertEqual(all_day['end'], '2027-01-01')

    def test_two_day_context_formatter(self):
        from datetime import timezone
        events = [
            ("Dentist", "2026-12-30T14:00:00+00:00"),
            ("New Year prep", "2026-12-31"),
            ("Next week", "2027-01-05T09:00:00+00:00"),
        ]
        text = cal.format_two_day_context(
            events,
            now=datetime.datetime(
                2026, 12, 30, 12, 0,
                tzinfo=timezone.utc,
            ),
            timezone_name="Europe/London",
        )
        self.assertEqual(
            text,
            "Today: 14:00 Dentist. Tomorrow: New Year prep (all day).",
        )

    def test_max_results_is_applied(self):
        events = cal.parse_upcoming_events(
            SAMPLE_ICS,
            max_results=2,
            now=self.now,
        )
        self.assertEqual(
            [summary for summary, _ in events],
            ['Dentist', 'All day event'],
        )

    def test_local_ics_file_from_environment(self):
        start = datetime.datetime.now(
            datetime.timezone.utc
        ) + datetime.timedelta(days=1)
        end = start + datetime.timedelta(hours=1)
        ics = (
            'BEGIN:VCALENDAR\n'
            'VERSION:2.0\n'
            'BEGIN:VEVENT\n'
            'UID:future\n'
            f'DTSTART:{start.strftime("%Y%m%dT%H%M%SZ")}\n'
            f'DTEND:{end.strftime("%Y%m%dT%H%M%SZ")}\n'
            'SUMMARY:Future event\n'
            'END:VEVENT\n'
            'END:VCALENDAR\n'
        ).encode('utf-8')
        with tempfile.TemporaryDirectory() as temp_dir:
            ics_path = Path(temp_dir) / 'calendar.ics'
            ics_path.write_bytes(ics)
            with mock.patch.dict(
                os.environ,
                {'K9_CALENDAR_ICS_URL': str(ics_path)},
                clear=False,
            ):
                events = cal.get_upcoming_events(max_results=1)
        self.assertEqual(events[0][0], 'Future event')

    def test_missing_url_reports_config_path(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop('K9_CALENDAR_ICS_URL', None)
            with mock.patch.object(Path, 'home', return_value=Path(
                '/nonexistent-k9-home'
            )):
                with mock.patch.object(Path, 'is_file', return_value=False):
                    with self.assertRaisesRegex(
                        RuntimeError,
                        'No calendar ICS URL configured',
                    ):
                        cal._ics_url()


if __name__ == '__main__':
    unittest.main()
