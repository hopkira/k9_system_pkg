"""Read-only Google Calendar access through a private ICS feed URL."""

import datetime
import os
from pathlib import Path
from zoneinfo import ZoneInfo

from ament_index_python.packages import get_package_share_directory


LOOKAHEAD_DAYS = 365


def _ics_url():
    env_url = os.environ.get('K9_CALENDAR_ICS_URL', '').strip()
    if env_url:
        return env_url

    candidates = [
        Path.home() / '.config' / 'k9' / 'calendar_ics_url',
        Path.home() / 'k9_data' / 'calendar_ics_url',
    ]
    try:
        pkg_share = get_package_share_directory('k9_system_pkg')
        candidates.append(
            Path(pkg_share) / 'assets' / 'calendar_ics_url'
        )
    except Exception:
        pass
    candidates.append(
        Path(__file__).resolve().parents[1] / 'assets' / 'calendar_ics_url'
    )

    for path in candidates:
        if not path.is_file():
            continue
        try:
            for line in path.read_text(encoding='utf-8').splitlines():
                line = line.strip()
                if line and not line.startswith('#'):
                    return line
        except OSError as exc:
            raise RuntimeError(
                f'Could not read calendar URL file {path}: {exc}'
            ) from exc

    raise RuntimeError(
        'No calendar ICS URL configured. Set K9_CALENDAR_ICS_URL or '
        'save the secret URL in ~/.config/k9/calendar_ics_url.'
    )


def _fetch_ics(url):
    if url.startswith('webcal://'):
        url = 'https://' + url[len('webcal://'):]

    if url.startswith(('http://', 'https://')):
        try:
            import requests
        except Exception as exc:
            raise RuntimeError(
                f'Calendar requests package unavailable: {exc}'
            ) from exc
        try:
            response = requests.get(
                url,
                timeout=15,
                headers={'User-Agent': 'K9-Calendar/1.0'},
            )
        except requests.RequestException as exc:
            status = getattr(
                getattr(exc, 'response', None),
                'status_code',
                None,
            )
            detail = f'HTTP {status}' if status else exc.__class__.__name__
            raise RuntimeError(
                f'Failed to fetch calendar ICS: {detail}'
            ) from exc
        if response.status_code != 200:
            raise RuntimeError(
                'Failed to fetch calendar ICS: '
                f'HTTP {response.status_code}'
            )
        return response.content

    local_path = Path(url).expanduser()
    if local_path.is_file():
        return local_path.read_bytes()

    raise RuntimeError(
        'Calendar ICS URL must start with http:// or https://, '
        'or point to a local file.'
    )


def _event_times(component, local_tz):
    dtstart = component.get('DTSTART')
    if dtstart is None:
        return None
    start = dtstart.dt
    is_date = (
        isinstance(start, datetime.date)
        and not isinstance(start, datetime.datetime)
    )
    if is_date:
        start_dt = datetime.datetime.combine(
            start,
            datetime.time.min,
            tzinfo=local_tz,
        )
        start_text = start.isoformat()
    else:
        start_dt = start
        if start_dt.tzinfo is None:
            start_dt = start_dt.replace(tzinfo=local_tz)
        start_text = start_dt.isoformat()

    dtend = component.get('DTEND')
    if dtend is not None:
        end = dtend.dt
        if (
            isinstance(end, datetime.date)
            and not isinstance(end, datetime.datetime)
        ):
            end_dt = datetime.datetime.combine(
                end,
                datetime.time.min,
                tzinfo=local_tz,
            )
        else:
            end_dt = end
            if end_dt.tzinfo is None:
                end_dt = end_dt.replace(tzinfo=local_tz)
    else:
        duration = component.get('DURATION')
        if duration is not None:
            end_dt = start_dt + duration.dt
        elif is_date:
            end_dt = start_dt + datetime.timedelta(days=1)
        else:
            end_dt = start_dt

    if is_date:
        end_text = end_dt.date().isoformat()
    else:
        end_text = end_dt.isoformat()

    return (
        start_dt.astimezone(datetime.timezone.utc),
        end_dt.astimezone(datetime.timezone.utc),
        start_text,
        end_text,
        is_date,
    )


def parse_upcoming_event_records(
    ics_bytes,
    max_results=100,
    now=None,
    timezone_name='Europe/London',
):
    """Return upcoming structured event records from ICS data."""
    try:
        from icalendar import Calendar
        import recurring_ical_events
    except Exception as exc:
        raise RuntimeError(
            'Calendar ICS Python packages unavailable: '
            f'{exc}'
        ) from exc

    try:
        calendar = Calendar.from_ical(ics_bytes)
    except Exception as exc:
        raise RuntimeError(f'Invalid calendar ICS data: {exc}') from exc

    local_tz = ZoneInfo(timezone_name)
    if now is None:
        now = datetime.datetime.now(datetime.timezone.utc)
    elif now.tzinfo is None:
        now = now.replace(tzinfo=local_tz)
    now_utc = now.astimezone(datetime.timezone.utc)

    window_start = now_utc - datetime.timedelta(days=1)
    window_end = now_utc + datetime.timedelta(days=LOOKAHEAD_DAYS)
    try:
        occurrences = recurring_ical_events.of(calendar).between(
            window_start,
            window_end,
        )
    except Exception as exc:
        raise RuntimeError(
            f'Could not expand calendar events: {exc}'
        ) from exc

    records = []
    seen = set()
    for component in occurrences:
        if component.name != 'VEVENT':
            continue
        if str(component.get('STATUS', '')).upper() == 'CANCELLED':
            continue
        times = _event_times(component, local_tz)
        if times is None:
            continue
        start_utc, end_utc, start_text, end_text, is_date = times
        if end_utc <= now_utc:
            continue
        summary = str(component.get('SUMMARY') or 'Untitled event')
        key = (summary, start_utc)
        if key in seen:
            continue
        seen.add(key)
        records.append({
            'summary': summary,
            'start': start_text,
            'end': end_text,
            'start_utc': start_utc.isoformat(),
            'end_utc': end_utc.isoformat(),
            'all_day': bool(is_date),
        })

    records.sort(
        key=lambda item: (item['start_utc'], item['summary'])
    )
    return records[:max(1, int(max_results))]


def parse_upcoming_events(
    ics_bytes,
    max_results=5,
    now=None,
    timezone_name='Europe/London',
):
    """Return upcoming (summary, start_iso) events from ICS data."""
    records = parse_upcoming_event_records(
        ics_bytes,
        max_results=max_results,
        now=now,
        timezone_name=timezone_name,
    )
    return [(record['summary'], record['start']) for record in records]

def get_upcoming_events(max_results=5, timezone_name='Europe/London'):
    url = _ics_url()
    ics_bytes = _fetch_ics(url)
    return parse_upcoming_events(
        ics_bytes,
        max_results=max_results,
        timezone_name=timezone_name,
    )


def get_upcoming_event_records(
    max_results=100,
    timezone_name='Europe/London',
):
    url = _ics_url()
    ics_bytes = _fetch_ics(url)
    return parse_upcoming_event_records(
        ics_bytes,
        max_results=max_results,
        timezone_name=timezone_name,
    )


def _event_start_local(start_text, local_tz):
    text = str(start_text).strip()
    if len(text) == 10:
        try:
            parsed = datetime.datetime.strptime(text, '%Y-%m-%d')
        except ValueError:
            return None
        return parsed.replace(tzinfo=local_tz), True
    if text.endswith('Z'):
        text = text[:-1] + '+00:00'
    try:
        parsed = datetime.datetime.fromisoformat(text)
    except ValueError:
        return None
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=local_tz)
    return parsed.astimezone(local_tz), False


def format_two_day_context(
    events,
    now=None,
    timezone_name='Europe/London',
):
    """Format today's and tomorrow's events for LLM context."""
    local_tz = ZoneInfo(timezone_name)
    if now is None:
        now = datetime.datetime.now(datetime.timezone.utc)
    elif now.tzinfo is None:
        now = now.replace(tzinfo=local_tz)
    local_now = now.astimezone(local_tz)
    today = local_now.date()
    tomorrow = today + datetime.timedelta(days=1)
    buckets = {today: [], tomorrow: []}

    for summary, start_text in events:
        parsed = _event_start_local(start_text, local_tz)
        if parsed is None:
            continue
        start_dt, is_date = parsed
        day = start_dt.date()
        if day not in buckets:
            continue
        label = 'all day' if is_date else start_dt.strftime('%H:%M')
        buckets[day].append((
            start_dt,
            f'{label} {summary}' if not is_date
            else f'{summary} (all day)',
        ))

    parts = []
    for day, label in ((today, 'Today'), (tomorrow, 'Tomorrow')):
        items = sorted(
            buckets[day],
            key=lambda item: (item[0], item[1]),
        )
        if not items:
            parts.append(f'{label}: no events')
        else:
            parts.append(
                f'{label}: ' + '; '.join(text for _, text in items)
            )
    return '. '.join(parts) + '.'
