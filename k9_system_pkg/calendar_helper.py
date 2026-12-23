import datetime
import os
import os.path
import pickle
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

SCOPES = ['https://www.googleapis.com/auth/calendar.readonly']


def _token_candidates():
    candidates = []
    env_path = os.environ.get('K9_CALENDAR_TOKEN', '').strip()
    if env_path:
        candidates.append(Path(env_path).expanduser())
    try:
        pkg_share = get_package_share_directory('k9_system_pkg')
        candidates.append(
            Path(pkg_share) / 'assets' / 'token.pickle'
        )
    except Exception:
        pass
    # Source-tree fallback for development machines.
    candidates.append(
        Path(__file__).resolve().parents[1] / 'assets' / 'token.pickle'
    )
    return candidates


def get_calendar_service():
    """Create an authenticated Google Calendar service.

    Google client imports are lazy so the node can start and report an error
    through its services when credentials or packages are absent.
    """
    try:
        from google.auth.transport.requests import Request
        from googleapiclient.discovery import build
    except Exception as exc:
        raise RuntimeError(
            f'Google Calendar Python packages unavailable: {exc}'
        ) from exc

    token_file = next(
        (path for path in _token_candidates() if path.exists()),
        None,
    )
    if token_file is None:
        raise RuntimeError(
            'No calendar token found. Set K9_CALENDAR_TOKEN or install '
            'assets/token.pickle.'
        )

    with token_file.open('rb') as token:
        creds = pickle.load(token)

    if not creds or not creds.valid:
        if creds and creds.expired and creds.refresh_token:
            creds.refresh(Request())
            try:
                with token_file.open('wb') as token:
                    pickle.dump(creds, token)
            except OSError:
                pass
        else:
            raise RuntimeError(
                'No valid calendar credentials. Run the setup script.'
            )

    return build('calendar', 'v3', credentials=creds)


def get_upcoming_events(max_results=5):
    service = get_calendar_service()
    now = datetime.datetime.now(datetime.timezone.utc).isoformat()
    events_result = service.events().list(
        calendarId='primary',
        timeMin=now,
        maxResults=max_results,
        singleEvents=True,
        orderBy='startTime',
    ).execute()

    events = events_result.get('items', [])
    return [
        (
            e.get('summary', 'Untitled event'),
            e['start'].get('dateTime', e['start'].get('date')),
        )
        for e in events
        if 'start' in e
    ]
