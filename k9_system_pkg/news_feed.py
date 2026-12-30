"""Pure RSS/Atom/arXiv parsing helpers for the K9 news briefing."""

from __future__ import annotations

import datetime
import email.utils
import html
import re
import urllib.parse
import xml.etree.ElementTree as ET
from typing import Any, Dict, Iterable, List, Optional


def normalize_arxiv_categories(categories: Iterable[str]) -> List[str]:
    """Normalise arXiv category names, including common typo cs.R0."""
    normalized: List[str] = []
    for raw in categories:
        value = str(raw).strip()
        if not value:
            continue
        lower = value.lower()
        if lower.startswith('cs.'):
            suffix = value[3:].upper().replace('R0', 'RO')
            value = 'cs.' + suffix
        elif lower.startswith('astro-ph.'):
            value = 'astro-ph.' + value[9:].upper()
        elif lower == 'quant-ph':
            value = 'quant-ph'
        if value not in normalized:
            normalized.append(value)
    return normalized


def build_arxiv_query_url(
    categories: Iterable[str],
    max_results: int = 25,
) -> str:
    normalized = normalize_arxiv_categories(categories)
    search_query = ' OR '.join(
        f'cat:{category}' for category in normalized
    )
    params = urllib.parse.urlencode({
        'search_query': search_query,
        'sortBy': 'submittedDate',
        'sortOrder': 'descending',
        'max_results': max(1, int(max_results)),
    })
    return f'https://export.arxiv.org/api/query?{params}'


def _local_tag(tag: str) -> str:
    return str(tag).rsplit('}', 1)[-1].lower()


def _child_text(element: ET.Element, names: Iterable[str]) -> str:
    wanted = {name.lower() for name in names}
    for child in list(element):
        if _local_tag(child.tag) in wanted:
            text = ''.join(child.itertext()).strip()
            if text:
                return text
    return ''


def _link(element: ET.Element) -> str:
    fallback = ''
    for child in list(element):
        if _local_tag(child.tag) != 'link':
            continue
        href = str(child.attrib.get('href', '')).strip()
        rel = str(child.attrib.get('rel', 'alternate')).strip().lower()
        text = (child.text or '').strip()
        value = href or text
        if not value:
            continue
        if rel in ('', 'alternate'):
            return value
        if not fallback:
            fallback = value
    if fallback:
        return fallback
    identifier = _child_text(element, ('id', 'guid'))
    if identifier.startswith(('http://', 'https://')):
        return identifier
    return ''


def _clean_text(value: str) -> str:
    text = re.sub(r'<[^>]+>', ' ', str(value or ''))
    text = html.unescape(text)
    return ' '.join(text.split())


def _parse_date(value: str) -> Optional[datetime.datetime]:
    text = str(value or '').strip()
    if not text:
        return None
    try:
        parsed = email.utils.parsedate_to_datetime(text)
    except (TypeError, ValueError, OverflowError):
        parsed = None
    if parsed is not None:
        if parsed.tzinfo is None:
            parsed = parsed.replace(tzinfo=datetime.timezone.utc)
        return parsed.astimezone(datetime.timezone.utc)
    try:
        parsed = datetime.datetime.fromisoformat(
            text[:-1] + '+00:00' if text.endswith('Z') else text
        )
    except ValueError:
        return None
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=datetime.timezone.utc)
    return parsed.astimezone(datetime.timezone.utc)


def parse_feed(
    xml_data: bytes,
    source: str,
    kind: str = 'news',
    max_items: int = 10,
    summary_limit: int = 320,
) -> List[Dict[str, Any]]:
    """Parse RSS 1.0/2.0 or Atom XML into news items sorted newest first."""
    try:
        root = ET.fromstring(xml_data)
    except ET.ParseError as exc:
        raise ValueError(f'Invalid feed XML: {exc}') from exc

    raw_items: List[Dict[str, Any]] = []
    seen = set()
    for element in root.iter():
        if _local_tag(element.tag) not in ('item', 'entry'):
            continue
        title = _clean_text(
            _child_text(element, ('title',))
        )
        if not title:
            continue
        link = _link(element)
        date_value = _child_text(element, (
            'pubDate',
            'date',
            'published',
            'updated',
            'issued',
        ))
        published = _parse_date(date_value)
        summary = _clean_text(_child_text(element, (
            'description',
            'summary',
            'content',
        )))[:summary_limit]
        categories = []
        for child in list(element):
            if _local_tag(child.tag) != 'category':
                continue
            category = (
                child.attrib.get('term')
                or (child.text or '')
            ).strip()
            if category and category not in categories:
                categories.append(category)
        key = (title.lower(), link)
        if key in seen:
            continue
        seen.add(key)
        raw_items.append({
            'source': str(source),
            'kind': str(kind),
            'title': title[:240],
            'link': link,
            'summary': summary,
            'published': (
                published.isoformat(timespec='seconds')
                if published is not None else ''
            ),
            'categories': categories,
            '_dt': published or datetime.datetime.min.replace(
                tzinfo=datetime.timezone.utc
            ),
        })

    raw_items.sort(key=lambda item: item['_dt'], reverse=True)
    result = []
    for item in raw_items[:max(1, int(max_items))]:
        item = dict(item)
        item.pop('_dt', None)
        result.append(item)
    return result
