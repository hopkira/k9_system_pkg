#!/usr/bin/env python3
"""Pure helpers for live conversation context and deterministic answers.

No ROS imports live here so the functions can be tested off-robot.
"""

from __future__ import annotations

from collections import OrderedDict, deque
from dataclasses import dataclass
from datetime import date, datetime, timedelta, timezone
import math
import re
from typing import Any, Deque, Dict, Iterable, List, Optional, Sequence
from zoneinfo import ZoneInfo


DEFAULT_TIMEZONE = "Europe/London"

_TIMEZONE_ALIASES = {
    "yarm": "Europe/London",
    "home": "Europe/London",
    "london": "Europe/London",
    "uk": "Europe/London",
    "united kingdom": "Europe/London",
    "england": "Europe/London",
    "great britain": "Europe/London",
    "new york": "America/New_York",
    "new york city": "America/New_York",
    "los angeles": "America/Los_Angeles",
    "san francisco": "America/Los_Angeles",
    "chicago": "America/Chicago",
    "toronto": "America/Toronto",
    "paris": "Europe/Paris",
    "berlin": "Europe/Berlin",
    "madrid": "Europe/Madrid",
    "rome": "Europe/Rome",
    "moscow": "Europe/Moscow",
    "tokyo": "Asia/Tokyo",
    "beijing": "Asia/Shanghai",
    "shanghai": "Asia/Shanghai",
    "hong kong": "Asia/Hong_Kong",
    "singapore": "Asia/Singapore",
    "dubai": "Asia/Dubai",
    "india": "Asia/Kolkata",
    "delhi": "Asia/Kolkata",
    "kolkata": "Asia/Kolkata",
    "sydney": "Australia/Sydney",
    "auckland": "Pacific/Auckland",
    "utc": "UTC",
    "gmt": "UTC",
}

_NUMBER_WORDS = {
    "zero": 0,
    "one": 1,
    "two": 2,
    "three": 3,
    "four": 4,
    "five": 5,
    "six": 6,
    "seven": 7,
    "eight": 8,
    "nine": 9,
    "ten": 10,
    "eleven": 11,
    "twelve": 12,
    "thirteen": 13,
    "fourteen": 14,
    "fifteen": 15,
    "sixteen": 16,
    "seventeen": 17,
    "eighteen": 18,
    "nineteen": 19,
    "twenty": 20,
    "thirty": 30,
    "forty": 40,
    "fifty": 50,
    "sixty": 60,
    "seventy": 70,
    "eighty": 80,
    "ninety": 90,
    "hundred": 100,
    "a": 1,
    "an": 1,
}


def clean_query(text: str) -> str:
    """Normalise a spoken question for deterministic pattern matching."""
    value = text.lower()
    value = value.replace("’", "'").replace("‘", "'")
    value = value.replace("“", '"').replace("”", '"')
    value = re.sub(
        r"^(?:(?:hey|hi|hello|ok|okay)\s+)?k9\b[\s,]*",
        "",
        value,
    )
    value = re.sub(r"^(?:please\s+)", "", value)
    value = re.sub(r"[\s?!.,]+", " ", value).strip()
    value = re.sub(r"(?:\s+please|\s+now)$", "", value)
    value = value.strip(" \t\r\n?!.,")
    value = re.sub(r"\s+", " ", value)
    return value


def format_spoken_time(local_dt: datetime) -> str:
    hour = local_dt.hour % 12 or 12
    suffix = "a.m." if local_dt.hour < 12 else "p.m."
    if local_dt.minute == 0:
        return f"{hour} {suffix}"
    return f"{hour}:{local_dt.minute:02d} {suffix}"


def format_spoken_date(local_dt: datetime) -> str:
    return f"{local_dt.strftime('%A')}, {local_dt.day} {local_dt.strftime('%B %Y')}"


def _parse_number(token: str) -> Optional[float]:
    token = token.strip().lower().replace(",", "")
    if not token:
        return None
    try:
        return float(token)
    except ValueError:
        pass

    parts = re.split(r"[\s-]+", token)
    if not parts or any(part not in _NUMBER_WORDS for part in parts):
        return None

    total = 0
    current = 0
    for part in parts:
        value = _NUMBER_WORDS[part]
        if value == 100:
            current = max(current, 1) * 100
        else:
            current += value
    total += current
    return float(total)


def _format_number(value: float) -> str:
    if abs(value - round(value)) < 1e-9:
        return str(int(round(value)))
    rounded = round(value, 4)
    return f"{rounded:.4f}".rstrip("0").rstrip(".")


def _period_of_day(hour: int) -> str:
    if 5 <= hour < 12:
        return "morning"
    if 12 <= hour < 18:
        return "afternoon"
    if 18 <= hour < 22:
        return "evening"
    return "night"


def _resolve_timezone(place: Optional[str]) -> Optional[str]:
    if not place:
        return DEFAULT_TIMEZONE
    cleaned = clean_query(place)
    if cleaned in _TIMEZONE_ALIASES:
        return _TIMEZONE_ALIASES[cleaned]
    return None


def _next_christmas(today: date) -> date:
    target = date(today.year, 12, 25)
    if target < today:
        target = date(today.year + 1, 12, 25)
    return target


def _next_new_year(today: date) -> date:
    target = date(today.year, 1, 1)
    if target < today:
        target = date(today.year + 1, 1, 1)
    return target


def deterministic_time_answer(
    text: str,
    now: datetime,
    timezone_name: str = DEFAULT_TIMEZONE,
) -> Optional[str]:
    """Answer common clock/date questions without invoking an LLM."""
    query = clean_query(text)
    if not query:
        return None
    query = re.sub(
        r"^(?:can|could|would|will)\s+you\s+(?:please\s+)?",
        "",
        query,
    )

    local_tz = ZoneInfo(timezone_name)
    local_now = now.astimezone(local_tz)

    # Time in an explicit city/timezone.
    time_match = re.fullmatch(
        r"(?:what(?: is|'s)?|tell me|give me) "
        r"(?:the )?(?:current )?time(?: is it)?"
        r"(?: in (?P<place>[a-z ]+))?",
        query,
    )
    if time_match is None:
        time_match = re.fullmatch(
            r"what time is it(?: in (?P<place>[a-z ]+))?",
            query,
        )
    if time_match is not None:
        place = time_match.group("place")
        resolved = _resolve_timezone(place)
        if resolved is None:
            return f"I cannot determine the time zone for {place}."
        target_tz = ZoneInfo(resolved)
        target_now = now.astimezone(target_tz)
        if place:
            return (
                f"It is {format_spoken_time(target_now)} in "
                f"{place.strip().title()}."
            )
        return (
            f"It is {format_spoken_time(local_now)} on "
            f"{format_spoken_date(local_now)}."
        )

    if query in {
        "what is the time",
        "what's the time",
        "current time",
        "time please",
    }:
        return (
            f"It is {format_spoken_time(local_now)} on "
            f"{format_spoken_date(local_now)}."
        )

    if re.fullmatch(
        r"is it (?:morning|afternoon|evening|night)(?: or (?:morning|afternoon|evening|night))?",
        query,
    ):
        period = _period_of_day(local_now.hour)
        if " or " in query:
            return f"It is {period}."
        return f"Negative. It is {period}." if period not in query else "Affirmative."

    # Relative dates.
    if re.fullmatch(
        r"(?:what(?: is|'s)? (?:the )?(?:date|day)(?: tomorrow| "
        r"for tomorrow)|what(?: is|'s)? tomorrow'?s (?:date|day)|"
        r"what date is tomorrow|what day is(?: it)? tomorrow)",
        query,
    ):
        tomorrow = local_now + timedelta(days=1)
        return f"Tomorrow is {format_spoken_date(tomorrow)}."

    if re.fullmatch(
        r"(?:what(?: was| is)? (?:the )?(?:date|day)(?: yesterday| "
        r"for yesterday)|what(?: was| is)? yesterday'?s (?:date|day)|"
        r"what date was yesterday|what day was(?: it)? yesterday)",
        query,
    ):
        yesterday = local_now - timedelta(days=1)
        return f"Yesterday was {format_spoken_date(yesterday)}."

    # Days until Christmas / New Year.
    countdown_match = re.fullmatch(
        r"how many days (?:is it )?(?:until|to) "
        r"(?P<event>christmas(?: day)?|new year'?s? day|new year)",
        query,
    )
    if countdown_match is not None:
        event = countdown_match.group("event")
        today = local_now.date()
        is_christmas = event.startswith("christmas")
        target = _next_christmas(today) if is_christmas else _next_new_year(today)
        label = "Christmas" if is_christmas else "New Year's Day"
        days = (target - today).days
        if days == 0:
            return f"Today is {label}."
        if days == 1:
            return f"{label} is tomorrow."
        return f"There are {days} days until {label}."

    if re.fullmatch(r"what month (?:is it|are we in)", query):
        return f"It is {local_now.strftime('%B')}."

    if re.fullmatch(r"what year (?:is it|are we in)", query):
        return f"It is {local_now.year}."

    if re.fullmatch(
        r"(?:(?:what(?: is|'s)? (?:the )?|tell me (?:the )?)(?:date|day)(?: today)?|"
        r"what(?: is|'s)? today'?s date|"
        r"what date is it(?: today)?|"
        r"what day is it(?: today)?|"
        r"what day of the week is it(?: today)?|"
        r"what(?: is|'s)? today)",
        query,
    ):
        return f"Today is {format_spoken_date(local_now)}."

    return None


def deterministic_math_answer(text: str) -> Optional[str]:
    """Answer small arithmetic/conversion questions without an LLM."""
    query = clean_query(text)
    if not query:
        return None

    num = r"(-?\d+(?:\.\d+)?|[a-z]+(?:[- ][a-z]+)*)"
    expression = re.fullmatch(
        rf"(?:(?:what is|what's|calculate|compute|how much is)\s+)?"
        rf"{num}\s*(?P<op>plus|minus|times|multiplied by|divided by|over|[+\-*/])\s*{num}",
        query,
    )
    if expression is not None:
        left = _parse_number(expression.group(1))
        right = _parse_number(expression.group(3))
        op = expression.group("op")
        if left is not None and right is not None:
            if op in {"plus", "+"}:
                result = left + right
            elif op in {"minus", "-"}:
                result = left - right
            elif op in {"times", "multiplied by", "*"}:
                result = left * right
            elif op in {"divided by", "over", "/"}:
                if right == 0:
                    return "I cannot divide by zero."
                result = left / right
            else:
                result = None
            if result is not None:
                return f"That is {_format_number(result)}."

    percent = re.fullmatch(
        rf"(?:(?:what is|what's|calculate)\s+)?"
        rf"{num}\s*(?:percent|%)\s*of\s*{num}",
        query,
    )
    if percent is not None:
        value = _parse_number(percent.group(1))
        total = _parse_number(percent.group(2))
        if value is not None and total is not None:
            return f"That is {_format_number(value * total / 100.0)}."

    miles_to_km = re.fullmatch(
        rf"how many (?:kilometres|kilometers|km) (?:is|are) {num} miles?",
        query,
    )
    if miles_to_km is not None:
        miles = _parse_number(miles_to_km.group(1))
        if miles is not None:
            return f"{_format_number(miles * 1.609344)} kilometres."

    km_to_miles = re.fullmatch(
        rf"how many miles (?:is|are) {num} (?:kilometres|kilometers|km)",
        query,
    )
    if km_to_miles is not None:
        km = _parse_number(km_to_miles.group(1))
        if km is not None:
            return f"{_format_number(km * 0.621371192)} miles."

    letter_count = re.fullmatch(
        r"how many ([a-z])'?s?(?: are| is)?(?: there)? in ([a-z]+)",
        query,
    )
    if letter_count is not None:
        letter = letter_count.group(1)
        word = letter_count.group(2)
        count = word.count(letter)
        if count == 1:
            return f"There is 1 {letter} in {word}."
        return f"There are {count} {letter}'s in {word}."

    return None


def deterministic_timer_request(text: str) -> Optional[Dict[str, object]]:
    """Parse simple timer/reminder creation requests."""
    query = clean_query(text)
    if not query:
        return None
    number = r"(-?\d+(?:\.\d+)?|[a-z]+(?:[- ][a-z]+)*)"
    match = re.fullmatch(
        rf"(?:remind me|set (?:a|an)? ?timer|timer)"
        rf"(?: for| in)?\s*{number}\s*"
        r"(?P<unit>seconds?|secs?|minutes?|mins?|hours?|hrs?)"
        r"(?:\s+(?:to|about|for)\s+(?P<note>.+))?",
        query,
    )
    if match is None:
        return None
    amount = _parse_number(match.group(1))
    if amount is None or amount <= 0:
        return None
    unit = match.group("unit")
    if unit.startswith(("hour", "hr")):
        seconds = amount * 3600.0
    elif unit.startswith(("minute", "min")):
        seconds = amount * 60.0
    else:
        seconds = amount
    note = (match.group("note") or "").strip()
    return {
        "kind": "timer",
        "seconds": seconds,
        "note": note,
    }


def format_duration(seconds: float) -> str:
    if seconds % 3600 == 0:
        hours = int(seconds // 3600)
        return f"{hours} hour{'s' if hours != 1 else ''}"
    if seconds % 60 == 0:
        minutes = int(seconds // 60)
        return f"{minutes} minute{'s' if minutes != 1 else ''}"
    rounded = int(round(seconds))
    return f"{rounded} second{'s' if rounded != 1 else ''}"


def is_repeat_request(text: str) -> bool:
    query = clean_query(text)
    return query in {
        "what did you just say",
        "what did you say",
        "what was that",
        "can you repeat that",
        "could you repeat that",
        "repeat that",
        "say that again",
    }


def _news_item_line(item: Dict[str, Any]) -> str:
    source = str(item.get("source", "News"))
    title = _shorten_text(item.get("title", ""), 120)
    return f"{source}: {title}"


def format_news_context(
    news: Optional[Dict[str, Any]],
) -> str:
    if not isinstance(news, dict):
        return "not available yet"
    items = list(news.get("items") or [])
    if not items:
        if news.get("errors"):
            return "unavailable (sources could not be fetched)"
        return "no items available"
    parts = []
    for source in ("BBC Science", "Nature", "arXiv"):
        item = next(
            (
                candidate for candidate in items
                if str(candidate.get("source", "")) == source
            ),
            None,
        )
        if item is not None:
            parts.append(_news_item_line(item))
    if not parts:
        parts = [
            _news_item_line(item) for item in items[:3]
        ]
    return "; ".join(parts)


def format_news_answer(
    news: Optional[Dict[str, Any]],
    aspect: str = "general",
) -> str:
    if not isinstance(news, dict):
        return "I do not have a news briefing yet."
    items = list(news.get("items") or [])
    if not items or not bool(news.get("available", True)):
        if news.get("errors"):
            return "I cannot check the news at present."
        return "I do not have any news items to report at present."

    if aspect == "papers":
        selected = [
            item for item in items
            if str(item.get("kind", "")) == "paper"
        ]
        if not selected:
            return "I do not have any new papers to report at present."
        titles = "; ".join(
            _shorten_text(item.get("title", ""), 120)
            for item in selected[:2]
        )
        return f"Latest arXiv papers: {titles}."

    if aspect == "science":
        selected = []
        for source in ("BBC Science", "Nature"):
            item = next(
                (
                    candidate for candidate in items
                    if str(candidate.get("source", "")) == source
                    and str(candidate.get("kind", "")) != "paper"
                ),
                None,
            )
            if item is not None:
                selected.append(item)
        if not selected:
            selected = [
                item for item in items
                if str(item.get("kind", "")) != "paper"
            ][:2]
        return "Science news: " + " ".join(
            f"{_news_item_line(item)}." for item in selected
        )

    selected = []
    for source in ("BBC Science", "Nature", "arXiv"):
        item = next(
            (
                candidate for candidate in items
                if str(candidate.get("source", "")) == source
            ),
            None,
        )
        if item is not None:
            selected.append(item)
    if not selected:
        selected = items[:3]
    return "Latest briefing: " + " ".join(
        f"{_news_item_line(item)}." for item in selected
    )


def format_internet_answer(
    available: Optional[bool],
) -> str:
    if available is None:
        return "I do not have current internet status information."
    if available:
        return "Affirmative. I am connected to the internet."
    return "Negative. I am not connected to the internet."


def _news_aspect(query: str) -> Optional[str]:
    paper_patterns = [
        r"(?:any |what(?:'s| is)? )?new (?:arxiv )?"
        r"(?:papers?|research)(?: today| this week)?",
        r"what(?:'s| is)? new on arxiv",
        r"(?:what are the )?latest (?:arxiv )?(?:papers?|research)"
        r"(?: today| this week)?",
        r"any (?:new )?(?:scientific )?papers?(?: today| this week)?",
        r"what papers (?:are out|came out)(?: today| this week)?",
        r"(?:is there|are there|do you have|have you got) "
        r"(?:any )?new (?:arxiv )?(?:papers?|research)"
        r"(?: today| this week)?",
        r"(?:is there|do you have) anything new on arxiv",
    ]
    if any(re.fullmatch(pattern, query) for pattern in paper_patterns):
        return "papers"

    science_patterns = [
        r"(?:any |what(?:'s| is) (?:the )?)?science news(?: today)?",
        r"(?:any |latest )?(?:science|scientific|discovery) news"
        r"(?: today)?",
        r"(?:is there|are there|do you have|have you got) "
        r"(?:any )?(?:science|scientific|discovery) news(?: today)?",
        r"what(?:'s| is)? (?:the )?(?:latest )?(?:science|scientific|"
        r"discovery) news(?: today)?",
        r"what(?:'s| is)? new in science(?: today)?",
        r"anything new in science(?: today)?",
        r"(?:is there|do you have) anything new in science(?: today)?",
    ]
    if any(re.fullmatch(pattern, query) for pattern in science_patterns):
        return "science"

    general_patterns = [
        r"what(?:'s| is) (?:in )?the news(?: today)?",
        r"what(?:'s| is)? (?:the )?news(?: today)?",
        r"(?:give me|tell me) (?:the )?news(?: today)?",
        r"(?:any|latest) news(?: today)?",
        r"(?:is there|are there|do you have|have you got) "
        r"(?:any )?(?:the )?news(?: today)?",
    ]
    if any(re.fullmatch(pattern, query) for pattern in general_patterns):
        return "general"
    return None


def _health_aspect(query: str) -> Optional[str]:
    camera_patterns = [
        r"(?:are|is) (?:all )?(?:your|the) cameras?"
        r"(?: (?:working|functioning|ok|okay|online|healthy))?",
        r"do (?:all )?(?:your|the) cameras work",
        r"are (?:all )?(?:your|the) cameras working",
    ]
    if any(re.fullmatch(pattern, query) for pattern in camera_patterns):
        return "cameras"

    error_patterns = [
        r"(?:are there|do you have|have you had|what) (?:any )?"
        r"(?:system )?(?:warnings?|errors?|problems?|faults?)"
        r"(?: (?:or|and) (?:warnings?|errors?))?"
        r"(?: (?:since|after) startup)?",
        r"(?:any )?(?:warnings?|errors?|problems?|faults?)"
        r"(?: (?:since|after) startup)?",
        r"what(?:'s| is) wrong(?: with the system)?",
    ]
    if any(re.fullmatch(pattern, query) for pattern in error_patterns):
        return "errors"

    general_patterns = [
        r"(?:what(?: is|'s)? )?(?:your |the )?system health"
        r"(?: status)?",
        r"what(?: is|'s)? your (?:health|status)",
        r"how healthy are you",
        r"are you (?:healthy|working properly|functioning properly)",
        r"is everything (?:ok|okay|working|working properly|"
        r"functioning|healthy)",
    ]
    if any(re.fullmatch(pattern, query) for pattern in general_patterns):
        return "general"
    return None


def deterministic_local_query(text: str) -> Optional[Dict[str, object]]:
    """Recognise questions that need a live local service or telemetry."""
    query = clean_query(text)
    if not query:
        return None

    if re.fullmatch(
        r"(?:what are you doing(?: right)?|"
        r"what(?:'s| is) your current activity)",
        query,
    ):
        return {"kind": "activity"}

    if re.fullmatch(
        r"(?:are you )?(?:connected to|on|using) the internet|"
        r"are you online|"
        r"do you have internet(?: access)?|"
        r"is the internet (?:available|working|connected)",
        query,
    ):
        return {"kind": "internet"}

    news_aspect = _news_aspect(query)
    if news_aspect is not None:
        return {"kind": "news", "aspect": news_aspect}

    health_aspect = _health_aspect(query)
    if health_aspect is not None:
        return {"kind": "health", "aspect": health_aspect}

    # Weather and forecast.  Accept both word orders and both "in" and
    # "at": "tomorrow in Coatham", "at Coatham tomorrow", etc.
    weather_patterns = [
        r"what(?: is|'s)? the weather(?: be)?(?: like)?",
        r"what will the weather(?: be)?(?: like)?",
        r"how is the weather",
        r"what(?: is|'s)? the forecast",
        r"will it (?:rain|snow)",
        r"is it (?:raining|snowing|sunny|going to rain)",
        r"what(?: is|'s)? the temperature(?: outside)?",
        r"how (?:warm|cold|hot) is it(?: outside)?",
    ]
    weather_query = re.sub(
        r"\b(?:for\s+)?(?:today|tomorrow|right now|now)\b",
        " ",
        query,
    )
    place = ""
    place_match = re.search(
        r"\b(?:in|at)\s+(?P<place>[a-z][a-z ]*?)"
        r"(?=\s+be like\b|$)",
        weather_query,
    )
    if place_match is not None:
        place = place_match.group("place").strip()
        weather_query = (
            weather_query[:place_match.start()]
            + " "
            + weather_query[place_match.end():]
        )
    weather_query = re.sub(r"\s+", " ", weather_query).strip()
    if any(
        re.fullmatch(pattern, weather_query)
        for pattern in weather_patterns
    ):
        base_request = {
            "kind": "weather",
            "day": (
                "tomorrow"
                if re.search(r"\btomorrow\b", query)
                else "today"
            ),
            "aspect": _weather_aspect(query),
            "query": query,
        }
        if place in {"", "yarm", "home"}:
            location = "home"
        elif place in {"london", "coatham"}:
            location = place
        else:
            base_request.update(
                {
                    "location": None,
                    "place": place.title(),
                }
            )
            return base_request
        base_request["location"] = location
        return base_request

    if re.fullmatch(
        r"(?:what(?: is|'s)? (?:on )?my calendar(?: today| for today)?|"
        r"what(?: is|'s)? my (?:schedule|agenda)(?: today| for today)?|"
        r"what appointments? do i have(?: today)?|"
        r"do i have (?:any )?(?:appointments?|meetings?)(?: today)?)",
        query,
    ):
        return {"kind": "calendar", "which": "today"}

    if re.fullmatch(
        r"(?:when is my next (?:appointment|meeting|event)|"
        r"what(?: is|'s)? my next (?:appointment|meeting|event))",
        query,
    ):
        return {"kind": "calendar", "which": "next"}

    if re.fullmatch(
        r"(?:what (?:garden|pond)(?: and pond)? tasks?"
        r"(?: can i do| should i do| are there)?(?: today)?|"
        r"what can i do in the garden(?: today)?|"
        r"what should i do in the garden(?: today)?|"
        r"any garden tasks(?: today)?|"
        r"garden tasks(?: today)?)",
        query,
    ):
        return {"kind": "garden"}

    if re.fullmatch(
        r"(?:what(?: is|'s)? (?:your )?battery(?: level| status| percentage)?|"
        r"how much battery (?:do you have|is left|have you got)|"
        r"battery(?: level| status)?|"
        r"are you charging|"
        r"what(?: is|'s)? your charge(?: level)?)",
        query,
    ):
        aspect = "charging" if "charging" in query or "charge" in query else "level"
        return {"kind": "battery", "aspect": aspect}

    return None


def _weather_aspect(query: str) -> str:
    if "snow" in query or "snowing" in query:
        return "snow"
    if "sunny" in query:
        return "sunny"
    if any(word in query for word in ("rain", "raining")):
        return "rain"
    if any(word in query for word in ("temperature", "warm", "cold", "hot")):
        return "temperature"
    return "general"


def format_weather_answer(
    request: Dict[str, object],
    response: Any,
    now: datetime,
    timezone_name: str = DEFAULT_TIMEZONE,
) -> str:
    """Turn a GetWeatherProfile response into a spoken answer."""
    place = request.get("place")
    if place:
        return f"I do not have a forecast for {place}."

    hours = list(getattr(response, "hours", []) or [])
    temps = list(getattr(response, "feels_like", []) or [])
    precip = list(getattr(response, "precip", []) or [])
    dates = list(getattr(response, "dates", []) or [])
    conditions = list(getattr(response, "conditions", []) or [])

    if not hours or len(hours) != len(temps) or len(hours) != len(precip):
        if request.get("day") == "tomorrow":
            return "I cannot check tomorrow's forecast at present."
        return "I cannot check the weather at present."

    local_tz = ZoneInfo(timezone_name)
    local_now = now.astimezone(local_tz)
    target_date = (
        local_now.date() + timedelta(days=1)
        if request.get("day") == "tomorrow"
        else local_now.date()
    ).isoformat()

    if len(dates) == len(hours):
        indices = [i for i, value in enumerate(dates) if value == target_date]
        if not indices:
            if request.get("day") == "tomorrow":
                return "I do not have a forecast for tomorrow."
            return "I do not have a forecast for today."
    else:
        # Backwards compatibility with older weather service responses.
        if request.get("day") == "tomorrow":
            return "I do not have a forecast for tomorrow."
        indices = list(range(len(hours)))

    selected_hours = [int(hours[i]) for i in indices]
    selected_temps = [float(temps[i]) for i in indices]
    selected_precip = [float(precip[i]) for i in indices]
    selected_conditions = (
        [str(conditions[i]) for i in indices]
        if len(conditions) == len(hours)
        else [""] * len(indices)
    )

    if request.get("aspect") in {"rain", "snow"}:
        if request.get("aspect") == "snow":
            snow = any("snow" in c.lower() for c in selected_conditions)
            if snow:
                return "Affirmative. Snow is forecast."
            return "Negative. Snow is not forecast."
        wet = any(amount > 0.05 for amount in selected_precip)
        if request.get("day") == "tomorrow":
            return (
                "Affirmative. Rain is forecast tomorrow."
                if wet
                else "Negative. Rain is not forecast tomorrow."
            )
        return (
            "Affirmative. Rain is forecast today."
            if wet
            else "Negative. Rain is not forecast today."
        )

    if request.get("aspect") == "sunny":
        sunny = any(
            word in c.lower()
            for c in selected_conditions
            for word in ("sun", "clear")
        )
        if sunny:
            return "Affirmative. Sunny spells are forecast."
        wet = any(amount > 0.05 for amount in selected_precip)
        return "Negative. Rain is forecast." if wet else "Negative. It is expected to be cloudy."

    if request.get("aspect") == "temperature":
        hour = local_now.hour if request.get("day") == "today" else 12
        closest = min(
            range(len(selected_hours)),
            key=lambda i: abs(selected_hours[i] - hour),
        )
        temp = round(selected_temps[closest])
        if request.get("day") == "tomorrow":
            return f"It will be about {temp} degrees Celsius tomorrow."
        return f"It is about {temp} degrees Celsius outside."

    low = round(min(selected_temps))
    high = round(max(selected_temps))
    temp_text = (
        f"{low} degrees Celsius"
        if low == high
        else f"between {low} and {high} degrees Celsius"
    )
    wet = any(amount > 0.05 for amount in selected_precip)
    rain_text = "with rain likely" if wet else "with no rain forecast"
    if request.get("day") == "tomorrow":
        return f"Tomorrow will be {temp_text}, {rain_text}."
    return f"Today will be {temp_text}, {rain_text}."


def format_garden_answer(summaries: Sequence[str]) -> str:
    cleaned = [str(item).strip().rstrip(".") for item in summaries if str(item).strip()]
    if not cleaned:
        return "I have no suitable garden tasks to report today."
    return "Suitable garden tasks: " + "; ".join(cleaned) + "."


def parse_explicit_memory(text: str) -> Optional[Dict[str, str]]:
    """Parse an explicit 'remember that...' request into predicate/value."""
    cleaned = str(text).strip()
    cleaned = re.sub(
        r"^(?:(?:hey|hi|hello|ok|okay)\s+)?k9\b[\s,]*",
        "",
        cleaned,
        flags=re.IGNORECASE,
    )
    cleaned = re.sub(r"^please\s+", "", cleaned, flags=re.IGNORECASE)
    cleaned = cleaned.strip(" \t\r\n?!.,")
    prefix_match = re.match(
        r"^(?:remember(?:\s+that)?|"
        r"(?:do\s+not|don't)\s+forget\s+that)\s+(.+)$",
        cleaned,
        flags=re.IGNORECASE,
    )
    if prefix_match is None:
        return None
    rest = prefix_match.group(1).strip()

    match = re.fullmatch(
        r"my (.+?) is (.+)",
        rest,
        flags=re.IGNORECASE,
    )
    if match is not None:
        return {
            "predicate": match.group(1).strip().lower(),
            "value": match.group(2).strip(" .!?"),
        }
    match = re.fullmatch(
        r"i (like|love|prefer) (.+)",
        rest,
        flags=re.IGNORECASE,
    )
    if match is not None:
        return {
            "predicate": match.group(1).strip().lower(),
            "value": match.group(2).strip(" .!?"),
        }
    match = re.fullmatch(
        r"i am allergic to (.+)",
        rest,
        flags=re.IGNORECASE,
    )
    if match is not None:
        return {
            "predicate": "allergy",
            "value": match.group(1).strip(" .!?"),
        }
    return None


def parse_forget_request(text: str) -> Optional[Dict[str, str]]:
    """Recognise explicit requests to delete stored conversational memory."""
    query = clean_query(text)
    if not query:
        return None
    if re.fullmatch(
        r"(?:forget|delete) (?:everything|all)(?: that)?"
        r"(?: you (?:know|remember))?(?: about me)?|"
        r"(?:forget|delete) (?:all )?my "
        r"(?:memories|memory|details|data)|"
        r"forget me",
        query,
    ):
        return {"scope": "person"}
    if re.fullmatch(
        r"forget (?:what i (?:just )?said|my last "
        r"(?:message|exchange)|the last (?:message|exchange))",
        query,
    ):
        return {"scope": "last_exchange"}
    return None


def is_deterministic_query(text: str) -> bool:
    """True when a deterministic handler will answer without RAG/Ollama."""
    if is_repeat_request(text):
        return True
    if parse_explicit_memory(text) is not None:
        return True
    if parse_forget_request(text) is not None:
        return True
    try:
        if deterministic_time_answer(
            text,
            datetime.now(timezone.utc),
            DEFAULT_TIMEZONE,
        ) is not None:
            return True
        if deterministic_math_answer(text) is not None:
            return True
        if deterministic_timer_request(text) is not None:
            return True
        return deterministic_local_query(text) is not None
    except Exception:
        return False


def deterministic_battery_answer(
    snapshot: "BatterySnapshot",
    aspect: str = "level",
) -> str:
    parts: List[str] = []
    if snapshot.motor is not None and math.isfinite(snapshot.motor.voltage):
        parts.append(f"Motor battery {snapshot.motor.voltage:.1f} volts")
    if snapshot.logic is not None and math.isfinite(snapshot.logic.voltage):
        parts.append(f"logic battery {snapshot.logic.voltage:.1f} volts")
    if not parts:
        return "I do not currently have battery telemetry."
    if aspect == "charging":
        return (
            "Battery voltages are " + ", ".join(parts) + ". "
            "The drive does not report a charging state."
        )
    return "Battery voltages are " + ", ".join(parts) + "."


@dataclass(frozen=True)
class BatteryReading:
    voltage: float = math.nan
    percentage: float = math.nan
    present: bool = False
    status: int = 0


@dataclass(frozen=True)
class BatterySnapshot:
    motor: Optional[BatteryReading] = None
    logic: Optional[BatteryReading] = None


@dataclass(frozen=True)
class ActivitySnapshot:
    audio_state: str = "UNKNOWN"
    activity: str = "IDLE"
    follow_state: str = "IDLE"
    chess_state: str = "IDLE"
    chess_active: bool = False


_FOLLOW_ACTIVITY_DESCRIPTIONS = {
    "ACQUIRE": "acquiring you for follow-me",
    "COME_TO_HEEL": "coming to heel",
    "HEEL_HOLD": "holding at heel beside you",
    "FOLLOW": "following you",
    "TARGET_LOST": "waiting to reacquire you after losing track of you",
    "TURN_ABOUT": "turning around",
    "TURN_LEFT_PIVOT": "turning left",
    "TURN_RIGHT_PIVOT": "turning right",
    "TURN_LEFT_ARC": "turning left while following",
    "TURN_RIGHT_ARC": "turning right while following",
    "STAY": "staying where I am",
    "ERROR": "recovering from a follow-me error",
}


def describe_activity(
    activity: Optional[ActivitySnapshot],
) -> str:
    """Translate live BT/audio activity topics into a spoken phrase."""
    if activity is None:
        return "in an unknown state"
    spoken = str(activity.activity or "IDLE").strip().upper()
    audio = str(activity.audio_state or "UNKNOWN").strip().upper()
    follow = str(activity.follow_state or "IDLE").strip().upper()
    chess = str(activity.chess_state or "IDLE").strip().upper()

    if spoken == "SPEAKING":
        return "speaking aloud"
    if spoken == "PROCESSING":
        return "processing a request"

    follow_text = _FOLLOW_ACTIVITY_DESCRIPTIONS.get(follow)
    if follow_text:
        return follow_text

    if activity.chess_active or chess in {
        "ACTIVE",
        "STARTING",
        "WAITING_FOR_CHALLENGE",
    }:
        return "playing chess"
    if chess == "SETUP":
        return "setting up a chess game"
    if chess == "SUSPENDED":
        return "with a suspended chess game"

    if audio == "LISTENING":
        return "listening to you in an active conversation"
    if audio == "WAITING_FOR_HOTWORD":
        return "idle, waiting for the wake word"
    if audio == "NOT_LISTENING":
        return "not listening"
    return "idle"


def _shorten_text(text: Any, limit: int = 140) -> str:
    value = " ".join(str(text or "").split())
    if len(value) <= limit:
        return value
    return value[:limit - 3].rstrip() + "..."


def _health_entry_summary(entry: Dict[str, Any]) -> str:
    severity = str(entry.get("severity", "?"))
    node = str(entry.get("node", "?"))
    message = _shorten_text(entry.get("message", ""), 120)
    try:
        count = int(entry.get("count", 1) or 1)
    except (TypeError, ValueError):
        count = 1
    suffix = f" (x{count})" if count > 1 else ""
    return f"{severity} {node}: {message}{suffix}"


def format_health_context(
    health: Optional[Dict[str, Any]],
) -> str:
    if not isinstance(health, dict):
        return "not available yet"

    entries = list(health.get("entries") or [])
    cameras = health.get("cameras") or {}
    camera_status = str(cameras.get("status", "unknown")).lower()
    parts = []
    if entries:
        parts.append(
            f"{len(entries)} distinct warnings or errors since startup"
        )
        parts.extend(
            _health_entry_summary(entry) for entry in entries[:2]
        )
        if len(entries) > 2:
            parts.append(f"and {len(entries) - 2} more")
    else:
        parts.append("no warnings or errors since startup")

    parts.append(f"cameras {camera_status}")
    missing = [
        str(node) for node in cameras.get("missing") or []
    ]
    if missing:
        parts.append("missing camera nodes: " + ", ".join(missing))
    issues = list(cameras.get("issues") or [])
    if issues:
        issues_text = "; ".join(
            _health_entry_summary(entry) for entry in issues[:2]
        )
        parts.append("camera issues: " + issues_text)
    return "; ".join(parts)


def format_health_answer(
    health: Optional[Dict[str, Any]],
    aspect: str = "general",
) -> str:
    if not isinstance(health, dict):
        return "I do not have current system health information."

    entries = list(health.get("entries") or [])
    cameras = health.get("cameras") or {}
    camera_status = str(cameras.get("status", "unknown")).lower()

    if aspect == "cameras":
        if camera_status == "ok":
            return (
                "Affirmative. The camera nodes are running and have not "
                "reported warnings or errors since startup."
            )
        if camera_status == "unknown":
            return "I do not yet have camera health information."
        parts = []
        missing = [
            str(node) for node in cameras.get("missing") or []
        ]
        if missing:
            parts.append("missing nodes: " + ", ".join(missing))
        issues = list(cameras.get("issues") or [])
        if issues:
            parts.append(
                "warnings or errors: " + "; ".join(
                    _health_entry_summary(entry)
                    for entry in issues[:3]
                )
            )
        if not parts:
            parts.append("the camera subsystem is not healthy")
        return "Negative. " + "; ".join(parts) + "."

    if aspect == "errors":
        if not entries:
            return "No warnings or errors have been logged since startup."
        listed = "; ".join(
            _health_entry_summary(entry) for entry in entries[:3]
        )
        extra = len(entries) - 3
        suffix = f"; and {extra} more" if extra > 0 else ""
        return (
            f"I have recorded {len(entries)} distinct warnings or errors "
            f"since startup: {listed}{suffix}."
        )

    if not entries and camera_status == "ok":
        return (
            "Affirmative. No warnings or errors have been logged since "
            "startup, and the camera nodes are healthy."
        )
    if not entries:
        return (
            "No warnings or errors have been logged since startup; "
            f"camera status is {camera_status}."
        )
    listed = "; ".join(
        _health_entry_summary(entry) for entry in entries[:2]
    )
    extra = len(entries) - 2
    suffix = f"; and {extra} more" if extra > 0 else ""
    return (
        f"I have recorded {len(entries)} distinct warnings or errors "
        f"since startup: {listed}{suffix}. Camera status is "
        f"{camera_status}."
    )


def build_runtime_context_message(
    now: datetime,
    timezone_name: str = DEFAULT_TIMEZONE,
    speaker: Optional[Dict[str, str]] = None,
    visible_people: Optional[Sequence[Dict[str, str]]] = None,
    battery: Optional[BatterySnapshot] = None,
    activity: Optional[ActivitySnapshot] = None,
    internet_available: Optional[bool] = None,
    health: Optional[Dict[str, Any]] = None,
    calendar_context: str = "",
    news: Optional[Dict[str, Any]] = None,
) -> str:
    """Build a per-request system message containing live facts."""
    local_tz = ZoneInfo(timezone_name)
    local_now = now.astimezone(local_tz)
    lines = [
        "CURRENT RUNTIME CONTEXT",
        (
            "- Current local date: "
            f"{format_spoken_date(local_now)}."
        ),
        (
            "- Current local time: "
            f"{format_spoken_time(local_now)} ({timezone_name})."
        ),
        (
            "- Exact ISO timestamp: "
            f"{local_now.isoformat(timespec='seconds')}."
        ),
    ]

    speaker = speaker or {}
    identity = str(speaker.get("identity", "")).strip()
    relationship = str(speaker.get("relationship", "")).strip().lower()
    preferred = str(speaker.get("preferred_address", "")).strip()
    if identity:
        address = (
            preferred
            if relationship == "family" and preferred
            else identity
        )
        line = f"- Current speaker: recognised as {identity}"
        if relationship:
            line += f" (relationship: {relationship})"
        line += f"; address them as {address}."
        lines.append(line)
    else:
        lines.append(
            "- Current speaker: not identified from face recognition."
        )

    visible_people = visible_people or []
    names = sorted(
        {
            str(person.get("identity", "")).strip()
            for person in visible_people
            if str(person.get("identity", "")).strip()
        }
    )
    if len(names) > 1:
        lines.append(
            "- Known people currently visible: " + ", ".join(names) + "."
        )

    if battery is not None:
        battery_text = deterministic_battery_answer(battery)
        if battery_text != "I do not currently have battery telemetry.":
            lines.append(f"- {battery_text}")

    lines.append(
        f"- Current activity: K9 is {describe_activity(activity)}."
    )
    if internet_available is None:
        lines.append("- Internet connection: status unknown.")
    elif internet_available:
        lines.append("- Internet connection: available.")
    else:
        lines.append("- Internet connection: unavailable.")
    lines.append(
        f"- System health: {format_health_context(health)}."
    )
    calendar_text = " ".join(str(calendar_context or "").split())
    if calendar_text:
        lines.append(
            f"- Calendar for today and tomorrow: {calendar_text}"
        )
    else:
        lines.append(
            "- Calendar for today and tomorrow: not available yet."
        )
    lines.append(
        f"- Latest news briefing: {format_news_context(news)}."
    )

    lines.append(
        "Use these values directly for questions about the current time, "
        "date, day, activity, internet connection, system health, calendar, "
        "news or battery; never guess live values. If a live value is not "
        "supplied here, say that you cannot check it."
    )
    return "\n".join(lines)


def format_person_interactions(
    identity: str,
    records: Iterable[Any],
    max_chars_per_message: int = 320,
) -> Optional[str]:
    """Format prior interactions as a system message for the LLM."""
    entries = list(records)
    if not entries:
        return None

    def clip(value: str) -> str:
        value = " ".join(str(value).split())
        if len(value) <= max_chars_per_message:
            return value
        return value[: max_chars_per_message - 3].rstrip() + "..."

    lines = [
        f"RECENT INTERACTIONS WITH {identity} "
        "(earlier conversations, oldest first)",
    ]
    for item in entries:
        timestamp = str(getattr(item, "timestamp", ""))
        user_text = clip(getattr(item, "user", ""))
        assistant_text = clip(getattr(item, "assistant", ""))
        lines.append(f"[{timestamp}] User: {user_text}")
        lines.append(f"K9: {assistant_text}")
    lines.append(
        "These are genuine prior interactions with this person. "
        "Use them when relevant, and do not invent details beyond them."
    )
    return "\n".join(lines)


@dataclass(frozen=True)
class InteractionRecord:
    session_id: int
    timestamp: str
    user: str
    assistant: str


class PersonInteractionMemory:
    """Bounded in-memory record of recent turns per recognised person."""

    def __init__(
        self,
        max_turns_per_person: int = 6,
        max_people: int = 32,
    ) -> None:
        if max_turns_per_person <= 0:
            raise ValueError("max_turns_per_person must be positive")
        if max_people <= 0:
            raise ValueError("max_people must be positive")
        self.max_turns_per_person = int(max_turns_per_person)
        self.max_people = int(max_people)
        self._records: "OrderedDict[str, Deque[InteractionRecord]]" = OrderedDict()

    def record(
        self,
        identity: str,
        session_id: int,
        timestamp: str,
        user: str,
        assistant: str,
    ) -> None:
        identity = identity.strip()
        if not identity:
            return
        if identity in self._records:
            self._records.move_to_end(identity)
            history = self._records[identity]
        else:
            if len(self._records) >= self.max_people:
                self._records.popitem(last=False)
            history = deque(maxlen=self.max_turns_per_person)
            self._records[identity] = history
        history.append(
            InteractionRecord(
                session_id=int(session_id),
                timestamp=timestamp,
                user=user,
                assistant=assistant,
            )
        )

    def prior_interactions(
        self,
        identity: str,
        current_session_id: int,
    ) -> List[InteractionRecord]:
        identity = identity.strip()
        if not identity or identity not in self._records:
            return []
        return [
            record
            for record in self._records[identity]
            if record.session_id != int(current_session_id)
        ]

    def forget(self, identity: str) -> None:
        self._records.pop(str(identity).strip(), None)

    def forget_last(self, identity: str) -> None:
        history = self._records.get(str(identity).strip())
        if history:
            history.pop()

    def clear(self) -> None:
        self._records.clear()
