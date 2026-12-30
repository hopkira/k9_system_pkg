"""Offline tests for deterministic live conversation helpers."""

from datetime import datetime, timezone
import sys
from types import SimpleNamespace
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from k9_system_pkg import conversation_context as ctx  # noqa: E402


NOW = datetime(2026, 12, 23, 14, 5, tzinfo=timezone.utc)


class TimeAnswerTest(unittest.TestCase):
    def test_current_time_and_date(self):
        self.assertEqual(
            ctx.deterministic_time_answer("What time is it?", NOW),
            "It is 2:05 p.m. on Wednesday, 23 December 2026.",
        )
        self.assertEqual(
            ctx.deterministic_time_answer("What is the date?", NOW),
            "Today is Wednesday, 23 December 2026.",
        )
        self.assertEqual(
            ctx.deterministic_time_answer("What is the time?", NOW),
            "It is 2:05 p.m. on Wednesday, 23 December 2026.",
        )

    def test_relative_dates_and_countdown(self):
        self.assertEqual(
            ctx.deterministic_time_answer(
                "What is tomorrow's date?",
                NOW,
            ),
            "Tomorrow is Thursday, 24 December 2026.",
        )
        self.assertEqual(
            ctx.deterministic_time_answer("What day was yesterday?", NOW),
            "Yesterday was Tuesday, 22 December 2026.",
        )
        self.assertEqual(
            ctx.deterministic_time_answer(
                "How many days until Christmas?",
                NOW,
            ),
            "There are 2 days until Christmas.",
        )

    def test_timezone_conversion(self):
        self.assertEqual(
            ctx.deterministic_time_answer(
                "What time is it in New York?",
                NOW,
            ),
            "It is 9:05 a.m. in New York.",
        )

    def test_non_time_question_not_claimed(self):
        self.assertIsNone(
            ctx.deterministic_time_answer(
                "What time does the supermarket close?",
                NOW,
            )
        )


class MathAnswerTest(unittest.TestCase):
    def test_arithmetic_and_conversion(self):
        self.assertEqual(
            ctx.deterministic_math_answer("What is 17 times 24?"),
            "That is 408.",
        )
        self.assertEqual(
            ctx.deterministic_math_answer("What is 20 percent of 150?"),
            "That is 30.",
        )
        self.assertEqual(
            ctx.deterministic_math_answer(
                "How many kilometres is five miles?"
            ),
            "8.0467 kilometres.",
        )
        self.assertEqual(
            ctx.deterministic_math_answer(
                "How many r's are in strawberry?"
            ),
            "There are 3 r's in strawberry.",
        )


class LocalQueryTest(unittest.TestCase):
    def test_weather_calendar_garden_battery(self):
        self.assertEqual(
            ctx.deterministic_local_query("What is the weather like?"),
            {
                "kind": "weather",
                "day": "today",
                "aspect": "general",
                "query": "what is the weather like",
                "location": "home",
            },
        )
        self.assertEqual(
            ctx.deterministic_local_query(
                "What will the weather be like tomorrow?"
            ),
            {
                "kind": "weather",
                "day": "tomorrow",
                "aspect": "general",
                "query": (
                    "what will the weather be like tomorrow"
                ),
                "location": "home",
            },
        )
        self.assertEqual(
            ctx.deterministic_local_query(
                "What will the weather be like at Coatham tomorrow?"
            ),
            {
                "kind": "weather",
                "day": "tomorrow",
                "aspect": "general",
                "query": (
                    "what will the weather be like at coatham tomorrow"
                ),
                "location": "coatham",
            },
        )
        self.assertEqual(
            ctx.deterministic_local_query(
                "When is my next appointment?"
            ),
            {"kind": "calendar", "which": "next"},
        )
        self.assertEqual(
            ctx.deterministic_local_query(
                "What garden tasks can I do today?"
            ),
            {"kind": "garden"},
        )
        self.assertEqual(
            ctx.deterministic_local_query("What is your battery level?"),
            {"kind": "battery", "aspect": "level"},
        )
        self.assertIsNone(
            ctx.deterministic_local_query(
                "What time does the supermarket close?"
            )
        )

    def test_weather_formatter_supports_today_and_tomorrow(self):
        response = SimpleNamespace(
            hours=[8, 9, 12, 15, 8, 9, 12, 15],
            feels_like=[5, 6, 8, 9, 4, 5, 7, 6],
            precip=[0, 0.2, 0, 0, 0, 0.1, 0, 0],
            dates=[
                "2026-12-23",
                "2026-12-23",
                "2026-12-23",
                "2026-12-23",
                "2026-12-24",
                "2026-12-24",
                "2026-12-24",
                "2026-12-24",
            ],
            conditions=["Cloudy"] * 8,
        )
        self.assertEqual(
            ctx.format_weather_answer(
                {
                    "day": "today",
                    "aspect": "general",
                    "query": "what is the weather like",
                },
                response,
                NOW,
            ),
            "Today will be between 5 and 9 degrees Celsius, "
            "with rain likely.",
        )
        self.assertEqual(
            ctx.format_weather_answer(
                {
                    "day": "tomorrow",
                    "aspect": "temperature",
                    "query": "temperature tomorrow",
                },
                response,
                NOW,
            ),
            "It will be about 7 degrees Celsius tomorrow.",
        )
        self.assertEqual(
            ctx.format_weather_answer(
                {
                    "day": "tomorrow",
                    "aspect": "rain",
                    "query": "will it rain tomorrow",
                },
                response,
                NOW,
            ),
            "Affirmative. Rain is forecast tomorrow.",
        )
        self.assertEqual(
            ctx.format_weather_answer(
                {
                    "day": "today",
                    "aspect": "rain",
                    "query": "will it rain today",
                },
                SimpleNamespace(
                    hours=[12, 12],
                    feels_like=[5, 5],
                    precip=[0, 0],
                    dates=["2026-12-23", "2026-12-23"],
                    conditions=["Cloudy", "Cloudy"],
                ),
                NOW,
            ),
            "Negative. Rain is not forecast today.",
        )
        self.assertEqual(
            ctx.format_weather_answer(
                {
                    "day": "today",
                    "aspect": "snow",
                    "query": "will it snow today",
                },
                SimpleNamespace(
                    hours=[12, 12],
                    feels_like=[5, 5],
                    precip=[0, 0],
                    dates=["2026-12-23", "2026-12-23"],
                    conditions=["Cloudy", "Cloudy"],
                ),
                NOW,
            ),
            "Negative. Snow is not forecast.",
        )
        self.assertEqual(
            ctx.format_weather_answer(
                {
                    "day": "today",
                    "aspect": "sunny",
                    "query": "will it be sunny today",
                },
                SimpleNamespace(
                    hours=[12, 12],
                    feels_like=[5, 5],
                    precip=[0, 0],
                    dates=["2026-12-23", "2026-12-23"],
                    conditions=["Cloudy", "Cloudy"],
                ),
                NOW,
            ),
            "Negative. It is expected to be cloudy.",
        )


class TimerAndRepeatTest(unittest.TestCase):
    def test_explicit_memory_and_forget_parsing(self):
        memory = ctx.parse_explicit_memory(
            "Remember that my favourite colour is blue."
        )
        self.assertEqual(
            memory,
            {"predicate": "favourite colour", "value": "blue"},
        )
        memory = ctx.parse_explicit_memory(
            "Remember that I like Earl Grey tea."
        )
        self.assertEqual(
            memory,
            {"predicate": "like", "value": "Earl Grey tea"},
        )
        self.assertIsNone(
            ctx.parse_explicit_memory("Do you remember me?")
        )
        self.assertEqual(
            ctx.parse_forget_request(
                "Forget everything you know about me."
            ),
            {"scope": "person"},
        )
        self.assertEqual(
            ctx.parse_forget_request("Forget what I just said."),
            {"scope": "last_exchange"},
        )
        self.assertTrue(ctx.is_deterministic_query(
            "Remember that my favourite colour is blue."
        ))
        self.assertTrue(ctx.is_deterministic_query(
            "Forget everything you know about me."
        ))

    def test_timer_requests(self):
        request = ctx.deterministic_timer_request(
            "Remind me in ten minutes."
        )
        self.assertIsNotNone(request)
        self.assertEqual(request["seconds"], 600.0)
        self.assertEqual(request["note"], "")

        request = ctx.deterministic_timer_request(
            "Set a timer for five minutes to check the oven."
        )
        self.assertIsNotNone(request)
        self.assertEqual(request["seconds"], 300.0)
        self.assertEqual(request["note"], "check the oven")

        self.assertIsNone(
            ctx.deterministic_timer_request(
                "What is the time?"
            )
        )

    def test_duration_and_repeat_phrases(self):
        self.assertEqual(ctx.format_duration(600.0), "10 minutes")
        self.assertEqual(ctx.format_duration(3600.0), "1 hour")
        self.assertTrue(
            ctx.is_repeat_request("What did you just say?")
        )
        self.assertTrue(ctx.is_repeat_request("Can you repeat that?"))
        self.assertFalse(ctx.is_repeat_request("What time is it?"))


class PersonMemoryTest(unittest.TestCase):
    def test_prior_interactions_exclude_current_session(self):
        memory = ctx.PersonInteractionMemory(max_turns_per_person=2)
        memory.record(
            "Richard", 1, "2026-12-22 10:00", "Hello", "Greetings."
        )
        memory.record(
            "Richard", 1, "2026-12-22 10:01", "How are you?", "Affirmative."
        )
        memory.record(
            "Richard", 2, "2026-12-23 14:05", "Hi again", "Greetings."
        )
        prior = memory.prior_interactions("Richard", 2)
        self.assertEqual(len(prior), 1)
        self.assertEqual(prior[0].user, "How are you?")

        message = ctx.format_person_interactions("Richard", prior)
        self.assertIsNotNone(message)
        self.assertIn("How are you?", message)
        self.assertNotIn("Hi again", message)

    def test_activity_health_and_calendar_context(self):
        activity = ctx.ActivitySnapshot(
            audio_state="LISTENING",
            activity="IDLE",
        )
        health = {
            "entries": [
                {
                    "severity": "WARN",
                    "node": "calendar",
                    "message": "retrying fetch",
                    "count": 3,
                },
            ],
            "cameras": {
                "status": "ok",
                "missing": [],
                "issues": [],
            },
        }
        message = ctx.build_runtime_context_message(
            NOW,
            activity=activity,
            internet_available=True,
            health=health,
            calendar_context=(
                "Today: 10:00 Dentist. Tomorrow: no events."
            ),
        )
        self.assertIn(
            "Current activity: K9 is listening to you",
            message,
        )
        self.assertIn("Internet connection: available.", message)
        self.assertIn("WARN calendar: retrying fetch (x3)", message)
        self.assertIn(
            "Calendar for today and tomorrow: Today: 10:00 Dentist.",
            message,
        )
        self.assertEqual(
            ctx.describe_activity(ctx.ActivitySnapshot(
                audio_state="WAITING_FOR_HOTWORD",
                activity="PROCESSING",
            )),
            "processing a request",
        )
        self.assertEqual(
            ctx.describe_activity(ctx.ActivitySnapshot(
                follow_state="FOLLOW",
            )),
            "following you",
        )
        self.assertEqual(
            ctx.describe_activity(ctx.ActivitySnapshot(
                chess_state="ACTIVE",
                chess_active=True,
            )),
            "playing chess",
        )

    def test_news_context_and_answers(self):
        news = {
            "available": True,
            "items": [
                {
                    "source": "BBC Science",
                    "kind": "news",
                    "title": "BBC discovery",
                },
                {
                    "source": "Nature",
                    "kind": "news",
                    "title": "Nature discovery",
                },
                {
                    "source": "arXiv",
                    "kind": "paper",
                    "title": "Robot paper",
                },
            ],
        }
        message = ctx.build_runtime_context_message(
            NOW,
            news=news,
        )
        self.assertIn(
            "Latest news briefing: BBC Science: BBC discovery; "
            "Nature: Nature discovery; arXiv: Robot paper.",
            message,
        )
        self.assertIn(
            "Latest briefing: BBC Science: BBC discovery.",
            ctx.format_news_answer(news, "general"),
        )
        self.assertEqual(
            ctx.format_news_answer(news, "papers"),
            "Latest arXiv papers: Robot paper.",
        )
        self.assertIn(
            "Science news: BBC Science: BBC discovery.",
            ctx.format_news_answer(news, "science"),
        )
        self.assertEqual(
            ctx.format_news_answer(
                {"available": False, "items": [], "errors": ["offline"]},
                "general",
            ),
            "I cannot check the news at present.",
        )

    def test_health_answers_are_deterministic(self):
        health = {
            "entries": [
                {
                    "severity": "ERROR",
                    "node": "face_detector",
                    "message": "camera disconnected",
                    "count": 2,
                },
            ],
            "cameras": {
                "status": "degraded",
                "missing": ["eye_camera"],
                "issues": [
                    {
                        "severity": "ERROR",
                        "node": "face_detector",
                        "message": "camera disconnected",
                        "count": 2,
                    },
                ],
            },
        }
        self.assertIn(
            "Affirmative. The camera nodes are running",
            ctx.format_health_answer(
                {
                    "entries": [],
                    "cameras": {"status": "ok"},
                },
                "cameras",
            ),
        )
        camera_answer = ctx.format_health_answer(health, "cameras")
        self.assertIn("Negative.", camera_answer)
        self.assertIn("missing nodes: eye_camera", camera_answer)
        self.assertIn(
            "ERROR face_detector: camera disconnected (x2)",
            camera_answer,
        )
        error_answer = ctx.format_health_answer(health, "errors")
        self.assertIn("1 distinct warnings or errors", error_answer)
        self.assertIn("x2", error_answer)
        self.assertEqual(
            ctx.format_health_answer(
                {"entries": [], "cameras": {"status": "ok"}},
                "errors",
            ),
            "No warnings or errors have been logged since startup.",
        )

    def test_health_query_recognition(self):
        self.assertEqual(
            ctx.deterministic_local_query("Are your cameras working?"),
            {"kind": "health", "aspect": "cameras"},
        )
        self.assertEqual(
            ctx.deterministic_local_query(
                "Are there any warnings or errors?"
            ),
            {"kind": "health", "aspect": "errors"},
        )
        self.assertEqual(
            ctx.deterministic_local_query("Is everything working?"),
            {"kind": "health", "aspect": "general"},
        )
        self.assertEqual(
            ctx.deterministic_local_query(
                "Are you connected to the internet?"
            ),
            {"kind": "internet"},
        )
        self.assertEqual(
            ctx.deterministic_local_query("What is the news today?"),
            {"kind": "news", "aspect": "general"},
        )
        self.assertEqual(
            ctx.deterministic_local_query("Any new papers?"),
            {"kind": "news", "aspect": "papers"},
        )
        self.assertEqual(
            ctx.deterministic_local_query("Any science news?"),
            {"kind": "news", "aspect": "science"},
        )
        self.assertEqual(
            ctx.deterministic_local_query("Is there any science news?"),
            {"kind": "news", "aspect": "science"},
        )
        self.assertEqual(
            ctx.deterministic_local_query("Is there any news?"),
            {"kind": "news", "aspect": "general"},
        )
        self.assertEqual(
            ctx.deterministic_local_query("Are there any new papers?"),
            {"kind": "news", "aspect": "papers"},
        )
        self.assertEqual(
            ctx.deterministic_local_query("What are you doing right now?"),
            {"kind": "activity"},
        )
        self.assertEqual(
            ctx.format_internet_answer(True),
            "Affirmative. I am connected to the internet.",
        )
        self.assertIsNone(
            ctx.deterministic_local_query("How are you today?")
        )

    def test_runtime_context_contains_speaker_and_time(self):
        message = ctx.build_runtime_context_message(
            NOW,
            speaker={
                "identity": "Richard",
                "relationship": "family",
                "preferred_address": "Master",
            },
            battery=ctx.BatterySnapshot(
                motor=ctx.BatteryReading(voltage=25.2),
                logic=ctx.BatteryReading(voltage=13.1),
            ),
        )
        self.assertIn("Wednesday, 23 December 2026", message)
        self.assertIn("2:05 p.m.", message)
        self.assertIn("recognised as Richard", message)
        self.assertIn("address them as Master", message)
        self.assertIn("25.2 volts", message)
        self.assertIn("never guess", message)


if __name__ == "__main__":
    unittest.main()
