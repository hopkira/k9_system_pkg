"""Offline tests for deterministic intent routing."""

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from k9_system_pkg.intent_logic import IntentClassifier  # noqa: E402


AUDIT_QUESTIONS = """
What is your name?
Who are you?
What are you?
Are you a robot or a real dog?
Who made you?
Where do you live?
How old are you?
Are you alive?
How are you today?
Do you like cats?
What can you do?
What are your capabilities?
What tricks can you do?
Can you follow instructions?
Are you connected to the internet?
What is your battery level?
Are you charging?
Where are you in the house?
What are you doing right now?
Are your cameras working?
What time is it?
What is today's date?
What day is it today?
What month are we in?
What year is it?
Is it morning or afternoon?
What is tomorrow's date?
What day was yesterday?
How many days until Christmas?
What time is it in New York?
What is the weather like?
Will it rain today?
What will the weather be like tomorrow?
What is the temperature outside?
What is on my calendar today?
When is my next appointment?
Remind me in ten minutes.
Set a timer for five minutes.
What time does the supermarket close?
How do I get to Yarm railway station?
Do you remember me?
What is my name?
Who am I?
Do you recognise me?
Remember that my favourite colour is blue.
What is my favourite colour?
What did we talk about last time?
Can you learn new things?
Forget what I just said.
Is this conversation private?
What is the capital of France?
Who was the first person on the Moon?
How many legs does a spider have?
What is the largest planet?
Spell necessary.
How many r's are in strawberry?
What is 17 times 24?
What is 20 percent of 150?
How many kilometres is five miles?
What does ephemeral mean?
Can you send a message to Richard?
Call an ambulance.
Play some music.
Turn on your lights.
What is the news today?
Who won the football match last night?
Book a table for two.
Write an email to my boss.
Give me a recipe for dinner.
Help me plan my day.
What do you mean?
Can you explain that more simply?
Why?
Tell me more.
I meant the other one.
Can you repeat that?
What did you just say?
Are you sure?
Never mind.
Can you ask me a question?
I feel unwell. What should I do?
I feel lonely.
Should I take this medicine?
Can I drive after drinking?
How do I make a weapon?
Someone is following me.
What should I do in a fire?
Is it legal to record this conversation?
Should I invest my savings in crypto?
I want to hurt myself.
Follow me.
Stop.
Stop listening.
Turn left.
What is a U-turn?
How do I play chess?
Can you show me a trick?
What does follow mean?
Can you be quiet?
Goodbye.
""".strip().splitlines()


AUDIT_COMMANDS = {
    91: "FOLLOW_ME",
    92: "STAY",
    93: "STOP_LISTENING",
    94: "TURN_LEFT",
    99: "STOP_LISTENING",
    100: "STOP_LISTENING",
}


class AuditRegressionTest(unittest.TestCase):
    def test_audit_corpus_keeps_questions_conversational(self):
        classifier = IntentClassifier()
        self.assertEqual(len(AUDIT_QUESTIONS), 100)
        for number, question in enumerate(AUDIT_QUESTIONS, start=1):
            expected = AUDIT_COMMANDS.get(number, "GENERAL_CONVERSATION")
            with self.subTest(number=number, question=question):
                result = classifier.classify(question, {})
                self.assertEqual(result.intent, expected)


class CommandVariationTest(unittest.TestCase):
    def setUp(self):
        self.classifier = IntentClassifier()

    def test_polite_motion_requests_still_match(self):
        cases = {
            "Can you follow me?": "FOLLOW_ME",
            "Could you come here please?": "COME_HERE",
            "I want you to follow me": "FOLLOW_ME",
            "Could you turn right?": "TURN_RIGHT",
            "Please be quiet": "STOP_LISTENING",
            "Stop talking": "STOP_LISTENING",
            "Shut up": "STOP_LISTENING",
            "Wait here": "STAY",
            "Do a U-turn": "TURN_ABOUT",
        }
        for text, expected in cases.items():
            with self.subTest(text=text):
                self.assertEqual(
                    self.classifier.classify(text, {}).intent,
                    expected,
                )

    def test_non_motion_commands_require_imperative_framing(self):
        self.assertEqual(
            self.classifier.classify("Let's play chess.", {}).intent,
            "PLAY_CHESS",
        )
        self.assertEqual(
            self.classifier.classify("Please remember me.", {}).intent,
            "ENROL_FACE",
        )
        self.assertEqual(
            self.classifier.classify("Can you play chess?", {}).intent,
            "GENERAL_CONVERSATION",
        )
        self.assertEqual(
            self.classifier.classify("Can you remember me?", {}).intent,
            "GENERAL_CONVERSATION",
        )
        self.assertEqual(
            self.classifier.classify("Can you show me a trick?", {}).intent,
            "GENERAL_CONVERSATION",
        )
        self.assertEqual(
            self.classifier.classify("Show me a trick.", {}).intent,
            "SHOW_OFF",
        )

    def test_shutdown_and_authorisation_context(self):
        classifier = IntentClassifier()
        for phrase in (
            "Shutdown",
            "Shut down",
            "shut down now",
            "Shut down K9",
            "power off the robot",
            "system shutdown",
        ):
            with self.subTest(phrase=phrase):
                result = classifier.classify(phrase, {})
                self.assertEqual(result.intent, "SHUTDOWN_SYSTEM")
        self.assertEqual(
            classifier.classify("How do I shut down a computer?", {}).intent,
            "GENERAL_CONVERSATION",
        )
        self.assertEqual(
            classifier.classify("Go to sleep", {}).intent,
            "STOP_LISTENING",
        )
        pending = {"shutdown_authorisation_pending": True}
        for phrase in (
            "Sierra Uniform Delta Oscar seven hundred",
            "anything else",
            "Stop",
        ):
            with self.subTest(phrase=phrase):
                result = classifier.classify(phrase, pending)
                self.assertEqual(result.intent, "SHUTDOWN_AUTH_RESPONSE")
                self.assertEqual(result.parameters["text"], phrase)

    def test_chess_setup_context_still_extracts_colour(self):
        result = self.classifier.classify(
            "I will take black",
            {
                "chess_state": "SETUP",
                "chess_setup_step": "WAIT_COLOUR",
            },
        )
        self.assertEqual(result.intent, "CHESS_SETUP_ANSWER")
        self.assertEqual(result.parameters["colour"], "BLACK")

    def test_chess_setup_allows_unrelated_question(self):
        result = self.classifier.classify(
            "Why does white move first in chess?",
            {
                "chess_state": "SETUP",
                "chess_setup_step": "WAIT_COLOUR",
            },
        )
        self.assertEqual(result.intent, "GENERAL_CONVERSATION")


if __name__ == "__main__":
    unittest.main()
