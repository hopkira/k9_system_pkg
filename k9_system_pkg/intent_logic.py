#!/usr/bin/env python3
"""Pure deterministic command/intent classification for K9.

This module deliberately has no ROS imports so its matching rules can be
unit-tested off-robot.  Executive commands are matched against the whole
utterance (after optional polite framing) to prevent keywords inside ordinary
questions from starting robot motion.
"""

from __future__ import annotations

from dataclasses import dataclass
import re
from typing import Dict, Optional


EXECUTIVE_INTENTS = {
    "STOP_LISTENING",
    "SHUTDOWN_SYSTEM",
    "SHUTDOWN_AUTH_RESPONSE",
    "PLAY_CHESS",
    "FOLLOW_ME",
    "COME_HERE",
    "STAY",
    "TURN_ABOUT",
    "TURN_LEFT",
    "TURN_RIGHT",
    "SHOW_OFF",
    "ENROL_FACE",
    "ENROL_FACE_ANSWER",
    "ENROL_FACE_CANCEL",
    "CHESS_SETUP_ANSWER",
    "CHESS_RESIGN",
    "CHESS_DRAW_OFFER",
}

_GLOBAL_COMMANDS = {
    "STOP_LISTENING",
    "SHUTDOWN_SYSTEM",
    "CHESS_RESIGN",
    "CHESS_DRAW_OFFER",
}

_POLITE_REQUEST_INTENTS = {
    "STOP_LISTENING",
    "FOLLOW_ME",
    "COME_HERE",
    "STAY",
    "TURN_ABOUT",
    "TURN_LEFT",
    "TURN_RIGHT",
}


@dataclass(frozen=True)
class Classification:
    intent: str
    confidence: float
    requires_response: bool
    parameters: Dict[str, object]
    source: str


class IntentClassifier:
    """Classify one utterance without an LLM."""

    def __init__(self) -> None:
        # Rules are complete-utterance regexes matched with fullmatch().
        # Order matters where one phrasing could plausibly match two intents.
        self._rules = [
            (
                "SHUTDOWN_SYSTEM",
                [
                    r"shut ?down(?: (?:k9|the robot|everything|"
                    r"both computers|both machines|the computers|"
                    r"the system|jetson(?: and| and the)? pi|"
                    r"pi(?: and| and the)? jetson))?(?: now)?",
                    r"power (?:off|down)(?: (?:k9|the robot|everything|"
                    r"both computers|both machines|the computers|"
                    r"the system))?(?: now)?",
                    r"system shutdown(?: now)?",
                    r"switch (?:off|down)(?: the robot)?(?: now)?",
                ],
            ),
            (
                "STOP_LISTENING",
                [
                    r"stop listening",
                    r"stop hearing",
                    r"pay no attention",
                    r"close (?:your )?ears",
                    r"be quiet",
                    r"quiet k9",
                    r"silence k9",
                    r"hush(?: now)?",
                    r"be silent",
                    r"stop talking",
                    r"shut up",
                    r"time to sleep",
                    r"go to sleep",
                    r"goodbye",
                    r"good bye",
                    r"bye",
                    r"bye bye",
                    r"that(?:'s| is| will be|'ll be) all",
                    r"end (?:the )?conversation",
                    r"stop (?:the )?conversation",
                ],
            ),
            (
                "CHESS_RESIGN",
                [
                    r"(?:i\s+)?resign(?:\s+(?:the\s+)?(?:game|chess game))?",
                    r"(?:i\s+)?concede(?:\s+(?:the\s+)?(?:game|chess game))?",
                    r"i give up(?:\s+(?:the\s+)?(?:game|chess game))?",
                    r"i surrender(?:\s+(?:the\s+)?(?:game|chess game))?",
                ],
            ),
            (
                "CHESS_DRAW_OFFER",
                [
                    r"(?:i\s+)?offer (?:you )?a draw",
                    r"(?:do|would|will) you accept (?:a|my) draw(?: offer)?",
                    r"would you like a draw",
                    r"(?:how|what) about a draw",
                    r"(?:shall|should) we (?:call it|agree to) a draw",
                    r"let'?s (?:call it|agree to) a draw",
                ],
            ),
            (
                "ENROL_FACE",
                [
                    r"remember me",
                    r"learn my face",
                    r"recognise me",
                    r"recognize me",
                    r"remember who i am",
                    r"add me to (?:your )?memory",
                    r"i want to introduce myself",
                    r"let me introduce myself",
                    r"enrol me",
                    r"enroll me",
                ],
            ),
            (
                "PLAY_CHESS",
                [
                    r"play chess",
                    r"play chess with me",
                    r"play a game of chess",
                    r"play (?:a )?chess game",
                    r"start (?:a )?chess(?: game)?",
                    r"start (?:a )?game of chess",
                    r"game of chess",
                    r"chess game",
                    r"let'?s play chess",
                    r"let'?s play a game of chess",
                    r"let us play chess",
                    r"shall we play chess",
                    r"would you like to play(?: a game of)? chess",
                    r"do you want to play(?: a game of)? chess",
                    r"i want to play chess",
                    r"i would like to play chess",
                    r"i'd like to play chess",
                ],
            ),
            (
                "SHOW_OFF",
                [
                    r"show off",
                    r"quick demo",
                    r"demonstrate",
                    r"give (?:me )?(?:a )?quick demo",
                    r"show me (?:a|your) trick",
                    r"do (?:a|your) trick",
                    r"perform (?:a|your) trick",
                ],
            ),
            (
                "COME_HERE",
                [
                    r"come here",
                    r"come to me",
                    r"come over here",
                    r"get over here",
                    r"move over here",
                    r"come(?: now)?",
                    r"approach me",
                ],
            ),
            (
                "FOLLOW_ME",
                [
                    r"follow me",
                    r"follow",
                    r"heel",
                    r"walk behind me",
                    r"come along",
                    r"walkies",
                    r"time for a walk",
                    r"(?:let'?s\s+|let us\s+)?go for a walk",
                    r"(?:let'?s\s+|let us\s+)?go walkies",
                    r"come on(?: then)?",
                ],
            ),
            (
                "TURN_LEFT",
                [
                    r"turn left",
                    r"turn to (?:the )?left",
                    r"left turn",
                    r"rotate left",
                    r"rotate to (?:the )?left",
                    r"pivot left",
                    r"face left",
                ],
            ),
            (
                "TURN_RIGHT",
                [
                    r"turn right",
                    r"turn to (?:the )?right",
                    r"right turn",
                    r"rotate right",
                    r"rotate to (?:the )?right",
                    r"pivot right",
                    r"face right",
                ],
            ),
            (
                "TURN_ABOUT",
                [
                    r"turn around",
                    r"turnaround",
                    r"turn about",
                    r"reverse",
                    r"double back",
                    r"back the way we came",
                    r"let'?s go back",
                    r"let us go back",
                    r"change direction",
                    r"u turn",
                    r"(?:do|make) a u turn",
                    r"turn back",
                    r"turn 180 degrees",
                ],
            ),
            (
                "STAY",
                [
                    r"stay there",
                    r"stay put",
                    r"stay here",
                    r"remain there",
                    r"remain here",
                    r"hold on",
                    r"hang on",
                    r"halt",
                    r"pause",
                    r"stop moving",
                    r"wait here",
                    r"wait there",
                    r"do not move",
                    r"don'?t move",
                    r"freeze",
                ],
            ),
        ]

        self._exact = {
            "stop": "STAY",
            "stay": "STAY",
            "follow": "FOLLOW_ME",
            "heel": "FOLLOW_ME",
            "reverse": "TURN_ABOUT",
            "quiet": "STOP_LISTENING",
            "silence": "STOP_LISTENING",
            "resign": "CHESS_RESIGN",
            "concede": "CHESS_RESIGN",
        }

    def classify(
        self,
        text: str,
        context: Optional[Dict[str, object]] = None,
    ) -> Classification:
        """Classify text, using context only for stateful workflows."""
        context = context or {}
        if context.get("shutdown_authorisation_pending"):
            return Classification(
                intent="SHUTDOWN_AUTH_RESPONSE",
                confidence=0.99,
                requires_response=False,
                parameters={"text": text.strip()},
                source="context",
            )

        normal = self._normalise(text)

        command = self.classify_command(text, normal)

        if command is not None and command.intent in _GLOBAL_COMMANDS:
            return command

        contextual = self._classify_contextual(
            text,
            normal,
            context,
        )
        if contextual is not None:
            return contextual

        if command is not None:
            return command

        # Deliberately conservative: anything we do not confidently recognise
        # as an executive command remains conversation. This prevents a vague
        # sentence from unexpectedly moving the robot.
        return Classification(
            intent="GENERAL_CONVERSATION",
            confidence=0.70,
            requires_response=True,
            parameters={},
            source="fallback",
        )

    def classify_command(
        self,
        original: str,
        normal: Optional[str] = None,
    ) -> Optional[Classification]:
        """Return an executive command only for a whole-utterance match."""
        if normal is None:
            normal = self._normalise(original)

        # Imperative framing, e.g. "K9, please follow me".
        canonical = self._strip_command_framing(normal)
        match = self._match_command(canonical)
        if match is not None:
            return match

        # Polite requests, e.g. "Could you come here please?".  These are
        # limited to motion/listening commands so "Can you play chess?" and
        # "Can you show me a trick?" remain conversational questions.
        polite = self._strip_polite_request(normal)
        if polite != canonical:
            match = self._match_command(
                polite,
                allowed_intents=_POLITE_REQUEST_INTENTS,
            )
            if match is not None:
                return match

        return None

    def _match_command(
        self,
        canonical: str,
        allowed_intents: Optional[set[str]] = None,
    ) -> Optional[Classification]:
        if not canonical:
            return None

        exact_intent = self._exact.get(canonical)
        if exact_intent is not None and (
            allowed_intents is None or exact_intent in allowed_intents
        ):
            return Classification(
                intent=exact_intent,
                confidence=0.99,
                requires_response=False,
                parameters={},
                source="exact",
            )

        for intent, patterns in self._rules:
            if allowed_intents is not None and intent not in allowed_intents:
                continue
            for pattern in patterns:
                if re.fullmatch(pattern, canonical):
                    return Classification(
                        intent=intent,
                        confidence=0.97,
                        requires_response=False,
                        parameters={},
                        source="rule",
                    )

        return None

    def _classify_contextual(
        self,
        original: str,
        normal: str,
        context: Dict[str, object],
    ) -> Optional[Classification]:
        enrolment_state = str(
            context.get("enrolment_state", "")
        ).upper()

        if enrolment_state:
            # Once face enrolment is active, keep all answers inside that
            # workflow rather than allowing them to fall through to the LLM.
            if self._is_enrolment_cancel(normal):
                return Classification(
                    intent="ENROL_FACE_CANCEL",
                    confidence=0.99,
                    requires_response=False,
                    parameters={},
                    source="context",
                )

            parameters: Dict[str, object] = {
                "enrolment_state": enrolment_state,
            }

            if enrolment_state == "WAIT_NAME":
                name = self._extract_name(original)
                parameters.update(
                    {
                        "field": "name",
                        "name": name or "",
                    }
                )

            elif enrolment_state == "WAIT_RELATIONSHIP":
                relationship = self._extract_relationship(normal)
                parameters.update(
                    {
                        "field": "relationship",
                        "relationship": relationship or "",
                    }
                )

            elif enrolment_state == "WAIT_ADDRESS":
                preferred_address = self._extract_preferred_address(
                    original
                )
                parameters.update(
                    {
                        "field": "preferred_address",
                        "preferred_address": preferred_address or "",
                    }
                )

            else:
                parameters.update(
                    {
                        "field": "",
                        "value": original.strip(),
                    }
                )

            return Classification(
                intent="ENROL_FACE_ANSWER",
                confidence=0.98,
                requires_response=False,
                parameters=parameters,
                source="context",
            )

        chess_state = str(
            context.get("chess_state", context.get("chess/state", ""))
        ).upper()
        setup_step = str(
            context.get(
                "chess_setup_step",
                context.get("chess/setup_step", ""),
            )
        ).upper()

        in_setup = chess_state in {"SETUP", "SETTING_UP"} or bool(setup_step)
        if not in_setup:
            return None

        # Chess setup deliberately allows unrelated conversation while waiting
        # for an answer. Explicit commands still escape the workflow.
        command = self.classify_command(original, normal)
        if command is not None:
            return command

        if setup_step in {
            "WAIT_COLOUR",
            "WAIT_COLOR",
            "COLOUR",
            "COLOR",
        }:
            colour = self._extract_colour(original, normal)
            if colour is not None:
                return Classification(
                    intent="CHESS_SETUP_ANSWER",
                    confidence=0.99,
                    requires_response=False,
                    parameters={
                        "field": "colour",
                        "colour": colour,
                    },
                    source="context",
                )

            return None

        if setup_step in {"WAIT_NAME", "NAME"}:
            name = self._extract_name(original)
            if name is not None:
                return Classification(
                    intent="CHESS_SETUP_ANSWER",
                    confidence=0.95,
                    requires_response=False,
                    parameters={
                        "field": "name",
                        "name": name,
                    },
                    source="context",
                )
            return None

        return None

    @staticmethod
    def _normalise(text: str) -> str:
        text = text.lower().replace("’", "'").replace("‘", "'")
        text = re.sub(r"[^a-z0-9'\s-]", " ", text)
        text = text.replace("-", " ")
        text = re.sub(r"\s+", " ", text).strip()
        return text

    @staticmethod
    def _strip_command_framing(text: str) -> str:
        """Strip polite/imperative framing from the start or end."""
        previous = None
        while text != previous:
            previous = text
            text = re.sub(
                r"^(?:(?:hey|ok|okay)\s+)?k9\b[\s,]*",
                "",
                text,
            )
            text = re.sub(
                r"^(?:please\s+|"
                r"i\s+want\s+you\s+to\s+|"
                r"i'?d\s+like\s+you\s+to\s+|"
                r"i\s+would\s+like\s+you\s+to\s+)",
                "",
                text,
            )
            text = re.sub(r"(?:\s+please|\s+now)$", "", text)
            text = text.strip()
        return text

    @classmethod
    def _strip_polite_request(cls, text: str) -> str:
        polite = re.sub(
            r"^(?:(?:hey|ok|okay)\s+)?"
            r"(?:can|could|would|will)\s+you\s+"
            r"(?:please\s+)?",
            "",
            text,
        )
        return cls._strip_command_framing(polite)

    @staticmethod
    def _is_enrolment_cancel(text: str) -> bool:
        patterns = [
            r"\bcancel\b",
            r"\bnever mind\b",
            r"\bnevermind\b",
            r"\bforget it\b",
            r"\bstop enrol(?:ment|ling)\b",
            r"\bstop enrollment\b",
            r"\bstop listening\b",
        ]
        return any(re.search(pattern, text) for pattern in patterns)

    @staticmethod
    def _extract_relationship(text: str) -> Optional[str]:
        has_family = re.search(
            r"\b(?:family|relative|relation)\b",
            text,
        ) is not None
        has_friend = re.search(
            r"\bfriend\b",
            text,
        ) is not None

        if has_family and not has_friend:
            return "family"
        if has_friend and not has_family:
            return "friend"
        return None

    @staticmethod
    def _extract_preferred_address(text: str) -> Optional[str]:
        cleaned = text.strip(" \t\r\n.,!?")

        patterns = [
            r"(?i)^call me\s+(.+)$",
            r"(?i)^address me as\s+(.+)$",
            r"(?i)^you can call me\s+(.+)$",
            r"(?i)^please call me\s+(.+)$",
        ]

        for pattern in patterns:
            match = re.match(pattern, cleaned)
            if match:
                cleaned = match.group(1).strip(" .,!?")
                break

        words = re.findall(r"[A-Za-z][A-Za-z'-]*", cleaned)
        if not (1 <= len(words) <= 4):
            return None

        value = " ".join(words)
        if len(value) > 40:
            return None

        return IntentClassifier._title_name(value)

    @staticmethod
    def _extract_colour(original: str, text: str) -> Optional[str]:
        if "?" in original:
            return None
        if re.match(
            r"^(?:what|why|how|who|where|when|which|do|does|did|"
            r"is|are|can|could|would|should)\b",
            text,
        ):
            return None
        words = text.split()
        if len(words) > 6:
            return None
        has_white = re.search(r"\bwhite\b", text) is not None
        has_black = re.search(r"\bblack\b", text) is not None

        if has_white and not has_black:
            return "WHITE"
        if has_black and not has_white:
            return "BLACK"
        return None

    @staticmethod
    def _extract_name(text: str) -> Optional[str]:
        cleaned = text.strip(" \t\r\n.,!?")

        patterns = [
            r"(?i)\bmy name is\s+([a-z][a-z' -]{0,40})$",
            r"(?i)\bi am\s+([a-z][a-z' -]{0,40})$",
            r"(?i)\bi'm\s+([a-z][a-z' -]{0,40})$",
            r"(?i)\bcall me\s+([a-z][a-z' -]{0,40})$",
        ]

        for pattern in patterns:
            match = re.search(pattern, cleaned)
            if match:
                return IntentClassifier._title_name(match.group(1))

        # A bare short answer such as "Richard" is sensible when K9 has
        # explicitly just asked for a name. Reject question-like answers.
        if "?" not in text:
            words = re.findall(r"[A-Za-z][A-Za-z'-]*", cleaned)
            if 1 <= len(words) <= 3 and len(cleaned) <= 40:
                return IntentClassifier._title_name(" ".join(words))

        return None

    @staticmethod
    def _title_name(name: str) -> str:
        return " ".join(part.capitalize() for part in name.split())
