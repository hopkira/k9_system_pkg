#!/usr/bin/env python3
"""K9 conversation node: live context, deterministic handlers and local LLM."""

from __future__ import annotations

from datetime import datetime, timezone
import json
import queue
import re
import threading
import time
from typing import Any, Dict, List, Optional, Tuple
import urllib.error
import urllib.request
from zoneinfo import ZoneInfo

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from k9_interfaces_pkg.action import SpeakText
from k9_interfaces_pkg.msg import ChessStatus, RecognisedFaceArray
from k9_interfaces_pkg.srv import (
    GetGardenTasks,
    GetWeatherProfile,
    MemoryForget,
    MemoryRecord,
    MemoryRetrieve,
)
from k9_system_pkg.chess_conversation_context import ChessConversationContext
from k9_system_pkg.conversation_context import (
    ActivitySnapshot,
    BatteryReading,
    BatterySnapshot,
    PersonInteractionMemory,
    build_runtime_context_message,
    deterministic_battery_answer,
    deterministic_local_query,
    deterministic_math_answer,
    deterministic_time_answer,
    describe_activity,
    deterministic_timer_request,
    format_duration,
    format_garden_answer,
    format_health_answer,
    format_internet_answer,
    format_news_answer,
    format_person_interactions,
    format_weather_answer,
    is_repeat_request,
    parse_explicit_memory,
    parse_forget_request,
)


class K9ConversationNode(Node):
    """General conversation node for K9.

    Receives BT-authorised conversation requests. It first tries cheap,
    deterministic handlers for live/time/maths/weather/calendar/garden/
    battery questions, then asks local Ollama with live context and optional
    RAG memory. Responses are published on /conversation/response.
    """

    def __init__(self) -> None:
        super().__init__('k9_conversation')

        # Dynamic authoritative chess context; never stored in LLM history.
        self.chess_context = ChessConversationContext(self)

        # ------------------------------------------------------------------
        # Parameters
        # ------------------------------------------------------------------
        self.declare_parameter('model', 'k9')
        self.declare_parameter(
            'ollama_url',
            'http://127.0.0.1:11434/api/chat',
        )
        self.declare_parameter('accepted_intent', 'GENERAL_CONVERSATION')
        self.declare_parameter('max_history_turns', 8)
        self.declare_parameter('max_person_history_turns', 6)
        self.declare_parameter('max_people_in_memory', 32)
        self.declare_parameter('timezone_name', 'Europe/London')
        self.declare_parameter('service_timeout_seconds', 4.0)
        self.declare_parameter('max_timer_seconds', 86400.0)
        self.declare_parameter('timeout_seconds', 30.0)
        self.declare_parameter('keep_alive', '10m')

        self.model = self._string_parameter('model')
        self.ollama_url = self._string_parameter('ollama_url')
        self.accepted_intent = self._string_parameter('accepted_intent')
        self.max_history_turns = int(
            self.get_parameter('max_history_turns').value
        )
        self.max_person_history_turns = int(
            self.get_parameter('max_person_history_turns').value
        )
        max_people = int(
            self.get_parameter('max_people_in_memory').value
        )
        self.timezone_name = self._string_parameter('timezone_name')
        self.service_timeout_seconds = float(
            self.get_parameter('service_timeout_seconds').value
        )
        self.max_timer_seconds = float(
            self.get_parameter('max_timer_seconds').value
        )
        self.timeout_seconds = float(
            self.get_parameter('timeout_seconds').value
        )
        self.keep_alive = self._string_parameter('keep_alive')

        # ------------------------------------------------------------------
        # ROS interfaces
        # ------------------------------------------------------------------
        self.response_pub = self.create_publisher(
            String,
            '/conversation/response',
            10,
        )
        self.conversation_request_sub = self.create_subscription(
            String,
            '/conversation/request',
            self.conversation_request_callback,
            10,
        )
        self.chess_reaction_response_pub = self.create_publisher(
            String,
            '/conversation/chess_reaction/response',
            10,
        )
        self.chess_reaction_sub = self.create_subscription(
            String,
            '/conversation/chess_reaction/request',
            self.chess_reaction_callback,
            10,
        )
        self.reset_srv = self.create_service(
            Trigger,
            '/conversation/reset',
            self.reset_callback,
        )

        perception_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.face_sub = self.create_subscription(
            RecognisedFaceArray,
            '/k9/perception/recognised_faces',
            self._faces_callback,
            perception_qos,
        )
        self.motor_battery_sub = self.create_subscription(
            BatteryState,
            '/k9/battery/motor',
            lambda msg: self._battery_callback('motor', msg),
            qos_profile_sensor_data,
        )
        self.logic_battery_sub = self.create_subscription(
            BatteryState,
            '/k9/battery/logic',
            lambda msg: self._battery_callback('logic', msg),
            qos_profile_sensor_data,
        )

        # Live BT / activity / health / internet / calendar context.
        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.activity_sub = self.create_subscription(
            String,
            '/interaction/activity',
            self._interaction_activity_callback,
            10,
        )
        self.audio_state_sub = self.create_subscription(
            String,
            '/audio/effective_state',
            self._audio_effective_state_callback,
            10,
        )
        self.follow_state_sub = self.create_subscription(
            String,
            '/k9/follow/state',
            self._follow_state_callback,
            10,
        )
        self.chess_status_sub = self.create_subscription(
            ChessStatus,
            '/chess/status',
            self._chess_status_callback,
            latched_qos,
        )
        self.internet_sub = self.create_subscription(
            Bool,
            '/system/internet_available',
            self._internet_callback,
            latched_qos,
        )
        self.health_sub = self.create_subscription(
            String,
            '/system/health',
            self._health_callback,
            latched_qos,
        )
        self.calendar_context_sub = self.create_subscription(
            String,
            '/calendar/context',
            self._calendar_context_callback,
            latched_qos,
        )
        self.news_sub = self.create_subscription(
            String,
            '/news/briefing',
            self._news_callback,
            latched_qos,
        )

        # Local service clients used by deterministic handlers.
        self.weather_client = self.create_client(
            GetWeatherProfile,
            '/get_weather_profile',
        )
        self.calendar_today_client = self.create_client(
            Trigger,
            '/get_today_appointments',
        )
        self.calendar_next_client = self.create_client(
            Trigger,
            '/get_next_appointment',
        )
        self.garden_client = self.create_client(
            GetGardenTasks,
            '/get_tasks',
        )
        self.memory_record_client = self.create_client(
            MemoryRecord,
            '/memory/record',
        )
        self.memory_retrieve_client = self.create_client(
            MemoryRetrieve,
            '/memory/retrieve',
        )
        self.memory_forget_client = self.create_client(
            MemoryForget,
            '/memory/forget',
        )
        self.timer_speech_client = ActionClient(
            self,
            SpeakText,
            '/voice/speak',
        )

        # ------------------------------------------------------------------
        # Conversation state
        # ------------------------------------------------------------------
        self.history: List[Dict[str, str]] = []
        self.history_lock = threading.Lock()
        self.session_id = 1
        self._session_speaker: Optional[Dict[str, str]] = None
        self.last_response = ''
        self._pending_timers = set()
        self._pending_timers_lock = threading.Lock()
        self.person_memory = PersonInteractionMemory(
            max_turns_per_person=self.max_person_history_turns,
            max_people=max_people,
        )

        self._faces_lock = threading.Lock()
        self._visible_faces: Dict[int, Dict[str, object]] = {}
        self._battery_lock = threading.Lock()
        self._battery_readings: Dict[str, Tuple[BatteryReading, float]] = {}

        self._live_context_lock = threading.Lock()
        self._interaction_activity = 'IDLE'
        self._audio_effective_state = 'UNKNOWN'
        self._follow_state = 'IDLE'
        self._chess_state = 'IDLE'
        self._chess_active = False
        self._internet_available: Optional[bool] = None
        self._health_snapshot_data: Optional[Dict[str, object]] = None
        self._health_snapshot_at = 0.0
        self._calendar_context_text = ''
        self._calendar_context_at = 0.0
        self._news_snapshot: Optional[Dict[str, object]] = None
        self._news_snapshot_at = 0.0

        # Do not perform the Ollama HTTP request directly in the ROS
        # subscription callback. A worker thread prevents generation from
        # blocking ROS callbacks.
        self.request_queue: queue.Queue = queue.Queue(maxsize=5)
        self.stop_event = threading.Event()
        self.worker = threading.Thread(
            target=self.conversation_worker,
            daemon=True,
        )
        self.worker.start()

        self.get_logger().info(
            'K9 conversation node ready '
            f'(model={self.model}, '
            f'intent={self.accepted_intent}, '
            f'history={self.max_history_turns} turns, '
            f'person_history={self.max_person_history_turns} turns, '
            f'tz={self.timezone_name})'
        )

    def _string_parameter(self, name: str) -> str:
        return str(self.get_parameter(name).value)

    # ----------------------------------------------------------------------
    # Perception / battery callbacks
    # ----------------------------------------------------------------------

    def _faces_callback(self, msg: RecognisedFaceArray) -> None:
        faces: Dict[int, Dict[str, object]] = {}
        for face in msg.faces:
            track_id = int(face.track_id)
            recognised = bool(face.recognised)
            faces[track_id] = {
                'recognised': recognised,
                'identity': (
                    str(face.identity).strip() if recognised else ''
                ),
                'relationship': (
                    str(face.relationship).strip().lower()
                    if recognised else ''
                ),
                'preferred_address': (
                    str(face.preferred_address).strip()
                    if recognised else ''
                ),
            }
        with self._faces_lock:
            self._visible_faces = faces

    def _battery_callback(self, name: str, msg: BatteryState) -> None:
        reading = BatteryReading(
            voltage=float(msg.voltage),
            percentage=float(msg.percentage),
            present=bool(msg.present),
            status=int(msg.power_supply_status),
        )
        with self._battery_lock:
            self._battery_readings[name] = (reading, time.monotonic())

    def _battery_snapshot(self, max_age_seconds: float = 30.0) -> BatterySnapshot:
        now = time.monotonic()
        with self._battery_lock:
            readings = dict(self._battery_readings)
        motor = None
        logic = None
        for name, value in readings.items():
            reading, received_at = value
            if now - received_at > max_age_seconds:
                continue
            if name == 'motor':
                motor = reading
            elif name == 'logic':
                logic = reading
        return BatterySnapshot(motor=motor, logic=logic)

    def _interaction_activity_callback(self, msg: String) -> None:
        value = str(msg.data).strip().upper() or 'IDLE'
        with self._live_context_lock:
            self._interaction_activity = value

    def _audio_effective_state_callback(self, msg: String) -> None:
        value = str(msg.data).strip().upper() or 'UNKNOWN'
        with self._live_context_lock:
            self._audio_effective_state = value

    def _follow_state_callback(self, msg: String) -> None:
        value = str(msg.data).strip().upper() or 'IDLE'
        with self._live_context_lock:
            self._follow_state = value

    def _chess_status_callback(self, msg: ChessStatus) -> None:
        state = str(msg.state).strip().upper() or 'IDLE'
        with self._live_context_lock:
            self._chess_state = state
            self._chess_active = bool(msg.game_active)

    def _internet_callback(self, msg: Bool) -> None:
        with self._live_context_lock:
            self._internet_available = bool(msg.data)

    def _health_callback(self, msg: String) -> None:
        try:
            payload = json.loads(str(msg.data))
        except (TypeError, ValueError):
            return
        if not isinstance(payload, dict):
            return
        with self._live_context_lock:
            self._health_snapshot_data = payload
            self._health_snapshot_at = time.monotonic()

    def _calendar_context_callback(self, msg: String) -> None:
        text = ' '.join(str(msg.data).split())
        if not text:
            return
        with self._live_context_lock:
            self._calendar_context_text = text
            self._calendar_context_at = time.monotonic()

    def _news_callback(self, msg: String) -> None:
        try:
            payload = json.loads(str(msg.data))
        except (TypeError, ValueError):
            return
        if not isinstance(payload, dict):
            return
        with self._live_context_lock:
            self._news_snapshot = payload
            self._news_snapshot_at = time.monotonic()

    def _activity_snapshot(self) -> ActivitySnapshot:
        with self._live_context_lock:
            return ActivitySnapshot(
                audio_state=self._audio_effective_state,
                activity=self._interaction_activity,
                follow_state=self._follow_state,
                chess_state=self._chess_state,
                chess_active=self._chess_active,
            )

    def _internet_snapshot(self) -> Optional[bool]:
        with self._live_context_lock:
            return self._internet_available

    def _health_snapshot(self) -> Optional[Dict[str, object]]:
        with self._live_context_lock:
            if self._health_snapshot_data is None:
                return None
            if time.monotonic() - self._health_snapshot_at > 15.0:
                return None
            return dict(self._health_snapshot_data)

    def _calendar_context_snapshot(self) -> str:
        with self._live_context_lock:
            if not self._calendar_context_text:
                return ''
            if time.monotonic() - self._calendar_context_at > 600.0:
                return ''
            return self._calendar_context_text

    def _news_snapshot_value(self) -> Optional[Dict[str, object]]:
        with self._live_context_lock:
            if self._news_snapshot is None:
                return None
            if time.monotonic() - self._news_snapshot_at > 7200.0:
                return None
            return dict(self._news_snapshot)

    def _visible_people(self) -> List[Dict[str, str]]:
        with self._faces_lock:
            faces = list(self._visible_faces.values())
        people: List[Dict[str, str]] = []
        for face in faces:
            if not face.get('recognised'):
                continue
            identity = str(face.get('identity', '')).strip()
            if not identity:
                continue
            people.append(
                {
                    'identity': identity,
                    'relationship': str(face.get('relationship', '')),
                    'preferred_address': str(
                        face.get('preferred_address', '')
                    ),
                }
            )
        return people

    def _prepare_session_context(
        self,
    ) -> Tuple[Optional[Dict[str, str]], List[Dict[str, str]]]:
        """Choose the active speaker and switch session if the person changes."""
        visible = self._visible_people()
        known: Dict[str, Dict[str, str]] = {}
        for person in visible:
            known.setdefault(person['identity'], person)

        with self.history_lock:
            current = self._session_speaker
            chosen: Optional[Dict[str, str]] = None
            if len(known) == 1:
                chosen = next(iter(known.values()))
            elif len(known) > 1:
                if current and current.get('identity') in known:
                    chosen = known[current['identity']]
            elif current is not None:
                # The speaker may look away from the camera during a
                # conversation; keep the latched speaker for this session.
                chosen = current

            current_identity = (
                current.get('identity') if current else None
            )
            chosen_identity = chosen.get('identity') if chosen else None
            if chosen_identity != current_identity:
                self._session_speaker = chosen
                self.session_id += 1
                self.history.clear()
                self.last_response = ''
            elif chosen is not None:
                self._session_speaker = chosen

        return chosen, visible

    # ----------------------------------------------------------------------
    # ROS callbacks
    # ----------------------------------------------------------------------

    def conversation_request_callback(self, msg: String):
        """Receive one BT-authorised conversation request."""
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warning('Malformed /conversation/request JSON')
            return

        text = str(payload.get('text', '')).strip()
        if not text:
            self.get_logger().warning('Conversation request has empty text')
            return

        rag_context = str(payload.get('rag_context', '')).strip()
        rag_source = str(payload.get('rag_source', '')).strip()
        try:
            rag_score = float(payload.get('rag_score', 0.0) or 0.0)
        except (TypeError, ValueError):
            rag_score = 0.0

        self.get_logger().info(
            f'Conversation request: "{text}" '
            f'RAG={"yes" if rag_context else "no"}'
        )

        try:
            self.request_queue.put_nowait(
                {
                    'kind': 'conversation',
                    'text': text,
                    'request_id': '',
                    'rag_context': rag_context,
                    'rag_source': rag_source,
                    'rag_score': rag_score,
                }
            )
        except queue.Full:
            self.get_logger().warning(
                'Conversation request queue full; dropping utterance'
            )
            self.publish_conversation_fallback()

    def publish_conversation_fallback(self) -> None:
        msg = String()
        msg.data = 'Apologies. I was unable to formulate a response.'
        self.response_pub.publish(msg)

    def chess_reaction_callback(self, msg: String):
        """Queue one autonomous chess event reaction.

        This path is separate from normal conversation history.
        """
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warning('Malformed chess reaction request')
            return

        request_id = str(payload.get('request_id', '')).strip()
        prompt = str(payload.get('prompt', '')).strip()
        if not request_id or not prompt:
            self.get_logger().warning('Incomplete chess reaction request')
            return

        try:
            self.request_queue.put_nowait(
                {
                    'kind': 'chess_reaction',
                    'text': prompt,
                    'request_id': request_id,
                }
            )
        except queue.Full:
            self.get_logger().warning(
                'Conversation request queue full; '
                'chess reaction will use BT fallback'
            )

    def reset_callback(self, request, response):
        """Clear the current session but keep per-person recent interactions."""
        del request
        with self.history_lock:
            self.history.clear()
            self._session_speaker = None
            self.session_id += 1
            self.last_response = ''
        response.success = True
        response.message = 'Conversation history cleared'
        self.get_logger().info(
            'Conversation session cleared; per-person recent interactions '
            'retained in memory'
        )
        return response

    # ----------------------------------------------------------------------
    # Conversation worker
    # ----------------------------------------------------------------------

    def trim_incomplete_final_sentence(self, text: str) -> str:
        """Remove an incomplete final sentence from a truncated LLM response.

        Only trims when at least one complete sentence already exists, so a
        short response without terminal punctuation is not discarded entirely.
        """
        text = text.strip()
        if not text:
            return text

        matches = list(
            re.finditer(r'[.!?](?:["\'”’)\]]*)', text)
        )
        if not matches:
            return text

        last_complete_end = matches[-1].end()
        if not text[last_complete_end:].strip():
            return text
        return text[:last_complete_end].rstrip()

    def conversation_worker(self):
        """Serial worker for LLM requests to keep history ordering correct."""
        while not self.stop_event.is_set():
            try:
                item = self.request_queue.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                if isinstance(item, str):
                    self.process_utterance(item)
                else:
                    kind = str(item.get('kind', 'conversation'))
                    text = str(item.get('text', ''))
                    request_id = str(item.get('request_id', ''))
                    if kind == 'chess_reaction':
                        self.process_chess_reaction(text, request_id)
                    else:
                        self.process_utterance(
                            text,
                            rag_context=str(
                                item.get('rag_context', '')
                            ).strip(),
                            rag_source=str(
                                item.get('rag_source', '')
                            ).strip(),
                            rag_score=float(
                                item.get('rag_score', 0.0) or 0.0
                            ),
                        )
            except Exception as exc:
                self.get_logger().error(
                    f'Unexpected conversation error: {exc}'
                )
                if (
                    isinstance(item, str)
                    or (
                        isinstance(item, dict)
                        and item.get('kind', 'conversation') == 'conversation'
                    )
                ):
                    self.publish_conversation_fallback()
            finally:
                self.request_queue.task_done()

    def process_utterance(
        self,
        text: str,
        *,
        rag_context: str = '',
        rag_source: str = '',
        rag_score: float = 0.0,
    ):
        """Answer one utterance, using deterministic handlers before Ollama."""
        speaker, visible_people = self._prepare_session_context()
        now = datetime.now(timezone.utc)
        battery = self._battery_snapshot()

        explicit_memory = parse_explicit_memory(text)
        if explicit_memory is not None:
            response_text = self._handle_memory_request(
                explicit_memory,
                speaker=speaker,
                now=now,
            )
            self._finish_turn(
                text,
                response_text,
                speaker=speaker,
                now=now,
                source='deterministic',
            )
            return

        forget_request = parse_forget_request(text)
        if forget_request is not None:
            response_text = self._handle_forget_request(
                forget_request,
                speaker=speaker,
            )
            self._publish_response(response_text, source='deterministic')
            return

        response_text = self._deterministic_response(
            text,
            now=now,
            battery=battery,
        )
        if response_text is not None:
            self._finish_turn(
                text,
                response_text,
                speaker=speaker,
                now=now,
                source='deterministic',
            )
            return

        memory_context = self._retrieve_memory_context(text, speaker)

        with self.history_lock:
            messages = list(self.history)
            system_messages = [
                {
                    'role': 'system',
                    'content': build_runtime_context_message(
                        now,
                        timezone_name=self.timezone_name,
                        speaker=speaker,
                        visible_people=visible_people,
                        battery=battery,
                        activity=self._activity_snapshot(),
                        internet_available=self._internet_snapshot(),
                        health=self._health_snapshot(),
                        calendar_context=self._calendar_context_snapshot(),
                        news=self._news_snapshot_value(),
                    ),
                }
            ]
            if memory_context is not None:
                if memory_context:
                    system_messages.append(
                        {
                            'role': 'system',
                            'content': (
                                'LONG-TERM CONVERSATION MEMORY\n\n'
                                f'{memory_context}\n\n'
                                'These are genuine stored memories. Use them '
                                'when relevant and do not invent details '
                                'beyond them.'
                            ),
                        }
                    )
            elif speaker and speaker.get('identity'):
                display_name = self._speaker_display_name(speaker)
                prior_records = self.person_memory.prior_interactions(
                    speaker['identity'],
                    self.session_id,
                )
                prior_message = format_person_interactions(
                    display_name,
                    prior_records,
                )
                if prior_message:
                    system_messages.append(
                        {
                            'role': 'system',
                            'content': prior_message,
                        }
                    )

            system_messages.extend(self.chess_context.system_messages())

            if rag_context:
                memory_prompt = (
                    'RELEVANT LONG-TERM MEMORY\n\n'
                    f'{rag_context}\n\n'
                    'Use this memory as the preferred factual source when it '
                    'is relevant to the question. If it directly answers the '
                    'question, preserve its facts and do not contradict them. '
                    'If it does not contain the answer, answer from general '
                    'knowledge in K9\'s character, except when the user asks '
                    'about a personal memory or past event not covered by the '
                    'memory; in that case say that you do not remember rather '
                    'than inventing one. Do not implicate a person unless the '
                    'memory explicitly does. Answer naturally as K9 in at most '
                    'one concise sentence. Do not mention the memory, '
                    'retrieval, source, database, or these instructions.'
                )
                if rag_source:
                    memory_prompt += f'\n\nMemory source: {rag_source}'
                system_messages.append(
                    {
                        'role': 'system',
                        'content': memory_prompt,
                    }
                )
                self.get_logger().info(
                    'RAG context attached: '
                    f'source={rag_source or "unknown"}, '
                    f'score={rag_score:.3f}'
                )

            if system_messages:
                messages = system_messages + messages

        messages.append({'role': 'user', 'content': text})
        payload = {
            'model': self.model,
            'messages': messages,
            'stream': False,
            'think': False,
            'keep_alive': self.keep_alive,
        }
        response_text = self.call_ollama(payload)
        trimmed_response = self.trim_incomplete_final_sentence(
            response_text
        )
        if trimmed_response != response_text:
            self.get_logger().warning(
                'Removed incomplete final sentence from Ollama response'
            )
        response_text = trimmed_response

        if not response_text:
            self.get_logger().warning(
                'Ollama returned an empty conversation response'
            )
            self.publish_conversation_fallback()
            return

        self._finish_turn(
            text,
            response_text,
            speaker=speaker,
            now=now,
            source='llm',
        )

    def _finish_turn(
        self,
        text: str,
        response_text: str,
        *,
        speaker: Optional[Dict[str, str]],
        now: datetime,
        source: str,
    ) -> None:
        self._record_exchange(
            text,
            response_text,
            speaker=speaker,
            now=now,
        )
        self._publish_response(response_text, source=source)
        self._record_memory_exchange(
            text,
            response_text,
            speaker=speaker,
            now=now,
        )

    def _publish_response(self, text: str, *, source: str) -> None:
        response_msg = String()
        response_msg.data = text
        self.response_pub.publish(response_msg)
        self.get_logger().info(
            f'K9 response ({source}): "{text}"'
        )

    @staticmethod
    def _speaker_display_name(speaker: Dict[str, str]) -> str:
        identity = str(speaker.get('identity', '')).strip()
        relationship = str(speaker.get('relationship', '')).strip().lower()
        preferred = str(speaker.get('preferred_address', '')).strip()
        if relationship == 'family' and preferred:
            return preferred
        return identity

    def _record_exchange(
        self,
        text: str,
        response_text: str,
        *,
        speaker: Optional[Dict[str, str]],
        now: datetime,
    ) -> None:
        local_now = now.astimezone(
            self._local_timezone()
        )
        timestamp = local_now.strftime('%Y-%m-%d %H:%M')
        with self.history_lock:
            self.history.append({'role': 'user', 'content': text})
            self.history.append(
                {'role': 'assistant', 'content': response_text}
            )
            self.trim_history()
            session_id = self.session_id
            self.last_response = response_text
        identity = (
            str(speaker.get('identity', '')).strip()
            if speaker else ''
        )
        if identity:
            self.person_memory.record(
                identity,
                session_id,
                timestamp,
                text,
                response_text,
            )

    def _local_timezone(self):
        return ZoneInfo(self.timezone_name)

    def _session_id_string(self) -> str:
        with self.history_lock:
            return str(self.session_id)

    def _local_iso_timestamp(self, now: datetime) -> str:
        return now.astimezone(self._local_timezone()).isoformat(
            timespec='seconds'
        )

    # ----------------------------------------------------------------------
    # Persistent memory service
    # ----------------------------------------------------------------------

    def _memory_record(
        self,
        request: MemoryRecord.Request,
    ) -> Optional[MemoryRecord.Response]:
        return self._call_service(
            self.memory_record_client,
            request,
            timeout=self.service_timeout_seconds,
        )

    def _retrieve_memory_context(
        self,
        text: str,
        speaker: Optional[Dict[str, str]],
    ) -> Optional[str]:
        request = MemoryRetrieve.Request()
        request.query = text
        request.person_id = (
            str(speaker.get('identity', '')).strip()
            if speaker else ''
        )
        request.session_id = self._session_id_string()
        request.max_results = 5
        response = self._call_service(
            self.memory_retrieve_client,
            request,
            timeout=self.service_timeout_seconds,
        )
        if response is None:
            self.get_logger().debug(
                'Memory retrieval unavailable; using local session only'
            )
            return None
        if not response.success:
            self.get_logger().warning(
                f'Memory retrieval failed: {response.error}'
            )
            return None
        return str(response.context_text).strip()

    def _record_memory_exchange(
        self,
        text: str,
        response_text: str,
        *,
        speaker: Optional[Dict[str, str]],
        now: datetime,
    ) -> None:
        request = MemoryRecord.Request()
        request.kind = 'exchange'
        request.person_id = (
            str(speaker.get('identity', '')).strip()
            if speaker else ''
        )
        request.session_id = self._session_id_string()
        request.user_text = text
        request.assistant_text = response_text
        request.timestamp = self._local_iso_timestamp(now)
        request.source = 'conversation'
        response = self._memory_record(request)
        if response is None:
            self.get_logger().warning(
                'Could not persist exchange: /memory/record unavailable'
            )
            return
        if not response.success:
            self.get_logger().warning(
                f'Could not persist exchange: {response.message}'
            )

    def _handle_memory_request(
        self,
        memory: Dict[str, str],
        *,
        speaker: Optional[Dict[str, str]],
        now: datetime,
    ) -> str:
        person_id = (
            str(speaker.get('identity', '')).strip()
            if speaker else ''
        )
        subject_type = 'person'
        subject_id = person_id or 'unknown'
        request = MemoryRecord.Request()
        request.kind = 'fact'
        request.person_id = person_id
        request.session_id = self._session_id_string()
        request.timestamp = self._local_iso_timestamp(now)
        request.subject_type = subject_type
        request.subject_id = subject_id
        request.predicate = str(memory.get('predicate', ''))
        request.value_json = json.dumps(
            str(memory.get('value', '')),
            ensure_ascii=False,
        )
        request.confidence = 1.0
        request.source = 'conversation_explicit'
        response = self._memory_record(request)
        if response is not None and response.success:
            return 'Affirmative. I will remember that.'
        if response is not None:
            self.get_logger().warning(
                f'Memory record failed: {response.message}'
            )
        return 'Negative. I could not save that memory at present.'

    def _handle_forget_request(
        self,
        forget_request: Dict[str, str],
        *,
        speaker: Optional[Dict[str, str]],
    ) -> str:
        scope = str(forget_request.get('scope', ''))
        person_id = (
            str(speaker.get('identity', '')).strip()
            if speaker else ''
        )
        request = MemoryForget.Request()
        request.person_id = person_id
        if scope == 'person':
            if not person_id:
                return (
                    'Negative. I cannot tell whose memories to forget '
                    'because I do not recognise you.'
                )
            request.delete_all_for_person = True
        elif scope == 'last_exchange':
            request.delete_last_exchange = True
        else:
            return 'Negative. I do not know what memory to forget.'

        response = self._call_service(
            self.memory_forget_client,
            request,
            timeout=self.service_timeout_seconds,
        )
        if response is None or not response.success:
            if response is not None:
                self.get_logger().warning(
                    f'Memory forget failed: {response.message}'
                )
            return 'Negative. I could not clear that memory at present.'

        with self.history_lock:
            if scope == 'person':
                self.person_memory.forget(person_id)
                self.history.clear()
                self.session_id += 1
                self.last_response = ''
            elif scope == 'last_exchange':
                if person_id:
                    self.person_memory.forget_last(person_id)
                if len(self.history) >= 2:
                    del self.history[-2:]
                self.last_response = ''
        if scope == 'person':
            return 'Affirmative. I have forgotten my stored memories about you.'
        return 'Affirmative. I have forgotten the last exchange.'

    # ----------------------------------------------------------------------
    # Deterministic handlers
    # ----------------------------------------------------------------------

    def _deterministic_response(
        self,
        text: str,
        *,
        now: datetime,
        battery: BatterySnapshot,
    ) -> Optional[str]:
        if is_repeat_request(text):
            with self.history_lock:
                last = self.last_response
            if last:
                return last
            return 'I have not said anything yet.'

        response = deterministic_time_answer(
            text,
            now,
            self.timezone_name,
        )
        if response is not None:
            return response

        response = deterministic_math_answer(text)
        if response is not None:
            return response

        timer_request = deterministic_timer_request(text)
        if timer_request is not None:
            return self._handle_timer_request(timer_request)

        local_request = deterministic_local_query(text)
        if local_request is None:
            return None

        kind = str(local_request.get('kind', ''))
        if kind == 'battery':
            return deterministic_battery_answer(
                battery,
                str(local_request.get('aspect', 'level')),
            )
        if kind == 'activity':
            return (
                'I am ' + describe_activity(self._activity_snapshot()) + '.'
            )
        if kind == 'internet':
            return format_internet_answer(self._internet_snapshot())
        if kind == 'news':
            return format_news_answer(
                self._news_snapshot_value(),
                str(local_request.get('aspect', 'general')),
            )
        if kind == 'health':
            return format_health_answer(
                self._health_snapshot(),
                str(local_request.get('aspect', 'general')),
            )
        if kind == 'weather':
            return self._handle_weather(local_request, now)
        if kind == 'calendar':
            return self._handle_calendar(local_request)
        if kind == 'garden':
            return self._handle_garden()
        return None

    def _handle_timer_request(
        self,
        timer_request: Dict[str, object],
    ) -> str:
        seconds = float(timer_request.get('seconds', 0.0))
        note = str(timer_request.get('note', '')).strip()
        if seconds < 1.0:
            return 'I cannot set a timer for less than one second.'
        if seconds > self.max_timer_seconds:
            hours = int(self.max_timer_seconds // 3600)
            return f'I can only set timers up to {hours} hours.'
        duration = format_duration(seconds)
        reminder = (
            f'Reminder: {note}.' if note else 'Your timer has finished.'
        )
        self._schedule_reminder(seconds, reminder)
        if note:
            return (
                f'Affirmative. I will remind you about {note} '
                f'in {duration}.'
            )
        return f'Affirmative. I will set a timer for {duration}.'

    def _schedule_reminder(self, seconds: float, message: str) -> None:
        holder: Dict[str, Any] = {}

        def fire() -> None:
            timer = holder.get('timer')
            if timer is not None:
                timer.cancel()
                with self._pending_timers_lock:
                    self._pending_timers.discard(timer)
            self._speak_reminder(message)

        timer = self.create_timer(float(seconds), fire)
        holder['timer'] = timer
        with self._pending_timers_lock:
            self._pending_timers.add(timer)

    def _speak_reminder(self, message: str) -> None:
        if not self.timer_speech_client.server_is_ready():
            self.get_logger().warning(
                'Timer elapsed but /voice/speak is unavailable'
            )
            return
        goal = SpeakText.Goal()
        goal.text = message
        goal.owner = 'timer'
        goal.priority = 100
        goal.interrupt_lower_priority = False
        goal.clear_lower_priority = False
        future = self.timer_speech_client.send_goal_async(goal)
        future.add_done_callback(self._reminder_goal_done)
        self.get_logger().info(f'Timer reminder queued: {message}')

    def _reminder_goal_done(self, future) -> None:
        try:
            handle = future.result()
            if handle is None or not handle.accepted:
                self.get_logger().warning(
                    'Timer reminder speech goal was rejected'
                )
        except Exception as exc:
            self.get_logger().warning(
                f'Timer reminder speech goal failed: {exc}'
            )

    def _call_service(
        self,
        client: Any,
        request: Any,
        timeout: Optional[float] = None,
    ) -> Any:
        timeout = (
            self.service_timeout_seconds
            if timeout is None
            else timeout
        )
        if not client.service_is_ready():
            try:
                client.wait_for_service(timeout_sec=0.5)
            except Exception:
                pass
        if not client.service_is_ready():
            return None
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() >= deadline:
                future.cancel()
                return None
            time.sleep(0.02)
        try:
            return future.result()
        except Exception as exc:
            self.get_logger().warning(
                f'Service call failed: {exc}'
            )
            return None

    def _handle_weather(
        self,
        local_request: Dict[str, object],
        now: datetime,
    ) -> str:
        tomorrow = local_request.get('day') == 'tomorrow'
        place = local_request.get('place')
        if place:
            return f'I do not have a forecast for {place}.'

        request = GetWeatherProfile.Request()
        request.location = str(local_request.get('location', 'home'))
        response = self._call_service(self.weather_client, request)
        if response is None:
            if tomorrow:
                return 'I cannot check tomorrow\'s forecast at present.'
            return 'I cannot check the weather at present.'
        return format_weather_answer(
            local_request,
            response,
            now,
            self.timezone_name,
        )

    def _handle_calendar(
        self,
        local_request: Dict[str, object],
    ) -> str:
        which = str(local_request.get('which', 'today'))
        if which == 'next':
            client = self.calendar_next_client
        else:
            client = self.calendar_today_client
        response = self._call_service(client, Trigger.Request())
        if response is None:
            return 'I cannot reach your calendar service at present.'
        if not response.success:
            self.get_logger().warning(
                f'Calendar service reported failure: {response.message}'
            )
            return 'I could not retrieve your calendar at present.'
        message = str(response.message).strip()
        if not message:
            return 'Your calendar returned no information.'
        if not message.endswith(('.', '!', '?')):
            message += '.'
        return message

    def _handle_garden(self) -> str:
        response = self._call_service(
            self.garden_client,
            GetGardenTasks.Request(),
        )
        if response is None:
            return 'I cannot reach the garden task service at present.'
        return format_garden_answer(list(response.summaries))

    # ----------------------------------------------------------------------
    # Ollama
    # ----------------------------------------------------------------------

    def process_chess_reaction(
        self,
        prompt: str,
        request_id: str,
    ):
        """Generate one K9-style chess reaction without history."""
        payload = {
            'model': self.model,
            'messages': [
                {
                    'role': 'user',
                    'content': prompt,
                }
            ],
            'stream': False,
            'think': False,
            'keep_alive': self.keep_alive,
        }
        response_text = self.call_ollama(payload)
        response = String()
        response.data = json.dumps(
            {
                'request_id': request_id,
                'text': response_text,
            },
            separators=(',', ':'),
        )
        self.chess_reaction_response_pub.publish(response)
        if response_text:
            self.get_logger().info(f'Chess reaction: "{response_text}"')
        else:
            self.get_logger().warning(
                'Ollama returned an empty chess reaction; '
                'BT will use its deterministic fallback'
            )

    def call_ollama(self, payload: dict) -> str:
        """Call the local Ollama chat API and log detailed timing."""
        data = json.dumps(payload).encode('utf-8')
        request = urllib.request.Request(
            self.ollama_url,
            data=data,
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        request_started = time.perf_counter()
        try:
            with urllib.request.urlopen(
                request,
                timeout=self.timeout_seconds,
            ) as response:
                body = response.read().decode('utf-8')
        except urllib.error.HTTPError as exc:
            try:
                body = exc.read().decode('utf-8')
            except Exception:
                body = ''
            elapsed = time.perf_counter() - request_started
            self.get_logger().error(
                f'Ollama HTTP error {exc.code} '
                f'after {elapsed:.3f}s: {body}'
            )
            return ''
        except urllib.error.URLError as exc:
            elapsed = time.perf_counter() - request_started
            self.get_logger().error(
                f'Cannot contact Ollama after '
                f'{elapsed:.3f}s: {exc.reason}'
            )
            return ''
        except TimeoutError:
            elapsed = time.perf_counter() - request_started
            self.get_logger().error(
                f'Ollama request timed out after {elapsed:.3f}s'
            )
            return ''
        wall_seconds = time.perf_counter() - request_started
        try:
            result = json.loads(body)
        except json.JSONDecodeError as exc:
            self.get_logger().error(f'Invalid JSON from Ollama: {exc}')
            return ''

        # Ollama reports durations in nanoseconds.
        def ns_to_seconds(value) -> float:
            try:
                return float(value or 0) / 1_000_000_000.0
            except (TypeError, ValueError):
                return 0.0

        total_seconds = ns_to_seconds(result.get('total_duration'))
        load_seconds = ns_to_seconds(result.get('load_duration'))
        prompt_seconds = ns_to_seconds(
            result.get('prompt_eval_duration')
        )
        generation_seconds = ns_to_seconds(
            result.get('eval_duration')
        )
        prompt_tokens = int(result.get('prompt_eval_count') or 0)
        generated_tokens = int(result.get('eval_count') or 0)
        prompt_rate = (
            prompt_tokens / prompt_seconds
            if prompt_seconds > 0.0 else 0.0
        )
        generation_rate = (
            generated_tokens / generation_seconds
            if generation_seconds > 0.0 else 0.0
        )
        external_overhead = max(0.0, wall_seconds - total_seconds)
        self.get_logger().info(
            'Ollama timing: '
            f'wall={wall_seconds:.3f}s, '
            f'total={total_seconds:.3f}s, '
            f'load={load_seconds:.3f}s, '
            f'prompt={prompt_seconds:.3f}s '
            f'({prompt_tokens} tok, '
            f'{prompt_rate:.1f} tok/s), '
            f'generate={generation_seconds:.3f}s '
            f'({generated_tokens} tok, '
            f'{generation_rate:.1f} tok/s), '
            f'overhead={external_overhead:.3f}s'
        )
        message = result.get('message', {})
        return message.get('content', '').strip()

    # ----------------------------------------------------------------------
    # History
    # ----------------------------------------------------------------------

    def trim_history(self):
        """Keep at most max_history_turns user/assistant exchanges."""
        max_messages = self.max_history_turns * 2
        if max_messages <= 0:
            self.history.clear()
            return
        if len(self.history) > max_messages:
            self.history = self.history[-max_messages:]

    # ----------------------------------------------------------------------
    # Shutdown
    # ----------------------------------------------------------------------

    def destroy_node(self):
        self.stop_event.set()
        with self._pending_timers_lock:
            timers = list(self._pending_timers)
            self._pending_timers.clear()
        for timer in timers:
            try:
                timer.cancel()
            except Exception:
                pass
        try:
            self.timer_speech_client.destroy()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = K9ConversationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
