#!/usr/bin/env python3
"""Google Calendar read/reminder node for K9."""

from datetime import datetime, time as dt_time
from zoneinfo import ZoneInfo

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_srvs.srv import Trigger
from std_msgs.msg import String

from k9_interfaces_pkg.action import SpeakText
from k9_system_pkg import calendar_helper as cal


# Start node and speak reminders on a timer:
# ros2 run k9_system_pkg calendar --ros-args -p check_interval:=60
#
# Ask for today's appointments:
# ros2 service call /get_today_appointments std_srvs/srv/Trigger
#
# Ask for the next appointment:
# ros2 service call /get_next_appointment std_srvs/srv/Trigger


class CalendarNode(Node):
    def __init__(self):
        super().__init__('calendar_node')

        self.declare_parameter('check_interval', 150)
        self.declare_parameter('timezone_name', 'Europe/London')
        self.declare_parameter('speech_priority', 80)
        self.declare_parameter('context_topic', '/calendar/context')
        interval = int(
            self.get_parameter('check_interval').value
        )
        self.timezone_name = str(
            self.get_parameter('timezone_name').value
        )
        self.speech_priority = int(
            self.get_parameter('speech_priority').value
        )
        self.get_logger().info(
            f'Calendar check interval is {interval} seconds.'
        )

        self.timezone = ZoneInfo(self.timezone_name)
        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.context_pub = self.create_publisher(
            String,
            str(self.get_parameter('context_topic').value),
            latched_qos,
        )
        self.tts_client = ActionClient(
            self,
            SpeakText,
            '/voice/speak',
        )
        self.timer = self.create_timer(
            max(1.0, float(interval)),
            self.check_calendar,
        )
        self._initial_timer = self.create_timer(
            0.5,
            self._initial_context_refresh,
        )

        # Services only return text; callers (conversation/handlers) decide
        # whether to speak it.
        self.srv_today = self.create_service(
            Trigger,
            '/get_today_appointments',
            self.get_today_appointments,
        )
        self.srv_next = self.create_service(
            Trigger,
            '/get_next_appointment',
            self.get_next_appointment,
        )

        self.warned_events = set()
        self.get_logger().info('Calendar node started.')

    def _initial_context_refresh(self):
        timer = getattr(self, '_initial_timer', None)
        if timer is not None:
            timer.cancel()
            self._initial_timer = None
        self.check_calendar()

    def parse_event_time(self, value):
        text = str(value).strip()
        if len(text) == 10:
            return datetime.strptime(text, '%Y-%m-%d').replace(
                tzinfo=self.timezone
            )
        if text.endswith('Z'):
            text = text[:-1] + '+00:00'
        parsed = datetime.fromisoformat(text)
        if parsed.tzinfo is None:
            parsed = parsed.replace(tzinfo=self.timezone)
        return parsed.astimezone(self.timezone)

    def _publish_context(self, events, now):
        text = cal.format_two_day_context(
            events,
            now=now,
            timezone_name=self.timezone_name,
        )
        self.context_pub.publish(String(data=text))

    def check_calendar(self):
        self.get_logger().debug('Timer fired - checking calendar...')
        try:
            events = cal.get_upcoming_events(
                max_results=100,
                timezone_name=self.timezone_name,
            )
            now = datetime.now(self.timezone)
            self._publish_context(events, now)
            if not events:
                self.get_logger().debug('No upcoming events found.')
                return
            for summary, start_str in events:
                start_time = self.parse_event_time(start_str)
                time_to_event = (start_time - now).total_seconds()
                event_key = (summary, start_str)
                if 0 < time_to_event < 305 and event_key not in self.warned_events:
                    self.warned_events.add(event_key)
                    minutes = max(1, round(time_to_event / 60))
                    message = (
                        f'You have {summary} in {minutes} minutes.'
                    )
                    self.publish_tts(message)
        except Exception as exc:
            self.get_logger().error(
                f'Error checking calendar: {exc}'
            )

    def publish_tts(self, text):
        if not self.tts_client.server_is_ready():
            self.get_logger().warning(
                'Cannot speak calendar reminder: /voice/speak unavailable'
            )
            return
        goal = SpeakText.Goal()
        goal.text = str(text)
        goal.owner = 'calendar'
        goal.priority = self.speech_priority
        goal.interrupt_lower_priority = False
        goal.clear_lower_priority = False
        future = self.tts_client.send_goal_async(goal)
        future.add_done_callback(self._speech_goal_done)
        self.get_logger().info(f'Calendar reminder queued: {text}')

    def _speech_goal_done(self, future):
        try:
            handle = future.result()
            if handle is None or not handle.accepted:
                self.get_logger().warning(
                    'Calendar reminder speech goal was rejected'
                )
        except Exception as exc:
            self.get_logger().warning(
                f'Calendar reminder speech goal failed: {exc}'
            )

    def get_today_appointments(self, request, response):
        del request
        try:
            now = datetime.now(self.timezone)
            end_of_day = datetime.combine(
                now.date(),
                dt_time(23, 59, 59),
                tzinfo=self.timezone,
            )
            events = cal.get_upcoming_events(
                max_results=20,
                timezone_name=self.timezone_name,
            )
            events_today = [
                (summary, start)
                for summary, start in events
                if self.parse_event_time(start) <= end_of_day
            ]

            if not events_today:
                response.success = True
                response.message = (
                    'You have no meetings for the rest of today.'
                )
            else:
                response.success = True
                response.message = self.format_event_list(events_today)
        except Exception as exc:
            response.success = False
            response.message = (
                f"Error fetching today's appointments: {exc}"
            )
        return response

    def get_next_appointment(self, request, response):
        del request
        try:
            events = cal.get_upcoming_events(
                max_results=1,
                timezone_name=self.timezone_name,
            )
            if not events:
                response.success = True
                response.message = 'You have no upcoming meetings.'
            else:
                summary, start = events[0]
                response.success = True
                response.message = self.format_event(summary, start)
        except Exception as exc:
            response.success = False
            response.message = (
                f'Error fetching next appointment: {exc}'
            )
        return response

    def format_event(self, summary, start):
        text = str(start).strip()
        dt = self.parse_event_time(text)
        if len(text) == 10:
            when = f"on {dt.day} {dt.strftime('%B')}"
        else:
            spoken_time = self._spoken_time(dt)
            now = datetime.now(self.timezone)
            if dt.date() == now.date():
                when = f'at {spoken_time}'
            else:
                when = (
                    f"on {dt.strftime('%A')} at {spoken_time}"
                )
        message = f'You have {summary} {when}'
        if not message.endswith('.'):
            message += '.'
        return message

    @staticmethod
    def _spoken_time(dt):
        hour = dt.hour % 12 or 12
        suffix = 'a.m.' if dt.hour < 12 else 'p.m.'
        if dt.minute == 0:
            return f'{hour} {suffix}'
        return f'{hour}:{dt.minute:02d} {suffix}'

    def format_event_list(self, events):
        return ' '.join(
            self.format_event(summary, start)
            for summary, start in events
        )

    def destroy_node(self):
        try:
            self.tts_client.destroy()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CalendarNode()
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
