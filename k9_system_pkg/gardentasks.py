#!/usr/bin/env python3
"""Garden and pond task recommendations driven by today's weather."""

import csv
from datetime import datetime
import os
import threading
from zoneinfo import ZoneInfo

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from k9_interfaces_pkg.srv import GetGardenTasks, GetWeatherProfile


def to_int_or_none(value):
    try:
        return int(value) if str(value).strip() else None
    except ValueError:
        return None


class WeatherClientBridge:
    """Call the weather service without blocking this node's executor."""

    def __init__(self, timeout_sec=4.0):
        self.timeout_sec = float(timeout_sec)
        # The process was started with launch's ``__node:=garden`` remap.
        # Do not let global arguments rename this helper node to "garden"
        # as well, and skip a second rosout publisher for the helper.
        self.node = rclpy.create_node(
            'garden_weather_client',
            use_global_arguments=False,
            enable_rosout=False,
        )
        self.client = self.node.create_client(
            GetWeatherProfile,
            '/get_weather_profile',
        )
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self._closed = False
        self._thread = threading.Thread(
            target=self._spin,
            daemon=True,
        )
        self._thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:
            pass

    def call_home_weather(self):
        if not self.client.wait_for_service(timeout_sec=1.0):
            return None
        request = GetWeatherProfile.Request()
        request.location = 'home'
        future = self.client.call_async(request)
        event = threading.Event()

        def _done(_future):
            event.set()

        future.add_done_callback(_done)
        if not event.wait(self.timeout_sec):
            return None
        try:
            return future.result()
        except Exception:
            return None

    def destroy(self):
        if self._closed:
            return
        self._closed = True
        try:
            self.executor.shutdown()
        except Exception:
            pass
        try:
            self.client.destroy()
        except Exception:
            pass
        try:
            self.node.destroy_node()
        except Exception:
            pass


class GardenTaskServiceNode(Node):
    def __init__(self):
        super().__init__('task_service')

        self.timezone = ZoneInfo('Europe/London')
        self.tasks = self.load_tasks(self.find_tasks_file())
        self.weather_bridge = WeatherClientBridge()

        self.srv = self.create_service(
            GetGardenTasks,
            '/get_tasks',
            self.handle_get_tasks,
        )

        self.get_logger().info(
            f'Task service ready with {len(self.tasks)} task rows.'
        )

    def find_tasks_file(self):
        assets_dir = os.path.join(
            get_package_share_directory('k9_system_pkg'),
            'assets',
        )
        csv_file = os.path.join(
            assets_dir,
            'Garden_and_Pond_Tasks.csv',
        )
        if os.path.exists(csv_file):
            return csv_file
        fallback = os.path.join(
            os.path.dirname(os.path.dirname(__file__)),
            'assets',
            'Garden_and_Pond_Tasks.csv',
        )
        return fallback

    def load_tasks(self, filepath):
        tasks = []
        if not os.path.exists(filepath):
            self.get_logger().error(
                f'Garden task data file not found: {filepath}'
            )
            return tasks
        with open(filepath, newline='', encoding='utf-8-sig') as handle:
            reader = csv.DictReader(handle)
            if not reader.fieldnames:
                return tasks
            for row in reader:
                months = [
                    month
                    for month in reader.fieldnames[4:]
                    if month and str(row.get(month, '')).strip()
                ]
                task = {
                    'name': str(row.get('Task', '')).strip(),
                    'low_c': to_int_or_none(row.get('Low_C', '')),
                    'high_c': to_int_or_none(row.get('High_C', '')),
                    'rain': bool(
                        to_int_or_none(row.get('Rain', '')) or
                        str(row.get('Rain', '')).strip()
                    ),
                    'months': months,
                }
                if task['name']:
                    tasks.append(task)
        return tasks

    def handle_get_tasks(self, request, response):
        del request
        weather = self.weather_bridge.call_home_weather()
        if weather is None or not weather.hours:
            self.get_logger().warn(
                'No weather data, returning empty task list'
            )
            response.summaries = []
            return response

        now = datetime.now(self.timezone)
        today_month = now.strftime('%B')
        today_iso = now.date().isoformat()
        hours = list(weather.hours)
        temps = list(weather.feels_like)
        precip = list(weather.precip)
        dates = list(getattr(weather, 'dates', []) or [])

        suitable_tasks_by_hour = {}
        for index, (hour, temp, amount) in enumerate(
            zip(hours, temps, precip)
        ):
            if dates and index < len(dates) and dates[index] != today_iso:
                continue
            raining = float(amount) > 0.0
            suitable_tasks = []
            for task in self.tasks:
                if today_month not in task['months']:
                    continue
                if task['rain'] != raining:
                    continue
                if task['low_c'] is not None and task['low_c'] > temp:
                    continue
                if task['high_c'] is not None and task['high_c'] < temp:
                    continue
                suitable_tasks.append(task['name'])
            suitable_tasks_by_hour[int(hour)] = suitable_tasks

        response.summaries = self.make_summary(
            suitable_tasks_by_hour,
            current_hour=now.hour,
        )
        return response

    def make_summary(self, suitable_tasks_by_hour, current_hour=None):
        if current_hour is None:
            current_hour = datetime.now(self.timezone).hour
        mentioned_tasks = set()
        summary_lines = []
        if not suitable_tasks_by_hour:
            return summary_lines
        last_hour = max(suitable_tasks_by_hour)

        for hour in sorted(suitable_tasks_by_hour):
            if hour < current_hour:
                continue
            tasks_this_hour = [
                task
                for task in suitable_tasks_by_hour[hour]
                if task not in mentioned_tasks
            ]
            if not tasks_this_hour:
                continue
            mentioned_tasks.update(tasks_this_hour)

            if hour == current_hour:
                time_str = 'now'
            else:
                until_hour = None
                for next_hour in range(hour + 1, last_hour + 1):
                    if any(
                        task in suitable_tasks_by_hour.get(next_hour, [])
                        for task in tasks_this_hour
                    ):
                        until_hour = next_hour
                    else:
                        break
                if until_hour:
                    time_str = f'{hour}:00 until {until_hour}:00'
                else:
                    time_str = f'{hour}:00'
            summary_lines.append(
                f"{', '.join(tasks_this_hour)} can be done from {time_str}"
            )
        return summary_lines

    def destroy_node(self):
        self.weather_bridge.destroy()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GardenTaskServiceNode()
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
