#!/usr/bin/env python3
"""Cached Met Office hourly weather service for K9."""

from datetime import datetime, timedelta, timezone
import os
import threading
import time
from zoneinfo import ZoneInfo

import rclpy
from rclpy.node import Node

from k9_interfaces_pkg.srv import GetWeatherProfile

try:
    from k9_system_pkg.my_secrets import MET_API_KEY
except Exception:
    MET_API_KEY = os.environ.get('MET_API_KEY', '').strip()

uk_tz = ZoneInfo('Europe/London')

BASE_URL = 'https://data.hub.api.metoffice.gov.uk/sitespecific/v0/point/'
TIMESTEPS = 'hourly'
INCLUDE_LOCATION = False
EXCLUDE_METADATA = True

# Define the places you care about
LOCATIONS = {
    'home': (54.5043, -1.3399),
    'coatham': (54.5326, -1.3823),
    'london': (51.5032, -0.1162),
}

# Met Office significant weather codes (WMO-style 0-30).
WEATHER_CODES = {
    0: 'Clear night',
    1: 'Sunny day',
    2: 'Partly cloudy',
    3: 'Night cloudy',
    4: 'Night partly cloudy',
    5: 'Mist',
    6: 'Fog',
    7: 'Cloudy',
    8: 'Overcast',
    9: 'Light rain shower',
    10: 'Light rain shower',
    11: 'Drizzle',
    12: 'Light rain',
    13: 'Heavy rain shower',
    14: 'Heavy rain shower',
    15: 'Heavy rain',
    16: 'Sleet shower',
    17: 'Sleet shower',
    18: 'Sleet',
    19: 'Hail shower',
    20: 'Hail shower',
    21: 'Hail',
    22: 'Light snow shower',
    23: 'Light snow shower',
    24: 'Light snow',
    25: 'Heavy snow shower',
    26: 'Heavy snow shower',
    27: 'Heavy snow',
    28: 'Thunder shower',
    29: 'Thunder shower',
    30: 'Thunder',
}


class WeatherServiceNode(Node):
    """Maintain a thread-safe cache of today's and tomorrow's forecast."""

    def __init__(self):
        super().__init__('weather_service')

        self.weather_profiles = {name: [] for name in LOCATIONS}
        self.last_updated = {name: None for name in LOCATIONS}
        self._lock = threading.RLock()
        self._update_in_progress = False

        self.srv = self.create_service(
            GetWeatherProfile,
            '/get_weather_profile',
            self.handle_get_weather,
        )

        # Do not block node startup on network I/O.
        self._startup_timer = self.create_timer(1.0, self._startup_update)
        self.timer = self.create_timer(3600.0, self._schedule_update)

        if not MET_API_KEY:
            self.get_logger().warning(
                'MET_API_KEY is not configured; weather service will '
                'return empty forecasts until it is available'
            )

    def _startup_update(self):
        self._startup_timer.cancel()
        self._schedule_update()

    def _schedule_update(self):
        if not MET_API_KEY:
            return
        with self._lock:
            if self._update_in_progress:
                return
            self._update_in_progress = True
        worker = threading.Thread(
            target=self._update_worker,
            daemon=True,
        )
        worker.start()

    def _empty_response(self, response):
        response.hours = []
        response.feels_like = []
        response.precip = []
        response.dates = []
        response.conditions = []
        return response

    def handle_get_weather(self, request, response):
        """Return cached forecast for requested location."""
        loc = str(request.location).strip().lower()
        with self._lock:
            profile = list(self.weather_profiles.get(loc, []))

        if loc not in self.weather_profiles:
            self.get_logger().warn(
                f"Unknown location '{loc}' requested"
            )
            return self._empty_response(response)
        if not profile:
            self.get_logger().warn(
                f"No weather data cached for '{loc}'"
            )
            return self._empty_response(response)

        response.hours = [int(item[1]) for item in profile]
        response.feels_like = [int(item[2]) for item in profile]
        response.precip = [float(item[3]) for item in profile]
        response.dates = [str(item[0]) for item in profile]
        response.conditions = [str(item[4]) for item in profile]
        return response

    def _update_worker(self):
        try:
            self.update_all_forecasts()
        finally:
            with self._lock:
                self._update_in_progress = False

    def update_all_forecasts(self):
        """Fetch forecasts for all configured locations."""
        for name, (lat, lon) in LOCATIONS.items():
            self.get_logger().info(f'Fetching forecast for {name}...')
            profile = self.retrieve_forecast(lat, lon)
            if profile:
                with self._lock:
                    self.weather_profiles[name] = profile
                    self.last_updated[name] = datetime.now(uk_tz)
                self.get_logger().info(
                    f'Updated weather for {name} with '
                    f'{len(profile)} entries.'
                )

    def retrieve_forecast(self, latitude, longitude):
        """Fetch and parse hourly forecast for one location."""
        if not MET_API_KEY:
            return None
        try:
            import requests
        except Exception as exc:
            self.get_logger().error(
                f'Python requests module unavailable: {exc}'
            )
            return None

        headers = {
            'accept': 'application/json',
            'apikey': MET_API_KEY,
        }
        params = {
            'excludeParameterMetadata': EXCLUDE_METADATA,
            'includeLocationName': INCLUDE_LOCATION,
            'latitude': latitude,
            'longitude': longitude,
        }

        retries = 3
        data = None
        while retries > 0 and data is None:
            try:
                req = requests.get(
                    BASE_URL + TIMESTEPS,
                    headers=headers,
                    params=params,
                    timeout=10,
                )
                req.encoding = 'utf-8'
                req.raise_for_status()
                data = req.json()
            except Exception as exc:
                self.get_logger().warn(
                    f'Weather fetch failed for {latitude},{longitude} '
                    f'({exc}), retrying...'
                )
                retries -= 1
                if retries > 0:
                    time.sleep(5)

        if not data:
            self.get_logger().error(
                f'Failed to retrieve forecast for {latitude},{longitude}'
            )
            return None

        try:
            features = data['features']
        except (KeyError, TypeError):
            self.get_logger().error('Weather response has no features')
            return None

        profile = []
        now_local = datetime.now(uk_tz)
        today_local = now_local.date()
        tomorrow_local = today_local + timedelta(days=1)

        for feature in features:
            for entry in feature.get('properties', {}).get('timeSeries', []):
                try:
                    dt_utc = datetime.strptime(
                        entry['time'],
                        '%Y-%m-%dT%H:%MZ',
                    ).replace(tzinfo=timezone.utc)
                except (KeyError, ValueError, TypeError):
                    continue
                dt_local = dt_utc.astimezone(uk_tz)
                hour = dt_local.hour

                if (
                    dt_local.date() not in {today_local, tomorrow_local}
                    or not 8 <= hour <= 20
                ):
                    continue

                try:
                    feels_like = round(
                        float(entry['feelsLikeTemperature'])
                    )
                except (KeyError, TypeError, ValueError):
                    continue
                try:
                    precip = float(entry.get('totalPrecipAmount', 0.0))
                except (TypeError, ValueError):
                    precip = 0.0
                condition = self._condition_text(entry, precip)
                profile.append(
                    (
                        dt_local.date().isoformat(),
                        hour,
                        feels_like,
                        precip,
                        condition,
                    )
                )

        profile.sort(key=lambda item: (item[0], item[1]))
        return profile

    @staticmethod
    def _condition_text(entry, precip: float) -> str:
        try:
            code = int(entry.get('significantWeatherCode'))
        except (TypeError, ValueError):
            code = None
        if code is not None and code in WEATHER_CODES:
            return WEATHER_CODES[code]
        if precip > 0.05:
            return 'Rain'
        return 'Dry'


def main(args=None):
    rclpy.init(args=args)
    node = WeatherServiceNode()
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
