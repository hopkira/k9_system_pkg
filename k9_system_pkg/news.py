#!/usr/bin/env python3
"""Periodic BBC Science, Nature and arXiv briefing for K9."""

from __future__ import annotations

from datetime import datetime, timezone
import json
import threading
import urllib.error
import urllib.request
from typing import Any, Dict, List, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String

from k9_system_pkg.news_feed import (
    build_arxiv_query_url,
    parse_feed,
)


class NewsNode(Node):
    def __init__(self) -> None:
        super().__init__("news")

        self.declare_parameter("briefing_topic", "/news/briefing")
        self.declare_parameter("refresh_interval_seconds", 1800.0)
        self.declare_parameter("request_timeout_seconds", 15.0)
        self.declare_parameter("max_items_per_source", 5)
        self.declare_parameter("arxiv_max_results", 25)
        self.declare_parameter("user_agent", "K9-News/1.0")
        self.declare_parameter(
            "bbc_science_feeds",
            [
                "https://feeds.bbci.co.uk/news/"
                "science_and_environment/rss.xml",
            ],
        )
        self.declare_parameter(
            "nature_feeds",
            ["https://www.nature.com/nature.rss"],
        )
        self.declare_parameter(
            "arxiv_categories",
            [
                "cs.RO",
                "cs.LG",
                "cs.NE",
                "cs.AI",
                "cs.SE",
                "cs.ET",
                "cs.DS",
                "astro-ph.GA",
                "astro-ph.SR",
                "astro-ph.HE",
                "quant-ph",
            ],
        )

        self.briefing_topic = str(
            self.get_parameter("briefing_topic").value
        )
        self.refresh_interval = max(
            60.0,
            float(self.get_parameter("refresh_interval_seconds").value),
        )
        self.request_timeout = max(
            1.0,
            float(self.get_parameter("request_timeout_seconds").value),
        )
        self.max_items = max(
            1,
            int(self.get_parameter("max_items_per_source").value),
        )
        self.arxiv_max_results = max(
            1,
            int(self.get_parameter("arxiv_max_results").value),
        )
        self.user_agent = str(
            self.get_parameter("user_agent").value
        )

        bbc_feeds = [
            str(url) for url in self.get_parameter(
                "bbc_science_feeds"
            ).value
        ]
        nature_feeds = [
            str(url) for url in self.get_parameter(
                "nature_feeds"
            ).value
        ]
        arxiv_categories = [
            str(value) for value in self.get_parameter(
                "arxiv_categories"
            ).value
        ]

        self.sources: List[Tuple[str, str, List[str]]] = [
            ("BBC Science", "news", bbc_feeds),
            ("Nature", "news", nature_feeds),
            (
                "arXiv",
                "paper",
                [build_arxiv_query_url(
                    arxiv_categories,
                    max_results=self.arxiv_max_results,
                )],
            ),
        ]
        self._items_by_source: Dict[str, List[Dict[str, Any]]] = {
            source: [] for source, _, _ in self.sources
        }
        self._errors: Dict[str, str] = {}
        self._lock = threading.Lock()
        self._refreshing = False
        self._refresh_thread: List[threading.Thread] = []

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.briefing_pub = self.create_publisher(
            String,
            self.briefing_topic,
            latched_qos,
        )
        self.create_timer(
            self.refresh_interval,
            self._trigger_refresh,
        )
        self.get_logger().info(
            "K9 news node started: "
            f"sources={[source for source, _, _ in self.sources]}, "
            f"refresh={self.refresh_interval:.0f}s"
        )
        self._trigger_refresh()

    def _fetch_url(self, url: str) -> bytes:
        request = urllib.request.Request(
            url,
            headers={"User-Agent": self.user_agent},
        )
        with urllib.request.urlopen(
            request,
            timeout=self.request_timeout,
        ) as response:
            return response.read()

    def _refresh_source(
        self,
        source: str,
        kind: str,
        urls: List[str],
    ) -> Tuple[List[Dict[str, Any]], str]:
        items: List[Dict[str, Any]] = []
        errors: List[str] = []
        for url in urls:
            try:
                raw = self._fetch_url(url)
                items.extend(parse_feed(
                    raw,
                    source=source,
                    kind=kind,
                    max_items=self.max_items * 2,
                ))
            except Exception as exc:
                message = str(exc).strip() or exc.__class__.__name__
                errors.append(message[:180])
                self.get_logger().warning(
                    f"News fetch failed for {source}: {message[:180]}"
                )

        deduped = []
        seen = set()
        items.sort(
            key=lambda item: str(item.get('published', '')),
            reverse=True,
        )
        for item in items:
            key = (
                str(item.get('title', '')).lower(),
                str(item.get('link', '')),
            )
            if key in seen:
                continue
            seen.add(key)
            deduped.append(item)
        return deduped[:self.max_items], '; '.join(errors)

    def _trigger_refresh(self) -> None:
        with self._lock:
            if self._refreshing:
                return
            self._refreshing = True
        worker = threading.Thread(
            target=self._refresh_worker,
            daemon=True,
        )
        self._refresh_thread = [worker]
        worker.start()

    def _refresh_worker(self) -> None:
        new_items: Dict[str, List[Dict[str, Any]]] = {}
        new_errors: Dict[str, str] = {}
        try:
            for source, kind, urls in self.sources:
                items, error = self._refresh_source(
                    source,
                    kind,
                    urls,
                )
                new_errors[source] = error
                new_items[source] = items
            with self._lock:
                for source, items in new_items.items():
                    if items or not new_errors.get(source):
                        self._items_by_source[source] = items
                self._errors = {
                    source: error
                    for source, error in new_errors.items()
                    if error
                }
                combined = []
                for source, _, _ in self.sources:
                    combined.extend(self._items_by_source[source])
                snapshot = {
                    "updated": datetime.now(timezone.utc).isoformat(
                        timespec="seconds"
                    ),
                    "available": bool(combined),
                    "items": combined,
                    "errors": dict(self._errors),
                }
            self.briefing_pub.publish(String(
                data=json.dumps(snapshot, separators=(",", ":"))
            ))
        finally:
            with self._lock:
                self._refreshing = False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NewsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
