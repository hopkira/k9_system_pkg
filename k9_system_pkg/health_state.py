"""Pure deduplicated task helpers for K9 system health reporting."""

from __future__ import annotations

from collections import OrderedDict
from datetime import datetime, timezone
import re
from threading import Lock
from typing import Any, Dict, Iterable, List, Optional, Sequence


SEVERITY_NAMES = {
    30: "WARN",
    40: "ERROR",
    50: "FATAL",
}


class HealthLogStore:
    """Collect WARN+ logs and collapse duplicate node/severity/message entries."""

    def __init__(
        self,
        min_severity: int = 30,
        max_entries: int = 200,
        max_message_chars: int = 300,
    ) -> None:
        self.min_severity = int(min_severity)
        self.max_entries = max(1, int(max_entries))
        self.max_message_chars = max(40, int(max_message_chars))
        self._lock = Lock()
        self._entries: "OrderedDict[tuple, Dict[str, Any]]" = OrderedDict()
        self._dropped = 0

    @staticmethod
    def _normalise_message(message: str) -> str:
        return " ".join(str(message).split())

    @staticmethod
    def _dedup_message(message: str) -> str:
        return re.sub(r"\d+", "#", message)

    def add(
        self,
        node_name: str,
        severity: int,
        message: str,
        stamp: Optional[str] = None,
    ) -> bool:
        try:
            severity_value = int(severity)
        except (TypeError, ValueError):
            return False
        if severity_value < self.min_severity:
            return False

        node = str(node_name or "unknown").lstrip("/") or "unknown"
        text = self._normalise_message(message)
        if not text:
            return False

        timestamp = stamp or datetime.now(timezone.utc).isoformat(
            timespec="seconds"
        )
        dedup_text = self._dedup_message(text)
        key = (node, severity_value, dedup_text)
        with self._lock:
            entry = self._entries.get(key)
            if entry is not None:
                entry["count"] += 1
                entry["last_seen"] = timestamp
                self._entries.move_to_end(key)
                return True

            if len(self._entries) >= self.max_entries:
                self._entries.popitem(last=False)
                self._dropped += 1

            self._entries[key] = {
                "severity": SEVERITY_NAMES.get(
                    severity_value,
                    f"LEVEL_{severity_value}",
                ),
                "severity_value": severity_value,
                "node": node,
                "message": text[:self.max_message_chars],
                "count": 1,
                "first_seen": timestamp,
                "last_seen": timestamp,
            }
        return True

    def entries(self) -> List[Dict[str, Any]]:
        with self._lock:
            return [dict(entry) for entry in self._entries.values()]

    def dropped_count(self) -> int:
        with self._lock:
            return self._dropped


def camera_health(
    entries: Sequence[Dict[str, Any]],
    camera_nodes: Iterable[str],
    present_nodes: Optional[Iterable[str]] = None,
    check_ready: bool = True,
) -> Dict[str, Any]:
    """Summarise camera health from node presence and WARN+ log entries."""
    camera_set = sorted({
        str(node).strip().lstrip("/")
        for node in camera_nodes
        if str(node).strip()
    })
    if not camera_set:
        return {
            "status": "unknown",
            "nodes": [],
            "missing": [],
            "issues": [],
        }

    if not check_ready:
        return {
            "status": "unknown",
            "nodes": camera_set,
            "missing": [],
            "issues": [],
        }

    present = {
        str(node).strip().lstrip("/")
        for node in (present_nodes or [])
    }
    missing = [node for node in camera_set if node not in present]
    issues = [
        entry for entry in entries
        if str(entry.get("node", "")).lstrip("/") in camera_set
    ]
    issues.sort(
        key=lambda entry: (
            -int(entry.get("severity_value", 0)),
            str(entry.get("node", "")),
            str(entry.get("message", "")),
        )
    )

    if not missing and not issues:
        status = "ok"
    elif missing and len(missing) == len(camera_set):
        status = "unavailable"
    else:
        status = "degraded"

    return {
        "status": status,
        "nodes": camera_set,
        "missing": missing,
        "issues": issues[:20],
    }


def build_health_snapshot(
    store: HealthLogStore,
    camera_nodes: Iterable[str],
    present_nodes: Optional[Iterable[str]] = None,
    camera_check_ready: bool = True,
    timestamp: Optional[str] = None,
) -> Dict[str, Any]:
    entries = store.entries()
    entries.sort(
        key=lambda entry: (
            -int(entry.get("severity_value", 0)),
            str(entry.get("node", "")),
            str(entry.get("message", "")),
        )
    )
    cameras = camera_health(
        entries,
        camera_nodes,
        present_nodes=present_nodes,
        check_ready=camera_check_ready,
    )
    return {
        "timestamp": timestamp or datetime.now(timezone.utc).isoformat(
            timespec="seconds"
        ),
        "distinct_count": len(entries),
        "total_count": sum(
            int(entry.get("count", 1)) for entry in entries
        ),
        "dropped_count": store.dropped_count(),
        "entries": entries,
        "cameras": cameras,
    }
