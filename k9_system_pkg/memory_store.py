#!/usr/bin/env python3
"""SQLite source-of-truth for K9's persistent conversational memory.

This module has no ROS or Chroma imports so it can be tested offline.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import sqlite3
import threading
from typing import Any, Dict, List, Optional, Sequence, Tuple


@dataclass(frozen=True)
class ExchangeRecord:
    id: int
    session_id: str
    person_id: str
    user_text: str
    assistant_text: str
    created_at: str
    source: str = ""


@dataclass(frozen=True)
class FactRecord:
    id: int
    subject_type: str
    subject_id: str
    predicate: str
    value_json: str
    confidence: float
    source_message_id: str
    valid_from: str
    valid_until: Optional[str]
    created_at: str


@dataclass(frozen=True)
class FactWriteResult:
    memory_id: str
    created_at: str
    created: bool
    superseded_ids: List[int]


@dataclass(frozen=True)
class ForgetResult:
    deleted_count: int
    exchange_ids: List[int]
    fact_ids: List[int]


class MemoryStore:
    """Durable SQLite store with optional FTS5 keyword indexing."""

    def __init__(self, database_path: str) -> None:
        self.database_path = str(Path(database_path).expanduser())
        Path(self.database_path).parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.RLock()
        self._connection = sqlite3.connect(
            self.database_path,
            check_same_thread=False,
        )
        self._connection.row_factory = sqlite3.Row
        self._connection.execute("PRAGMA journal_mode=WAL")
        self._connection.execute("PRAGMA synchronous=NORMAL")
        self._connection.execute("PRAGMA foreign_keys=ON")
        self._fts_enabled = False
        self._init_schema()

    def close(self) -> None:
        with self._lock:
            self._connection.close()

    def _init_schema(self) -> None:
        with self._lock:
            cursor = self._connection.cursor()
            cursor.execute(
                """
                CREATE TABLE IF NOT EXISTS schema_version (
                    version INTEGER NOT NULL
                )
                """
            )
            cursor.execute(
                "INSERT INTO schema_version(version) "
                "SELECT 1 WHERE NOT EXISTS "
                "(SELECT 1 FROM schema_version)"
            )
            cursor.execute(
                """
                CREATE TABLE IF NOT EXISTS exchanges (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    session_id TEXT NOT NULL DEFAULT '',
                    person_id TEXT NOT NULL DEFAULT '',
                    user_text TEXT NOT NULL,
                    assistant_text TEXT NOT NULL,
                    created_at TEXT NOT NULL,
                    source TEXT NOT NULL DEFAULT ''
                )
                """
            )
            cursor.execute(
                """
                CREATE INDEX IF NOT EXISTS idx_exchanges_person_created
                ON exchanges(person_id, created_at DESC)
                """
            )
            cursor.execute(
                """
                CREATE TABLE IF NOT EXISTS facts (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    subject_type TEXT NOT NULL,
                    subject_id TEXT NOT NULL,
                    predicate TEXT NOT NULL,
                    value_json TEXT NOT NULL,
                    confidence REAL NOT NULL DEFAULT 1.0,
                    source_message_id TEXT NOT NULL DEFAULT '',
                    valid_from TEXT NOT NULL,
                    valid_until TEXT,
                    created_at TEXT NOT NULL
                )
                """
            )
            cursor.execute(
                """
                CREATE INDEX IF NOT EXISTS idx_facts_subject_predicate
                ON facts(subject_type, subject_id, predicate, valid_until)
                """
            )
            try:
                cursor.execute(
                    """
                    CREATE VIRTUAL TABLE IF NOT EXISTS exchange_fts
                    USING fts5(
                        user_text,
                        assistant_text,
                        person_id UNINDEXED,
                        session_id UNINDEXED
                    )
                    """
                )
                cursor.execute(
                    """
                    CREATE VIRTUAL TABLE IF NOT EXISTS fact_fts
                    USING fts5(predicate, value_text)
                    """
                )
                self._fts_enabled = True
            except sqlite3.OperationalError:
                self._fts_enabled = False
            self._connection.commit()
            if self._fts_enabled:
                self._sync_fts()

    def _sync_fts(self) -> None:
        with self._lock:
            exchange_count = self._connection.execute(
                "SELECT COUNT(*) FROM exchanges"
            ).fetchone()[0]
            exchange_fts_count = self._connection.execute(
                "SELECT COUNT(*) FROM exchange_fts"
            ).fetchone()[0]
            if exchange_count != exchange_fts_count:
                self._connection.execute("DELETE FROM exchange_fts")
                self._connection.execute(
                    """
                    INSERT INTO exchange_fts(
                        rowid,
                        user_text,
                        assistant_text,
                        person_id,
                        session_id
                    )
                    SELECT id, user_text, assistant_text, person_id, session_id
                    FROM exchanges
                    """
                )
            fact_count = self._connection.execute(
                "SELECT COUNT(*) FROM facts"
            ).fetchone()[0]
            fact_fts_count = self._connection.execute(
                "SELECT COUNT(*) FROM fact_fts"
            ).fetchone()[0]
            if fact_count != fact_fts_count:
                self._connection.execute("DELETE FROM fact_fts")
                for row in self._connection.execute(
                    "SELECT id, predicate, value_json FROM facts"
                ):
                    self._connection.execute(
                        """
                        INSERT INTO fact_fts(rowid, predicate, value_text)
                        VALUES (?, ?, ?)
                        """,
                        (
                            int(row["id"]),
                            str(row["predicate"]),
                            self.value_to_text(str(row["value_json"])),
                        ),
                    )
            self._connection.commit()

    @property
    def fts_enabled(self) -> bool:
        return self._fts_enabled

    @staticmethod
    def _now_iso() -> str:
        return datetime.now(timezone.utc).isoformat(timespec="seconds")

    @staticmethod
    def value_to_text(value_json: str) -> str:
        try:
            value = json.loads(value_json)
        except (TypeError, ValueError):
            return str(value_json)
        if isinstance(value, str):
            return value
        return json.dumps(value, ensure_ascii=False)

    @staticmethod
    def _row_to_exchange(row: sqlite3.Row) -> ExchangeRecord:
        return ExchangeRecord(
            id=int(row["id"]),
            session_id=str(row["session_id"]),
            person_id=str(row["person_id"]),
            user_text=str(row["user_text"]),
            assistant_text=str(row["assistant_text"]),
            created_at=str(row["created_at"]),
            source=str(row["source"]),
        )

    @staticmethod
    def _row_to_fact(row: sqlite3.Row) -> FactRecord:
        return FactRecord(
            id=int(row["id"]),
            subject_type=str(row["subject_type"]),
            subject_id=str(row["subject_id"]),
            predicate=str(row["predicate"]),
            value_json=str(row["value_json"]),
            confidence=float(row["confidence"]),
            source_message_id=str(row["source_message_id"]),
            valid_from=str(row["valid_from"]),
            valid_until=(
                str(row["valid_until"])
                if row["valid_until"] is not None
                else None
            ),
            created_at=str(row["created_at"]),
        )

    # ------------------------------------------------------------------
    # Writes
    # ------------------------------------------------------------------

    def record_exchange(
        self,
        *,
        session_id: str,
        person_id: str,
        user_text: str,
        assistant_text: str,
        timestamp: str = "",
        source: str = "",
    ) -> Tuple[int, str]:
        created_at = timestamp.strip() or self._now_iso()
        with self._lock:
            cursor = self._connection.execute(
                """
                INSERT INTO exchanges(
                    session_id,
                    person_id,
                    user_text,
                    assistant_text,
                    created_at,
                    source
                ) VALUES (?, ?, ?, ?, ?, ?)
                """,
                (
                    str(session_id),
                    str(person_id),
                    str(user_text),
                    str(assistant_text),
                    created_at,
                    str(source),
                ),
            )
            exchange_id = int(cursor.lastrowid)
            if self._fts_enabled:
                self._connection.execute(
                    """
                    INSERT INTO exchange_fts(
                        rowid,
                        user_text,
                        assistant_text,
                        person_id,
                        session_id
                    ) VALUES (?, ?, ?, ?, ?)
                    """,
                    (
                        exchange_id,
                        str(user_text),
                        str(assistant_text),
                        str(person_id),
                        str(session_id),
                    ),
                )
            self._connection.commit()
        return exchange_id, created_at

    def record_fact(
        self,
        *,
        subject_type: str,
        subject_id: str,
        predicate: str,
        value_json: str,
        confidence: float = 1.0,
        source_message_id: str = "",
        timestamp: str = "",
    ) -> FactWriteResult:
        valid_from = timestamp.strip() or self._now_iso()
        subject_type = str(subject_type).strip().lower() or "person"
        subject_id = str(subject_id).strip()
        predicate = str(predicate).strip()
        value_json = str(value_json).strip()
        with self._lock:
            active_rows = list(
                self._connection.execute(
                    """
                    SELECT id, value_json, created_at
                    FROM facts
                    WHERE subject_type = ?
                      AND subject_id = ?
                      AND predicate = ?
                      AND valid_until IS NULL
                    ORDER BY id DESC
                    """,
                    (subject_type, subject_id, predicate),
                )
            )
            for row in active_rows:
                if str(row["value_json"]) == value_json:
                    return FactWriteResult(
                        memory_id=f"fact:{int(row['id'])}",
                        created_at=str(row["created_at"]),
                        created=False,
                        superseded_ids=[],
                    )

            superseded_ids = [int(row["id"]) for row in active_rows]
            if superseded_ids:
                placeholders = ",".join("?" for _ in superseded_ids)
                self._connection.execute(
                    f"UPDATE facts SET valid_until = ? "
                    f"WHERE id IN ({placeholders})",
                    [valid_from] + superseded_ids,
                )

            cursor = self._connection.execute(
                """
                INSERT INTO facts(
                    subject_type,
                    subject_id,
                    predicate,
                    value_json,
                    confidence,
                    source_message_id,
                    valid_from,
                    valid_until,
                    created_at
                ) VALUES (?, ?, ?, ?, ?, ?, ?, NULL, ?)
                """,
                (
                    subject_type,
                    subject_id,
                    predicate,
                    value_json,
                    float(confidence),
                    str(source_message_id),
                    valid_from,
                    valid_from,
                ),
            )
            fact_id = int(cursor.lastrowid)
            if self._fts_enabled:
                self._connection.execute(
                    """
                    INSERT INTO fact_fts(rowid, predicate, value_text)
                    VALUES (?, ?, ?)
                    """,
                    (
                        fact_id,
                        predicate,
                        self.value_to_text(value_json),
                    ),
                )
            self._connection.commit()
        return FactWriteResult(
            memory_id=f"fact:{fact_id}",
            created_at=valid_from,
            created=True,
            superseded_ids=superseded_ids,
        )

    # ------------------------------------------------------------------
    # Reads
    # ------------------------------------------------------------------

    @staticmethod
    def _subject_scope_sql(person_id: str) -> Tuple[str, List[Any]]:
        if person_id:
            return (
                " AND ((subject_type = 'person' AND subject_id = ?) "
                "OR subject_type IN ('household', 'robot'))",
                [person_id],
            )
        return (
            " AND ((subject_type = 'person' AND subject_id = 'unknown') "
            "OR subject_type IN ('household', 'robot'))",
            [],
        )

    def recent_exchanges(
        self,
        person_id: str,
        *,
        exclude_session_id: str = "",
        limit: int = 4,
    ) -> List[ExchangeRecord]:
        limit = max(1, int(limit))
        sql = "SELECT * FROM exchanges WHERE person_id = ?"
        params: List[Any] = [str(person_id)]
        if exclude_session_id:
            sql += " AND session_id != ?"
            params.append(str(exclude_session_id))
        sql += " ORDER BY created_at DESC, id DESC LIMIT ?"
        params.append(limit)
        with self._lock:
            rows = list(self._connection.execute(sql, params))
        return [self._row_to_exchange(row) for row in reversed(rows)]

    def active_facts_for_person(
        self,
        person_id: str,
        *,
        limit: int = 50,
    ) -> List[FactRecord]:
        scope_sql, scope_params = self._subject_scope_sql(person_id)
        sql = (
            "SELECT * FROM facts WHERE valid_until IS NULL"
            + scope_sql
            + " ORDER BY created_at DESC, id DESC LIMIT ?"
        )
        with self._lock:
            rows = list(
                self._connection.execute(
                    sql,
                    scope_params + [max(1, int(limit))],
                )
            )
        return [self._row_to_fact(row) for row in rows]

    @staticmethod
    def _fts_query(query: str) -> str:
        stop_words = {
            "a", "about", "an", "and", "are", "as", "at", "be", "by",
            "did", "do", "does", "for", "from", "how", "i", "in", "is",
            "it", "know", "me", "my", "of", "on", "or", "our", "please",
            "remember", "tell", "that", "the", "this", "to", "was",
            "we", "were", "what", "when", "where", "which", "who",
            "why", "with", "you", "your",
        }
        tokens = re.findall(r"[a-z0-9']+", query.lower())
        selected = []
        for token in tokens:
            token = token.strip("'")
            if (
                len(token) >= 2
                and token not in stop_words
                and token not in selected
            ):
                selected.append(token)
            if len(selected) >= 8:
                break
        if not selected:
            return ""
        return " OR ".join(
            '"' + token.replace('"', '""') + '"'
            for token in selected
        )

    def search_exchanges(
        self,
        query: str,
        *,
        person_id: Optional[str] = None,
        exclude_session_id: str = "",
        limit: int = 10,
    ) -> List[ExchangeRecord]:
        if not self._fts_enabled:
            return []
        match = self._fts_query(query)
        if not match:
            return []
        sql = (
            "SELECT e.* FROM exchange_fts "
            "JOIN exchanges e ON e.id = exchange_fts.rowid "
            "WHERE exchange_fts MATCH ?"
        )
        params: List[Any] = [match]
        if person_id is not None:
            sql += " AND e.person_id = ?"
            params.append(str(person_id))
        if exclude_session_id:
            sql += " AND e.session_id != ?"
            params.append(str(exclude_session_id))
        sql += " ORDER BY e.created_at DESC, e.id DESC LIMIT ?"
        params.append(max(1, int(limit)))
        try:
            with self._lock:
                rows = list(self._connection.execute(sql, params))
        except sqlite3.OperationalError:
            return []
        return [self._row_to_exchange(row) for row in rows]

    def search_facts(
        self,
        query: str,
        *,
        person_id: str = "",
        limit: int = 10,
    ) -> List[FactRecord]:
        if not self._fts_enabled:
            return []
        match = self._fts_query(query)
        if not match:
            return []
        scope_sql, scope_params = self._subject_scope_sql(person_id)
        sql = (
            "SELECT f.* FROM fact_fts "
            "JOIN facts f ON f.id = fact_fts.rowid "
            "WHERE fact_fts MATCH ? AND f.valid_until IS NULL"
            + scope_sql.replace("subject_type", "f.subject_type").replace(
                "subject_id", "f.subject_id"
            )
            + " ORDER BY f.created_at DESC, f.id DESC LIMIT ?"
        )
        params: List[Any] = [match] + scope_params + [
            max(1, int(limit))
        ]
        try:
            with self._lock:
                rows = list(self._connection.execute(sql, params))
        except sqlite3.OperationalError:
            return []
        return [self._row_to_fact(row) for row in rows]

    def get_exchange(self, exchange_id: int) -> Optional[ExchangeRecord]:
        with self._lock:
            row = self._connection.execute(
                "SELECT * FROM exchanges WHERE id = ?",
                (int(exchange_id),),
            ).fetchone()
        return self._row_to_exchange(row) if row is not None else None

    def get_fact(self, fact_id: int) -> Optional[FactRecord]:
        with self._lock:
            row = self._connection.execute(
                "SELECT * FROM facts WHERE id = ?",
                (int(fact_id),),
            ).fetchone()
        return self._row_to_fact(row) if row is not None else None

    # ------------------------------------------------------------------
    # Forget
    # ------------------------------------------------------------------

    def _delete_exchange_ids(self, exchange_ids: Sequence[int]) -> None:
        ids = [int(item) for item in exchange_ids]
        if not ids:
            return
        placeholders = ",".join("?" for _ in ids)
        self._connection.execute(
            f"DELETE FROM exchanges WHERE id IN ({placeholders})",
            ids,
        )
        if self._fts_enabled:
            self._connection.execute(
                f"DELETE FROM exchange_fts WHERE rowid IN ({placeholders})",
                ids,
            )

    def _delete_fact_ids(self, fact_ids: Sequence[int]) -> None:
        ids = [int(item) for item in fact_ids]
        if not ids:
            return
        placeholders = ",".join("?" for _ in ids)
        self._connection.execute(
            f"DELETE FROM facts WHERE id IN ({placeholders})",
            ids,
        )
        if self._fts_enabled:
            self._connection.execute(
                f"DELETE FROM fact_fts WHERE rowid IN ({placeholders})",
                ids,
            )

    def forget_memory_id(
        self,
        memory_id: str,
        *,
        person_id: str = "",
    ) -> ForgetResult:
        value = str(memory_id).strip()
        if ":" not in value:
            return ForgetResult(0, [], [])
        kind, raw_id = value.split(":", 1)
        try:
            row_id = int(raw_id)
        except ValueError:
            return ForgetResult(0, [], [])
        with self._lock:
            if kind == "exchange":
                record = self.get_exchange(row_id)
                if record is None:
                    return ForgetResult(0, [], [])
                if person_id and record.person_id != person_id:
                    return ForgetResult(0, [], [])
                self._delete_exchange_ids([row_id])
                self._connection.commit()
                return ForgetResult(1, [row_id], [])
            if kind == "fact":
                record = self.get_fact(row_id)
                if record is None:
                    return ForgetResult(0, [], [])
                if person_id and not (
                    record.subject_type == "person"
                    and record.subject_id == person_id
                ):
                    return ForgetResult(0, [], [])
                self._delete_fact_ids([row_id])
                self._connection.commit()
                return ForgetResult(1, [], [row_id])
        return ForgetResult(0, [], [])

    def forget_all_for_person(self, person_id: str) -> ForgetResult:
        person_id = str(person_id).strip()
        if not person_id:
            return ForgetResult(0, [], [])
        with self._lock:
            exchange_ids = [
                int(row[0])
                for row in self._connection.execute(
                    "SELECT id FROM exchanges WHERE person_id = ?",
                    (person_id,),
                )
            ]
            fact_ids = [
                int(row[0])
                for row in self._connection.execute(
                    "SELECT id FROM facts "
                    "WHERE subject_type = 'person' AND subject_id = ?",
                    (person_id,),
                )
            ]
            self._delete_exchange_ids(exchange_ids)
            self._delete_fact_ids(fact_ids)
            self._connection.commit()
        return ForgetResult(
            len(exchange_ids) + len(fact_ids),
            exchange_ids,
            fact_ids,
        )

    def forget_last_exchange(
        self,
        person_id: str,
        *,
        session_id: str = "",
    ) -> ForgetResult:
        sql = "SELECT id FROM exchanges WHERE person_id = ?"
        params: List[Any] = [str(person_id)]
        if session_id:
            sql += " AND session_id = ?"
            params.append(str(session_id))
        sql += " ORDER BY id DESC LIMIT 1"
        with self._lock:
            row = self._connection.execute(sql, params).fetchone()
            if row is None:
                return ForgetResult(0, [], [])
            exchange_id = int(row[0])
            self._delete_exchange_ids([exchange_id])
            self._connection.commit()
        return ForgetResult(1, [exchange_id], [])
