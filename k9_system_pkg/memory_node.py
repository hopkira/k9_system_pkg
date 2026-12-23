#!/usr/bin/env python3
"""K9 persistent conversational memory node.

SQLite is the source of truth. ChromaDB is an optional rebuildable vector
index backed by the existing local Ollama embedding model.
"""

from __future__ import annotations

import re
from typing import Any, Dict, List, Optional

import rclpy
from rclpy.node import Node

from k9_interfaces_pkg.srv import (
    MemoryForget,
    MemoryRecord,
    MemoryRetrieve,
)
from k9_system_pkg.memory_store import MemoryStore


_STOP_WORDS = {
    "a", "about", "an", "and", "are", "as", "at", "be", "by", "did",
    "do", "does", "for", "from", "how", "i", "in", "is", "it", "know",
    "me", "my", "of", "on", "or", "our", "please", "remember", "tell",
    "that", "the", "this", "to", "was", "we", "were", "what", "when",
    "where", "which", "who", "why", "with", "you", "your",
}


class K9MemoryNode(Node):
    """Persist conversations/facts and retrieve them for conversation."""

    def __init__(self) -> None:
        super().__init__('k9_memory')

        self.declare_parameter(
            'database_path',
            '~/k9_data/k9_memory.sqlite3',
        )
        self.declare_parameter(
            'chroma_path',
            '~/k9_data/chroma_memory',
        )
        self.declare_parameter(
            'collection_name',
            'k9_memory_qwen3_06b',
        )
        self.declare_parameter(
            'embed_model',
            'qwen3-embedding:0.6b',
        )
        self.declare_parameter(
            'ollama_host',
            'http://127.0.0.1:11434',
        )
        self.declare_parameter('recent_exchange_count', 4)
        self.declare_parameter('vector_candidate_count', 10)
        self.declare_parameter('default_max_results', 5)
        self.declare_parameter('max_fact_candidates', 50)

        self.database_path = str(
            self.get_parameter('database_path').value
        )
        self.chroma_path = str(
            self.get_parameter('chroma_path').value
        )
        self.collection_name = str(
            self.get_parameter('collection_name').value
        )
        self.embed_model = str(
            self.get_parameter('embed_model').value
        )
        self.ollama_host = str(
            self.get_parameter('ollama_host').value
        )
        self.recent_exchange_count = max(
            0,
            int(self.get_parameter('recent_exchange_count').value),
        )
        self.vector_candidate_count = max(
            1,
            int(self.get_parameter('vector_candidate_count').value),
        )
        self.default_max_results = max(
            1,
            int(self.get_parameter('default_max_results').value),
        )
        self.max_fact_candidates = max(
            1,
            int(self.get_parameter('max_fact_candidates').value),
        )

        self.store = MemoryStore(self.database_path)
        self.collection = None
        self.ollama_client = None
        self._init_vector_index()

        self.record_srv = self.create_service(
            MemoryRecord,
            '/memory/record',
            self.record_callback,
        )
        self.retrieve_srv = self.create_service(
            MemoryRetrieve,
            '/memory/retrieve',
            self.retrieve_callback,
        )
        self.forget_srv = self.create_service(
            MemoryForget,
            '/memory/forget',
            self.forget_callback,
        )

        self.get_logger().info(
            'K9 memory node ready '
            f'(sqlite={self.database_path}, '
            f'vector={self.collection is not None}, '
            f'fts={self.store.fts_enabled})'
        )

    def _init_vector_index(self) -> None:
        try:
            import chromadb
            import ollama
        except Exception as exc:
            self.get_logger().warning(
                'Vector memory disabled; SQLite recent/FTS retrieval '
                f'remains available: {exc}'
            )
            return
        try:
            self.ollama_client = ollama.Client(host=self.ollama_host)
            chroma_client = chromadb.PersistentClient(
                path=self.chroma_path,
            )
            self.collection = chroma_client.get_or_create_collection(
                name=self.collection_name,
                metadata={'hnsw:space': 'cosine'},
            )
        except Exception as exc:
            self.collection = None
            self.ollama_client = None
            self.get_logger().warning(
                'Could not initialise ChromaDB memory index: '
                f'{exc}'
            )

    # ------------------------------------------------------------------
    # Vector index helpers
    # ------------------------------------------------------------------

    def _embed(self, text: str) -> Optional[List[float]]:
        if self.ollama_client is None:
            return None
        try:
            response = self.ollama_client.embed(
                model=self.embed_model,
                input=text,
                keep_alive='5m',
            )
        except Exception as exc:
            self.get_logger().warning(
                f'Memory embedding failed: {exc}'
            )
            return None
        try:
            embeddings = getattr(response, 'embeddings', None)
            if embeddings is None:
                if isinstance(response, dict):
                    embeddings = response.get('embeddings')
                else:
                    embeddings = response['embeddings']
            if not embeddings:
                return None
            return [float(value) for value in embeddings[0]]
        except Exception as exc:
            self.get_logger().warning(
                f'Memory embedding response malformed: {exc}'
            )
            return None

    def _vector_add(
        self,
        memory_id: str,
        text: str,
        metadata: Dict[str, Any],
    ) -> None:
        if self.collection is None:
            return
        vector = self._embed(text)
        if vector is None:
            return
        clean_metadata = {
            key: value
            for key, value in metadata.items()
            if isinstance(value, (str, int, float, bool))
        }
        try:
            self.collection.upsert(
                ids=[memory_id],
                documents=[text],
                embeddings=[vector],
                metadatas=[clean_metadata],
            )
        except Exception as exc:
            self.get_logger().warning(
                f'Could not update vector memory {memory_id}: {exc}'
            )

    def _vector_delete(self, memory_ids: List[str]) -> None:
        if self.collection is None or not memory_ids:
            return
        try:
            self.collection.delete(ids=list(memory_ids))
        except Exception as exc:
            self.get_logger().warning(
                f'Could not delete vector memories: {exc}'
            )

    def _vector_search(
        self,
        query: str,
        person_id: str,
        n_results: int,
    ) -> List[Dict[str, Any]]:
        if self.collection is None:
            return []
        try:
            count = int(self.collection.count())
            if count <= 0:
                return []
        except Exception:
            return []
        vector = self._embed(query)
        if vector is None:
            return []
        n_results = max(1, min(int(n_results), count))
        base_kwargs: Dict[str, Any] = {
            'query_embeddings': [vector],
            'n_results': n_results,
            'include': ['documents', 'metadatas', 'distances'],
        }
        results = None
        if person_id:
            try:
                results = self.collection.query(
                    where={
                        'person_id': {
                            '$in': [
                                person_id,
                                'household',
                                'robot',
                                '',
                            ],
                        }
                    },
                    **base_kwargs,
                )
            except Exception:
                results = None
        if results is None:
            try:
                results = self.collection.query(**base_kwargs)
            except Exception as exc:
                self.get_logger().warning(
                    f'Vector memory search failed: {exc}'
                )
                return []

        ids = (results.get('ids') or [[]])[0]
        metadatas = (results.get('metadatas') or [[]])[0]
        documents = (results.get('documents') or [[]])[0]
        distances = (results.get('distances') or [[]])[0]
        hits: List[Dict[str, Any]] = []
        for rank, memory_id in enumerate(ids):
            metadata = (
                metadatas[rank] if rank < len(metadatas) else {}
            ) or {}
            document = (
                documents[rank] if rank < len(documents) else ''
            ) or ''
            distance = (
                distances[rank] if rank < len(distances) else 1.0
            )
            score = max(0.0, min(1.0, 1.0 - float(distance)))
            hits.append(
                {
                    'id': str(memory_id),
                    'text': str(document),
                    'metadata': metadata,
                    'score': score,
                }
            )
        return hits

    # ------------------------------------------------------------------
    # Record service
    # ------------------------------------------------------------------

    def record_callback(
        self,
        request: MemoryRecord.Request,
        response: MemoryRecord.Response,
    ) -> MemoryRecord.Response:
        kind = str(request.kind).strip().lower()
        if kind == 'exchange':
            return self._record_exchange(request, response)
        if kind == 'fact':
            return self._record_fact(request, response)
        response.success = False
        response.message = f'Unknown memory kind: {request.kind!r}'
        return response

    def _record_exchange(
        self,
        request: MemoryRecord.Request,
        response: MemoryRecord.Response,
    ) -> MemoryRecord.Response:
        user_text = str(request.user_text).strip()
        assistant_text = str(request.assistant_text).strip()
        if not user_text and not assistant_text:
            response.success = False
            response.message = 'Empty exchange'
            return response
        person_id = str(request.person_id).strip()
        session_id = str(request.session_id).strip()
        exchange_id, created_at = self.store.record_exchange(
            session_id=session_id,
            person_id=person_id,
            user_text=user_text,
            assistant_text=assistant_text,
            timestamp=str(request.timestamp).strip(),
            source=str(request.source).strip(),
        )
        memory_id = f'exchange:{exchange_id}'
        document = f'User: {user_text}\nK9: {assistant_text}'
        self._vector_add(
            memory_id,
            document,
            {
                'kind': 'exchange',
                'person_id': person_id,
                'session_id': session_id,
                'created_at': created_at,
                'subject_type': '',
                'subject_id': '',
                'predicate': '',
            },
        )
        response.success = True
        response.message = 'Exchange stored'
        response.memory_id = memory_id
        return response

    def _record_fact(
        self,
        request: MemoryRecord.Request,
        response: MemoryRecord.Response,
    ) -> MemoryRecord.Response:
        predicate = str(request.predicate).strip()
        value_json = str(request.value_json).strip()
        if not predicate or not value_json:
            response.success = False
            response.message = 'Fact requires predicate and value_json'
            return response
        subject_type = str(request.subject_type).strip().lower()
        person_id = str(request.person_id).strip()
        subject_id = str(request.subject_id).strip()
        if not subject_type:
            subject_type = 'person' if person_id else 'household'
        if not subject_id:
            if subject_type == 'person':
                subject_id = person_id
            elif subject_type in ('household', 'robot'):
                subject_id = subject_type
        if subject_type == 'person' and not subject_id:
            response.success = False
            response.message = 'Person fact requires person identity'
            return response
        confidence = float(request.confidence)
        if confidence <= 0.0:
            confidence = 1.0
        result = self.store.record_fact(
            subject_type=subject_type,
            subject_id=subject_id,
            predicate=predicate,
            value_json=value_json,
            confidence=confidence,
            source_message_id=str(request.source).strip(),
            timestamp=str(request.timestamp).strip(),
        )
        if result.created:
            for superseded_id in result.superseded_ids:
                self._vector_delete([f'fact:{superseded_id}'])
            value_text = self.store.value_to_text(value_json)
            document = f'{predicate}: {value_text}'
            metadata_person = {
                'person': subject_id,
                'household': 'household',
                'robot': 'robot',
            }.get(subject_type, subject_id)
            self._vector_add(
                result.memory_id,
                document,
                {
                    'kind': 'fact',
                    'person_id': metadata_person,
                    'session_id': str(request.session_id).strip(),
                    'created_at': result.created_at,
                    'subject_type': subject_type,
                    'subject_id': subject_id,
                    'predicate': predicate,
                },
            )
        response.success = True
        response.message = (
            'Fact stored' if result.created else 'Fact already stored'
        )
        response.memory_id = result.memory_id
        return response

    # ------------------------------------------------------------------
    # Retrieve service
    # ------------------------------------------------------------------

    @staticmethod
    def _clip(text: str, limit: int = 320) -> str:
        cleaned = ' '.join(str(text).split())
        if len(cleaned) <= limit:
            return cleaned
        return cleaned[: limit - 3].rstrip() + '...'

    @staticmethod
    def _fact_text(fact: Any) -> str:
        return (
            f'{fact.predicate}: {MemoryStore.value_to_text(fact.value_json)}'
        )

    @staticmethod
    def _query_tokens(query: str) -> set[str]:
        tokens = re.findall(r"[a-z0-9']+", query.lower())
        return {
            token for token in tokens
            if len(token) >= 3 and token not in _STOP_WORDS
        }

    @staticmethod
    def _asks_about_memory(query: str) -> bool:
        lowered = ' '.join(query.lower().split())
        return any(
            phrase in lowered
            for phrase in (
                'what do you know about me',
                'what do you remember',
                'do you remember',
                'remember about me',
                'who am i',
                'what is my ',
                "what's my ",
                'what are my ',
            )
        )

    def retrieve_callback(
        self,
        request: MemoryRetrieve.Request,
        response: MemoryRetrieve.Response,
    ) -> MemoryRetrieve.Response:
        query = str(request.query).strip()
        person_id = str(request.person_id).strip()
        session_id = str(request.session_id).strip()
        max_results = int(request.max_results) or self.default_max_results
        max_results = max(1, max_results)

        if not query:
            response.success = False
            response.error = 'Query is empty'
            return response

        recent = self.store.recent_exchanges(
            person_id,
            exclude_session_id=session_id,
            limit=self.recent_exchange_count,
        )
        recent_ids = {f'exchange:{item.id}' for item in recent}
        active_facts = self.store.active_facts_for_person(
            person_id,
            limit=self.max_fact_candidates,
        )

        candidates: Dict[str, Dict[str, Any]] = {}
        vector_hits = self._vector_search(
            query,
            person_id,
            self.vector_candidate_count,
        )
        for hit in vector_hits:
            memory_id = str(hit['id'])
            metadata = hit['metadata']
            kind = str(metadata.get('kind', ''))
            if kind == 'exchange':
                if str(metadata.get('person_id', '')) != person_id:
                    continue
                if session_id and str(metadata.get('session_id', '')) == session_id:
                    continue
            elif kind == 'fact':
                subject_type = str(
                    metadata.get('subject_type', '')
                ).strip().lower()
                if subject_type == 'person':
                    stored_person = str(
                        metadata.get('person_id', '')
                    ).strip()
                    if person_id:
                        if stored_person != person_id:
                            continue
                    elif stored_person not in ('', 'unknown'):
                        continue
                elif subject_type not in ('household', 'robot'):
                    continue
            else:
                continue
            candidates[memory_id] = {
                'id': memory_id,
                'kind': kind,
                'text': str(hit['text']),
                'created_at': str(metadata.get('created_at', '')),
                'score': float(hit['score']),
            }

        fts_exchanges = self.store.search_exchanges(
            query,
            person_id=person_id,
            exclude_session_id=session_id,
            limit=self.vector_candidate_count,
        )
        for item in fts_exchanges:
            memory_id = f'exchange:{item.id}'
            if memory_id in recent_ids:
                continue
            existing = candidates.get(memory_id)
            score = max(existing['score'] if existing else 0.0, 0.45)
            candidates[memory_id] = {
                'id': memory_id,
                'kind': 'exchange',
                'text': (
                    f'User: {item.user_text}\nK9: {item.assistant_text}'
                ),
                'created_at': item.created_at,
                'score': score,
            }

        fts_facts = self.store.search_facts(
            query,
            person_id=person_id,
            limit=self.vector_candidate_count,
        )
        for fact in fts_facts:
            memory_id = f'fact:{fact.id}'
            existing = candidates.get(memory_id)
            score = max(existing['score'] if existing else 0.0, 0.5)
            candidates[memory_id] = {
                'id': memory_id,
                'kind': 'fact',
                'text': self._fact_text(fact),
                'created_at': fact.created_at,
                'score': score,
            }

        query_tokens = self._query_tokens(query)
        asks_memory = self._asks_about_memory(query)
        for fact in active_facts:
            memory_id = f'fact:{fact.id}'
            existing = candidates.get(memory_id)
            fact_text = self._fact_text(fact).lower()
            overlap = sum(
                1 for token in query_tokens if token in fact_text
            )
            score = existing['score'] if existing else 0.0
            if overlap:
                score = max(score, min(0.9, 0.35 + 0.15 * overlap))
            if asks_memory and existing is None:
                score = max(score, 0.2)
            if score <= 0.0:
                continue
            candidates[memory_id] = {
                'id': memory_id,
                'kind': 'fact',
                'text': self._fact_text(fact),
                'created_at': fact.created_at,
                'score': score,
            }

        selected = sorted(
            (
                item for memory_id, item in candidates.items()
                if memory_id not in recent_ids
            ),
            key=lambda item: (
                float(item['score']),
                str(item['created_at']),
            ),
            reverse=True,
        )[:max_results]

        context_lines: List[str] = []
        memory_ids: List[str] = []
        texts: List[str] = []
        kinds: List[str] = []
        scores: List[float] = []

        if recent:
            context_lines.append(
                'RECENT CONVERSATIONS (earlier sessions)'
            )
            for item in recent:
                memory_id = f'exchange:{item.id}'
                summary = (
                    f'[{item.created_at}] User: {self._clip(item.user_text)} '
                    f'K9: {self._clip(item.assistant_text)}'
                )
                context_lines.append(f'- {summary}')
                memory_ids.append(memory_id)
                texts.append(summary)
                kinds.append('exchange')
                scores.append(0.3)

        if selected:
            if context_lines:
                context_lines.append('')
            context_lines.append('RELEVANT LONG-TERM MEMORIES')
            for item in selected:
                score = float(item['score'])
                text = self._clip(str(item['text']))
                if item['kind'] == 'fact':
                    line = f"- [{item['created_at']}] {text}"
                else:
                    line = f"- [{item['created_at']}] {text}"
                context_lines.append(line)
                memory_ids.append(str(item['id']))
                texts.append(text)
                kinds.append(str(item['kind']))
                scores.append(score)

        response.success = True
        response.error = ''
        response.context_text = '\n'.join(context_lines)
        response.memory_ids = memory_ids
        response.texts = texts
        response.kinds = kinds
        response.scores = scores
        return response

    # ------------------------------------------------------------------
    # Forget service
    # ------------------------------------------------------------------

    def forget_callback(
        self,
        request: MemoryForget.Request,
        response: MemoryForget.Response,
    ) -> MemoryForget.Response:
        person_id = str(request.person_id).strip()
        memory_id = str(request.memory_id).strip()
        if request.delete_all_for_person:
            if not person_id:
                response.success = False
                response.message = 'person_id is required'
                return response
            result = self.store.forget_all_for_person(person_id)
            message = f'Forgot all memories for {person_id}'
        elif request.delete_last_exchange:
            result = self.store.forget_last_exchange(person_id)
            message = 'Forgot last exchange'
        elif memory_id:
            result = self.store.forget_memory_id(
                memory_id,
                person_id=person_id,
            )
            message = f'Forgot {memory_id}'
        else:
            response.success = False
            response.message = (
                'Specify memory_id, delete_all_for_person, '
                'or delete_last_exchange'
            )
            return response

        vector_ids = [
            f'exchange:{item}' for item in result.exchange_ids
        ] + [
            f'fact:{item}' for item in result.fact_ids
        ]
        self._vector_delete(vector_ids)
        response.success = True
        response.message = message
        response.deleted_count = int(result.deleted_count)
        return response

    def destroy_node(self):
        try:
            self.store.close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = K9MemoryNode()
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
