#!/usr/bin/env python3
"""ROS 2 wrapper around the pure deterministic intent classifier."""

import json
from threading import Lock
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from k9_interfaces_pkg.msg import IntentResult
from k9_system_pkg.intent_logic import (
    Classification,
    EXECUTIVE_INTENTS,
    IntentClassifier,
)


class K9IntentNode(Node):
    """Classify STT text into K9 executive intents or general conversation."""

    EXECUTIVE_INTENTS = EXECUTIVE_INTENTS

    def __init__(self) -> None:
        super().__init__("k9_intent")

        self.input_topic = self.declare_parameter(
            "input_topic", "/speech_to_text/text"
        ).value
        self.context_topic = self.declare_parameter(
            "context_topic", "/intent/context"
        ).value
        self.result_topic = self.declare_parameter(
            "result_topic", "/intent/result"
        ).value
        self.name_topic = self.declare_parameter(
            "name_topic", "/intent/name"
        ).value
        self.log_classifications = bool(
            self.declare_parameter("log_classifications", True).value
        )

        self._classifier = IntentClassifier()
        self._context_lock = Lock()
        self._context: Dict[str, object] = {}

        self._result_pub = self.create_publisher(
            IntentResult, self.result_topic, 10
        )
        self._name_pub = self.create_publisher(
            String, self.name_topic, 10
        )

        self._text_sub = self.create_subscription(
            String, self.input_topic, self._on_text, 10
        )
        self._context_sub = self.create_subscription(
            String, self.context_topic, self._on_context, 10
        )

        self.get_logger().info(
            "K9 intent classifier ready: "
            f"{self.input_topic} -> {self.result_topic}"
        )

    def _on_context(self, msg: String) -> None:
        text = msg.data.strip()
        if not text:
            context: Dict[str, object] = {}
        else:
            try:
                parsed = json.loads(text)
                if not isinstance(parsed, dict):
                    raise ValueError("context JSON must be an object")
                context = parsed
            except (json.JSONDecodeError, ValueError) as exc:
                self.get_logger().warning(
                    f"Ignoring invalid intent context: {exc}"
                )
                return

        with self._context_lock:
            self._context = context

        self.get_logger().debug(
            f"Intent context updated: {json.dumps(context, sort_keys=True)}"
        )

    def _on_text(self, msg: String) -> None:
        text = msg.data.strip()
        if not text:
            return

        with self._context_lock:
            context = dict(self._context)

        result = self.classify(text, context)

        out = IntentResult()
        out.text = text
        out.intent = result.intent
        out.confidence = float(result.confidence)
        out.requires_response = result.requires_response
        out.parameters_json = json.dumps(
            result.parameters, separators=(",", ":"), sort_keys=True
        )
        out.source = result.source
        self._result_pub.publish(out)

        name = String()
        name.data = result.intent
        self._name_pub.publish(name)

        if self.log_classifications:
            self.get_logger().info(
                "Intent: %s confidence=%.2f source=%s response=%s params=%s | %s"
                % (
                    result.intent,
                    result.confidence,
                    result.source,
                    str(result.requires_response).lower(),
                    out.parameters_json,
                    text,
                )
            )

    def classify(
        self,
        text: str,
        context: Optional[Dict[str, object]] = None,
    ) -> Classification:
        """Classify text with the pure classifier (useful for tests)."""
        return self._classifier.classify(text, context)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = K9IntentNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
