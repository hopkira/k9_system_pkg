#!/usr/bin/env python3
"""Temporary diagnostic monitor for K9's hotword and microphone path.

Subscribes to /audio/raw while the hotword node owns the microphone, records
speech-like segments when the hotword is armed, transcribes them offline with
whisper.cpp, and writes JSONL events plus WAV clips.

Run with ROS 2 sourced:
    python3 hotword_monitor.py --output-dir ~/k9_hotword_debug
"""

from __future__ import annotations

import argparse
from collections import deque
from datetime import datetime
import json
import math
from pathlib import Path
import queue
import subprocess
import threading
import time
import wave

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool, String

from k9_interfaces_pkg.msg import AudioFrame


class HotwordMonitor(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("hotword_monitor")
        self.args = args
        self.output_dir = Path(args.output_dir).expanduser()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.events_path = self.output_dir / "events.jsonl"
        self.events_lock = threading.Lock()

        self.armed = True
        self.state = "UNKNOWN_ASSUMED_ARMED"
        self.frames_seen = 0
        self.last_rms_db = -120.0
        self.last_peak_db = -120.0
        self.segment_count = 0
        self.current_segment = None
        self.pre_roll: deque[np.ndarray] = deque()
        self.pre_roll_samples = 0

        self.transcribe_queue: queue.Queue = queue.Queue()
        self.stop_event = threading.Event()
        self.transcriber = threading.Thread(
            target=self._transcribe_worker,
            daemon=True,
        )
        self.transcriber.start()

        audio_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.audio_sub = self.create_subscription(
            AudioFrame,
            "/audio/raw",
            self._audio_callback,
            audio_qos,
        )
        self.state_sub = self.create_subscription(
            String,
            "/audio/effective_state",
            self._state_callback,
            10,
        )
        self.detected_sub = self.create_subscription(
            Bool,
            "/hotword_detected",
            self._detected_callback,
            10,
        )
        self.debug_sub = self.create_subscription(
            String,
            "/hotword/debug",
            self._debug_callback,
            50,
        )
        self.create_timer(5.0, self._stats_callback)

        self._log(
            f"Monitoring /audio/raw; armed threshold="
            f"{args.speech_db:.1f} dBFS, "
            f"output={self.output_dir}"
        )

    # ------------------------------------------------------------------
    # Logging / event output
    # ------------------------------------------------------------------

    def _write_event(self, payload: dict) -> None:
        line = json.dumps(payload, separators=(",", ":"))
        with self.events_lock:
            with self.events_path.open("a", encoding="utf-8") as handle:
                handle.write(line + "\n")
                handle.flush()

    def _log(self, message: str) -> None:
        self.get_logger().info(message)
        print(f"[monitor] {message}", flush=True)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def _stats_callback(self) -> None:
        if self.frames_seen == 0:
            self._log("No /audio/raw frames received yet")
            return
        self._log(
            f"state={self.state or '?'} armed={self.armed} "
            f"frames={self.frames_seen} "
            f"level_peak={self.last_peak_db:.1f}dB "
            f"rms={self.last_rms_db:.1f}dB"
        )

    def _state_callback(self, msg: String) -> None:
        new_state = msg.data.strip().upper()
        old_state = self.state
        if new_state == old_state:
            return
        self.state = new_state
        self.armed = new_state == "WAITING_FOR_HOTWORD"
        self._log(
            f"audio state {old_state or '?'} -> {new_state} "
            f"armed={self.armed}"
        )
        if self.current_segment is not None and not self.armed:
            self._finalize_segment("state_changed")

    def _detected_callback(self, msg: Bool) -> None:
        if not msg.data:
            return
        now = time.time()
        self._write_event(
            {
                "type": "hotword_detected",
                "time": now,
                "monotonic": time.monotonic(),
            }
        )
        if self.current_segment is not None:
            self.current_segment["detected"] = True
            self.current_segment["detected_at"] = now
        self._log("HOTWORD_DETECTED")

    def _debug_callback(self, msg: String) -> None:
        text = msg.data.strip()
        if not text:
            return
        try:
            payload = json.loads(text)
        except json.JSONDecodeError:
            payload = {"event": "raw", "text": text}
        payload["type"] = "hotword_debug"
        payload["time"] = time.time()
        self._write_event(payload)
        if self.current_segment is not None:
            self.current_segment["debug_events"].append(payload)
        event = payload.get("event")
        if event == "detected":
            self._log(
                "KWS DETECTED "
                f"keyword={payload.get('keyword')!r} "
                f"tokens={payload.get('tokens')} "
                f"timestamps={payload.get('timestamps')}"
            )
        elif event == "hypothesis":
            self._log(f"KWS hypothesis tokens={payload.get('tokens')}")
        elif event == "hypothesis_cleared":
            self._log("KWS hypothesis cleared")

    def _audio_callback(self, msg: AudioFrame) -> None:
        sample_rate = int(msg.sample_rate) or 16000
        channels = int(msg.channels) or 1
        if channels != 1 or not msg.samples:
            return
        samples = np.asarray(msg.samples, dtype=np.int16)
        if samples.size == 0:
            return
        self.frames_seen += 1
        data = samples.astype(np.float32) / 32768.0
        rms = float(np.sqrt(np.mean(np.square(data))))
        peak = float(np.max(np.abs(data)))
        rms_db = 20.0 * math.log10(max(rms, 1.0e-12))
        peak_db = 20.0 * math.log10(max(peak, 1.0e-12))
        self.last_rms_db = rms_db
        self.last_peak_db = peak_db

        if not self.armed:
            self.pre_roll.clear()
            self.pre_roll_samples = 0
            return

        if self.current_segment is None:
            if rms_db >= self.args.speech_db:
                frames = list(self.pre_roll)
                frames.append(samples)
                self.current_segment = self._new_segment(
                    frames,
                    sample_rate,
                    rms_db,
                    peak_db,
                    time.monotonic(),
                )
                self.pre_roll.clear()
                self.pre_roll_samples = 0
                self._log(
                    f"speech segment started peak={peak_db:.1f}dB "
                    f"rms={rms_db:.1f}dB"
                )
            else:
                self.pre_roll.append(samples)
                self.pre_roll_samples += samples.size
                while (
                    self.pre_roll
                    and self.pre_roll_samples > self.args.pre_roll_samples
                ):
                    removed = self.pre_roll.popleft()
                    self.pre_roll_samples -= removed.size
            return

        seg = self.current_segment
        seg["frames"].append(samples)
        seg["samples"] += samples.size
        seg["peak_db"] = max(seg["peak_db"], peak_db)
        seg["sum_sq"] += float(np.sum(np.square(data)))
        frame_duration = samples.size / float(sample_rate)
        if rms_db >= self.args.speech_db:
            seg["silence_s"] = 0.0
            seg["speech_frames"] += 1
        else:
            seg["silence_s"] += frame_duration

        elapsed = seg["samples"] / float(sample_rate)
        if (
            seg["silence_s"] >= self.args.silence_s
            or elapsed >= self.args.max_segment_s
        ):
            reason = (
                "silence"
                if seg["silence_s"] >= self.args.silence_s
                else "max_length"
            )
            self._finalize_segment(reason)

    # ------------------------------------------------------------------
    # Segment handling
    # ------------------------------------------------------------------

    def _new_segment(
        self,
        frames: list[np.ndarray],
        sample_rate: int,
        rms_db: float,
        peak_db: float,
        started_mono: float,
    ) -> dict:
        samples = int(sum(frame.size for frame in frames))
        data = np.concatenate(frames).astype(np.float32) / 32768.0
        sum_sq = float(np.sum(np.square(data)))
        return {
            "id": self.segment_count + 1,
            "started_at": time.time(),
            "started_mono": started_mono,
            "frames": frames,
            "samples": samples,
            "sample_rate": sample_rate,
            "peak_db": peak_db,
            "sum_sq": sum_sq,
            "rms_db": rms_db,
            "silence_s": 0.0,
            "speech_frames": 1,
            "detected": False,
            "detected_at": None,
            "debug_events": [],
            "armed_at_start": True,
        }

    def _finalize_segment(self, reason: str) -> None:
        seg = self.current_segment
        if seg is None:
            return
        self.current_segment = None
        self.segment_count += 1
        clip_no = self.segment_count
        started = datetime.fromtimestamp(seg["started_at"])
        filename = started.strftime("clip_%Y%m%d_%H%M%S_%f")[:-3]
        filename += f"_{clip_no:03d}.wav"
        wav_path = self.output_dir / filename
        frames = seg["frames"]
        pcm = np.concatenate(frames) if frames else np.zeros(0, dtype=np.int16)
        with wave.open(str(wav_path), "wb") as wav:
            wav.setnchannels(1)
            wav.setsampwidth(2)
            wav.setframerate(int(seg["sample_rate"]))
            wav.writeframes(pcm.astype("<i2").tobytes())
        duration = pcm.size / float(seg["sample_rate"])
        rms = math.sqrt(seg["sum_sq"] / max(1, pcm.size))
        rms_db = 20.0 * math.log10(max(rms, 1.0e-12))
        payload = {
            "type": "segment",
            "clip": clip_no,
            "wav": str(wav_path),
            "duration_s": round(duration, 3),
            "peak_db": round(seg["peak_db"], 2),
            "rms_db": round(rms_db, 2),
            "detected": bool(seg["detected"]),
            "speech_frames": int(seg["speech_frames"]),
            "reason": reason,
            "debug_events": seg["debug_events"],
        }
        self._write_event(payload)
        self._log(
            f"CLIP {clip_no:03d} {duration:.2f}s "
            f"peak={seg['peak_db']:.1f}dB rms={rms_db:.1f}dB "
            f"detected={seg['detected']} reason={reason} "
            f"wav={wav_path}"
        )
        if self.args.transcribe:
            self.transcribe_queue.put(payload)

    # ------------------------------------------------------------------
    # whisper.cpp transcription worker
    # ------------------------------------------------------------------

    def _transcribe_worker(self) -> None:
        while not self.stop_event.is_set():
            try:
                item = self.transcribe_queue.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                self._transcribe_clip(item)
            except Exception as exc:
                self._log(f"transcription error clip {item['clip']}: {exc}")
            finally:
                self.transcribe_queue.task_done()

    def _transcribe_clip(self, item: dict) -> None:
        if not self.args.whisper_bin.is_file():
            self._log(
                f"whisper binary missing: {self.args.whisper_bin}"
            )
            return
        if not self.args.whisper_model.is_file():
            self._log(
                f"whisper model missing: {self.args.whisper_model}"
            )
            return
        cmd = [
            str(self.args.whisper_bin),
            "-m",
            str(self.args.whisper_model),
            "-f",
            item["wav"],
            "-l",
            self.args.language,
            "-nt",
            "-np",
        ]
        result = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=self.args.whisper_timeout,
            check=False,
        )
        text = " ".join(
            line.strip()
            for line in result.stdout.splitlines()
            if line.strip()
        )
        payload = {
            "type": "transcript",
            "clip": item["clip"],
            "wav": item["wav"],
            "text": text,
            "detected": item["detected"],
            "returncode": result.returncode,
        }
        self._write_event(payload)
        self._log(
            f"TRANSCRIPT {item['clip']:03d} detected={item['detected']} "
            f"text={text!r}"
        )

    def shutdown(self) -> None:
        self.stop_event.set()
        self._finalize_segment("shutdown")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output-dir",
        default="~/k9_hotword_debug",
    )
    parser.add_argument("--speech-db", type=float, default=-45.0)
    parser.add_argument("--silence-s", type=float, default=0.7)
    parser.add_argument("--max-segment-s", type=float, default=4.0)
    parser.add_argument("--pre-roll-s", type=float, default=0.4)
    parser.add_argument("--language", default="en")
    parser.add_argument(
        "--whisper-bin",
        default="~/whisper.cpp/build/bin/whisper-cli",
    )
    parser.add_argument(
        "--whisper-model",
        default="~/whisper.cpp/models/ggml-large-v3-turbo-q5_0.bin",
    )
    parser.add_argument("--whisper-timeout", type=float, default=60.0)
    parser.add_argument(
        "--no-transcribe",
        dest="transcribe",
        action="store_false",
    )
    parser.set_defaults(transcribe=True)
    args = parser.parse_args()
    args.whisper_bin = Path(args.whisper_bin).expanduser()
    args.whisper_model = Path(args.whisper_model).expanduser()
    return args


def main() -> None:
    args = parse_args()
    args.pre_roll_samples = int(args.pre_roll_s * 16000)
    rclpy.init()
    node = HotwordMonitor(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
