# K9 System ROS 2 Nodes
These ROS 2 nodes work together to create a real robot K9 that can do everything from:
* playing chess
* following you around the house
* to telling you:
   * the best time to go for a walk
   * when your next Google Calendar appointment is
   * a list of tasks in the garden based on weather and month

```mermaid
flowchart LR
  %% =========================
  %% Layer 5 — Behaviours / Brain
  %% =========================
  subgraph L5["Layer 5 — Behaviours / Brain"]
    BEH[k9_behavior_orchestrator]
    CTX[k9_context_aggregator]
    LLM[k9_ollama_service]
    VOICE[k9_voice_node]
  end

  %% =========================
  %% Layer 4 — Navigation & SLAM
  %% =========================
  subgraph L4["Layer 4 — Navigation / SLAM"]
    BT[nav2_bt_navigator]
    PL[nav2_planner_server]
    CTRL[nav2_controller_server]
    CM[nav2_costmaps]
    SLAM[slam_toolbox]
  end

  %% =========================
  %% Layer 3 — Robot State & TF
  %% =========================
  subgraph L3["Layer 3 — Robot State / TF"]
    JS[/joint_states/]
    RSP[robot_state_publisher]
    TF[/tf/]
    MAP[/map/]
    ODOM[/odom/]
  end

  %% =========================
  %% Layer 2 — Command Arbitration
  %% =========================
  subgraph L2["Layer 2 — Command Arbitration"]
    MUX[twist_mux]
  end

  %% =========================
  %% Layer 1 — Drivers & Sensors
  %% =========================
  subgraph L1["Layer 1 — Drivers & Sensors"]
    BASE[base_driver: RoboClaw or Gazebo]
    LD06[ld06_lidar_driver]
    EARS[ears_node]
    JOY[teleop_twist_joy]
  end

  %% =========================
  %% Key Topics
  %% =========================
  CMDNAV[/cmd_vel_nav/]
```

## Back Lights and Side Screen
A node that:
* turns lights on or off (back_lights_on; back_lights_off)
* turns K9's side screen on or off (Trigger)
* set custom patterns of back lights (LightsControl)
* retrieves the status of K9's back panel switches (SwitchState)

Use the `/back_lights_cmd` topic to send instructions to change the pattern of lights.  Current patterns include: original, colour, diagonal, two, three, four, six, red, green, blue, spiral, chase_v, chase_h, cols, rows, on, off. Speeds include fastest, fast, normal, slow, slowest.

```
ros2 service call /back_lights_on std_srvs/srv/Trigger`
ros2 topic pub --once /back_lights_cmd std_msgs/msg/String "{data: 'blue'}"
```

## Ears
A node that controls the LIDAR ears on K9, specifically via a Trigger it can:
* stop the ears (ears_stop)
* make them scan (ears_scan)
* make them move quickly (ears_fast)
* make them move as if he is thinking (ears_think)
* put them in follow mode (ears_follow_read)
* put them in safe rotate mode (ears_safe_rotate)

## Eyes and Tail
A node that controls the servo controller in K9; this means it controls both the eyes and the tail.
* For the face panel on K9. It subscribes to the 'is_talking' topic to automatically temporarily brighten the lights when K9 is talking. It also responds to:
    * set brightness (eyes_set_level)
    * get brightness (eyes_get_brightness)
    * turn on (tv_on)
    * turn off (tv_off)
* For the tail, it responds to Triggers that enables the tail to:
    * Wag horizontally (tail_wag_h)
    * Wag vertically (tail_wag v)
    * Cemtre the tail (tail_centre)
    * Raise the tail (tail_up)
    * Lower the tail (tail_down)

```
ros2 service call /tail_wag_v std_srvs/srv/Trigger
ros2 service call /eyes_on std_srvs/srv/Trigger
ros2 service call /eyes_set_level k9_interfaces_pkg/srv/SetBrightness "{level: 0.01}"
```

## Voice

This node uses NeuTTS voice cloning to provide K9's voice

### What are the main functions?

Primary action:

    /voice/speak    k9_interfaces_pkg/action/SpeakText

Backwards compatibility:

    /voice/tts_input
    /speak_now
    /cancel_speech

State/animation:

    /voice/is_talking
    /is_talking              (optional legacy publication)
    /voice/rms_level


### NeuTTS configuration

Default deployment settings are the ones that tested well on the Orin NX:

    backbone:       neuphonic/neutts-air-q4-gguf
    backbone:       CUDA
    codec:          neuphonic/neucodec-onnx-decoder-int8
    codec device:   CPU
    streaming:      25 frames ~= 500 ms
    language:       model default
    seed:           random per utterance

The model is loaded once and remains resident.

A quiet startup warm-up is enabled, so K9's first real utterance should see
warm rather than cold CUDA-graph behaviour.

### Voice references

Set:

    voice_id: 0..999

For example voice_id 7 resolves to:

    <voice_dir>/007.txt
    <voice_dir>/k9_007.pt

voice_id 244 resolves to:

    <voice_dir>/244.txt
    <voice_dir>/k9_244.pt

The default voice_dir is:

    ~/tts_env/neutts/samples

Changing voice_id at runtime is supported:

    ros2 param set /k9_tts_node voice_id 42

The change is rejected if either 042.txt or k9_042.pt does not exist. An
utterance already active keeps the reference with which it started; the next
utterance uses the selected ID.

Reference files are cached, but modification times are checked, so replacing a
.pt or .txt file causes it to be reloaded automatically on the next use.

### Virtual environment

NeuTTS remains in its own venv. The default is the environment already used
during testing:

    ~/tts_env/neutts/.venv

The ROS executable is a bash launcher. It executes:

    $K9_NEUTTS_VENV/bin/python -m k9_system_pkg.voice_neutts_node

If K9's venv moves:

    export K9_NEUTTS_VENV=/some/other/.venv

The shell launching ROS must still source ROS 2 and the K9 workspace so the
venv Python inherits ROS's PYTHONPATH and AMENT_PREFIX_PATH:

    source /opt/ros/jazzy/setup.bash
    source ~/k9_ws/install/setup.bash

The launch file also has a neutts_venv argument.

Check the environment with:

    ./check_neutts_venv.sh

### Run

Default voice 000:

    ros2 launch k9_system_pkg voice_neutts.launch.py

Voice 042:

    ros2 launch k9_system_pkg voice_neutts.launch.py voice_id:=42

Explicit venv:

    ros2 launch k9_system_pkg voice_neutts.launch.py \
      voice_id:=42 \
      neutts_venv:=/home/hopkira/tts_env/neutts/.venv

Or with ros2 run:

    ros2 run k9_system_pkg voice_neutts --ros-args \
      --params-file \
      ~/k9_ws/src/k9_system_pkg/config/voice_neutts.yaml

### Test normal speech

    ros2 action send_goal /voice/speak \
      k9_interfaces_pkg/action/SpeakText \
      "{text: 'Affirmative. Voice systems are operational.', owner: 'test', priority: 50, interrupt_lower_priority: false, clear_lower_priority: false}" \
      --feedback

### Test high-priority pre-emption

Start a long low-priority utterance, then:

    ros2 action send_goal /voice/speak \
      k9_interfaces_pkg/action/SpeakText \
      "{text: 'Priority interruption.', owner: 'test', priority: 200, interrupt_lower_priority: true, clear_lower_priority: true}" \
      --feedback

The active pw-cat process is terminated immediately. NeuTTS may take up to the
current generation chunk to return control, after which the replacement starts.

### Test global cancellation

    ros2 service call /cancel_speech \
      k9_interfaces_pkg/srv/CancelSpeech "{}"

### Legacy speak_now

    ros2 service call /speak_now \
      k9_interfaces_pkg/srv/Speak \
      "{text: 'Affirmative, Master.'}"

### Observe state

    ros2 topic echo /voice/is_talking
    ros2 topic echo /voice/rms_level

### Streaming implementation

NeuTTS generation and playback are deliberately decoupled:

    NeuTTS infer_stream()
             |
             v
      bounded audio queue
             |
             v
      persistent pw-cat process
             |
             v
         PipeWire sink

This prevents a blocking audio write from stopping generation of the next
chunk. A single pw-cat process is kept open for the whole utterance, avoiding
gaps caused by starting a player for every chunk.

The node logs TTFA and synthesis RTF after every completed utterance.

## PipeWire

Raw mono 16-bit PCM is streamed to pw-cat at NeuTTS' 24 kHz sample rate.

The default target is automatic. To select a particular PipeWire sink, set
pipewire_target in voice_neutts.yaml to its node name or object serial.

## Notes

- Only voice_id is dynamically mutable. Model/backend/audio configuration is
  startup-only because NeuTTS is deliberately kept resident.
- The default language is intentionally left empty so NeuTTS-Air chooses its
  own trained default rather than forcing en-gb.
- seed=-1 means each utterance gets a fresh NeuTTS seed.
- 500 ms synthesis chunks are retained because the Orin tests showed much
  better post-first-chunk real-time margin than 300 ms or 200 ms.


## Intent

`k9_intent_pkg` subscribes to `/speech_to_text/text` and publishes a structured
`k9_interfaces_pkg/msg/IntentResult` on `/intent/result`.

It also publishes the intent name alone on `/intent/name` for command-line
testing.

The classifier is intentionally layered:

1. Global safety/conversation commands.
2. Context-specific interpretation (chess setup, face enrolment).
3. Whole-utterance executive command rules.
4. Conservative `GENERAL_CONVERSATION` fallback.

Executive commands now use anchored `fullmatch` patterns after optional
polite framing, rather than matching keywords anywhere in a sentence. This
prevents questions such as “What is a U-turn?”, “How do I play chess?”,
“Do you remember me?” or “Can you follow instructions?” from starting robot
motion. `test/test_intent_logic.py` includes all 100 audit questions as a
routing regression set.

### IntentResult.msg

Fields in k9_interfaces:

- `text`
- `intent`
- `confidence`
- `requires_response`
- `parameters_json`
- `source`

### Current intents

- STOP_LISTENING
- PLAY_CHESS
- FOLLOW_ME
- COME_HERE
- STAY
- TURN_ABOUT
- TURN_LEFT
- TURN_RIGHT
- SHOW_OFF
- ENROL_FACE
- ENROL_FACE_ANSWER
- ENROL_FACE_CANCEL
- CHESS_SETUP_ANSWER
- CHESS_RESIGN
- CHESS_DRAW_OFFER
- GENERAL_CONVERSATION

### Context topic

`/intent/context` is a temporary JSON String bridge until the Behaviour Tree
publishes the relevant context directly.

Example:

```json
{"chess_state":"SETUP","chess_setup_step":"WAIT_COLOUR"}
```

With that context, `White` becomes:

```text
intent: CHESS_SETUP_ANSWER
parameters_json: {"colour":"WHITE","field":"colour"}
```

A sentence such as `Why does white move first in chess?` remains
`GENERAL_CONVERSATION`, because it is not a valid colour-only setup answer.

### Test without STT

```bash
ros2 topic echo /intent/result
```

Then:

```bash
ros2 topic pub --once /speech_to_text/text   std_msgs/msg/String "{data: 'Could you come here please?'}"
```

Expected intent: `COME_HERE`.

```bash
ros2 topic pub --once /speech_to_text/text   std_msgs/msg/String "{data: 'What is the largest planet?'}"
```

Expected intent: `GENERAL_CONVERSATION`.

## Test chess context

```bash
ros2 topic pub --once /intent/context std_msgs/msg/String   "{data: '{"chess_state":"SETUP","chess_setup_step":"WAIT_COLOUR"}'}"
```

Then:

```bash
ros2 topic pub --once /speech_to_text/text   std_msgs/msg/String "{data: 'I will take black'}"
```

Expected:

- intent: `CHESS_SETUP_ANSWER`
- confidence: about `0.99`
- parameters_json contains `"colour":"BLACK"`

Clear context:

```bash
ros2 topic pub --once /intent/context   std_msgs/msg/String "{data: '{}'}"
```

### Behaviour

- One utterance owns the physical speaker at a time.
- Queued goals are ordered by priority, then FIFO within the same priority.
- `interrupt_lower_priority=true` pre-empts an active goal of lower or equal priority.
- `clear_lower_priority=true` removes queued goals of lower or equal priority.
- Client cancellation returns a cancelled action result.
- Server-side pre-emption aborts the replaced action with `interrupted=true`.
- `/voice/is_talking` remains true across a clean pre-emption when the replacement is already queued.
- `/is_talking` is also published by default for compatibility with the current eyes node; set `publish_legacy_is_talking:=false` after migrating it to `/voice/is_talking`.
- `/voice/rms_level` is published for every played Piper chunk and reset to zero at the end.

### Recommended BT goal settings

General conversation:

```yaml
owner: dialogue
priority: 100
interrupt_lower_priority: true
clear_lower_priority: true
```

Chess setup question:

```yaml
owner: chess_setup
priority: 80
interrupt_lower_priority: false
clear_lower_priority: false
```

Low-priority chess commentary:

```yaml
owner: chess_commentary
priority: 30
interrupt_lower_priority: false
clear_lower_priority: false
```

Emergency handling should cancel the current action goal and also call `/cancel_speech` to clear any unrelated queued legacy/action requests.

## Hotword
A node that listens for the "canine" or "kay nine" hotword. When it hears that word, it publishes to the 'hotword_detected' topic.

- The hotword node owns the CM108 microphone permanently.
- Audio is captured once as 16 kHz, mono, signed 16-bit PCM.
- The node configures the ALSA mixer on startup (`Mic Capture Volume` 8/16,
  Auto Gain Control off) because the default +23.8 dB gain with AGC clipped
  speech at 0 dBFS. Speech peaks should sit around -10 to -18 dBFS.
- Every captured frame is published on `/audio/raw`.
- Sherpa-ONNX receives the same samples directly, without ROS serialization.
- KWS is active only while `/audio/effective_state` is `WAITING_FOR_HOTWORD`.
- A detection publishes exactly one `std_msgs/Bool(True)` on `/hotword_detected`.
- The node then latches off until the effective audio state leaves
  `WAITING_FOR_HOTWORD` and later returns.
- The node never starts/stops STT and never changes conversation state.
- `config/keywords.txt` is the canonical keyword file (`K EY1 N AY1 N @KAY_NINE`,
  covering both "kay nine" and "canine"). Copy it to `~/k9_models/keywords.txt`
  and keep per-keyword `:score`/`#threshold` overrides out of that file so the
  tuned values in `config/hotword.yaml` apply.
- Optional diagnostics: run the node with `-p debug_hypotheses:=true` to log
  KWS results and publish JSON events on `/hotword/debug`; `tools/hotword_monitor.py`
  records speech clips and can transcribe them offline with whisper.cpp.

### Hotword Python dependencies

Install these into THE SAME PYTHON ENVIRONMENT THAT RUNS ROS 2:

```bash
sudo apt install libasound2-dev python3-dev

python -m pip install \
  numpy \
  pyalsaaudio \
  sherpa-onnx \
  sherpa-onnx-bin
```
### Testing
Terminal 1:

```bash
ros2 run k9_system_pkg hotword \
  --ros-args \
  --params-file ~/k9_ws/src/k9_system_pkg/config/hotword.yaml
```

Terminal 2:

```bash
ros2 topic echo /hotword_detected
```

Terminal 3, verify PCM is flowing:

```bash
ros2 topic hz /audio/raw
```

With `frame_ms: 20`, expect approximately 50 messages/second.

Say "K9" or "canine". The hotword topic should produce exactly one:

```text
data: true
```

The node is now latched, by design. You can re-arm manually before the BT is connected:

```bash
ros2 topic pub --once /audio/effective_state std_msgs/msg/String \
  "{data: 'LISTENING'}"

ros2 topic pub --once /audio/effective_state std_msgs/msg/String \
  "{data: 'WAITING_FOR_HOTWORD'}"
```

Now another "K9" should generate one more event.

No direct service call from HotwordNode to SpeechToText is required.

## Conversation

`conversation` receives BT-authorised text on `/conversation/request`.
Before calling Ollama it runs deterministic handlers for:

- local time/date/day/relative dates and countdowns;
- small arithmetic, percentages, miles/km conversion and simple letter counts;
- weather (today/tomorrow) and rain/temperature questions;
- today's or the next Google Calendar appointment;
- today's garden/pond tasks;
- simple "remind me in N minutes" / "set a timer for N minutes";
- repeating the last response; and
- battery voltage questions.

Every LLM request receives a temporary `CURRENT RUNTIME CONTEXT` system
message containing the local timestamp, timezone, currently recognised speaker
(identity, relationship and preferred address) and available battery
telemetry. It is not stored in conversation history.

Conversation sessions also retain a bounded in-memory record of the last
`max_person_history_turns` exchanges per recognised person
(`max_people_in_memory` caps the table) as a fallback when the persistent
memory service is unavailable. When the service is running, conversation
exchanges are written to `k9_memory` and earlier sessions are retrieved from
SQLite/ChromaDB instead; `/conversation/reset` clears the active session
history but not persistent long-term memory.

## Persistent Memory
`k9_memory` stores conversations and explicit facts in
`~/k9_data/k9_memory.sqlite3` (SQLite WAL + optional FTS5) and maintains a
rebuildable Chroma vector index at `~/k9_data/chroma_memory` using the local
`qwen3-embedding:0.6b` Ollama model. Services:

- `/memory/retrieve` — returns recent exchanges and relevant active facts.
- `/memory/record` — stores an exchange or a fact; facts supersede older
  active values while preserving history.
- `/memory/forget` — deletes one memory, the last exchange, or all memories
  for a recognised person.

Explicit phrases such as “Remember that my favourite colour is blue” are
stored deterministically. “Forget everything you know about me” clears that
person's stored memories. General implicit fact extraction from unscripted
conversation is not enabled yet.

Configuration lives in `config/memory.yaml`. The full RAG path is still
failure-tolerant: `rag.py` applies `min_reranker_score` (default 0.5) before
returning a static knowledge document, and normal conversation proceeds without
it when no relevant memory clears the threshold.

## Weather
`weather` caches Met Office hourly forecasts for `home`, `coatham` and `london`
and serves `/get_weather_profile`. It runs on Jetson/all via `k9.launch.py`,
fetches in a background thread, and keeps today and tomorrow 08:00-20:00.
`MET_API_KEY` may come from `k9_system_pkg.my_secrets` or the environment.
If credentials are unavailable the service returns empty arrays rather than
crashing the node.

## Garden Tasks
`garden` serves `/get_tasks`, loads
`assets/Garden_and_Pond_Tasks.csv`, filters today's UK date and weather from
`/get_weather_profile`, and returns suitable task summaries.

## Live Context and System Health
The `conversation` node receives a live runtime context containing:
- the current time/date and timezone;
- recognised/visible people and battery telemetry;
- current activity from `/audio/effective_state`, `/interaction/activity`,
  `/k9/follow/state` and `/chess/status`;
- internet reachability from `internet_monitor` on the latched
  `/system/internet_available` topic;
- deduplicated WARN/ERROR/FATAL health from `system_health` on
  `/system/health`;
- today's and tomorrow's calendar events from `/calendar/context`.

`system_health` subscribes to `/rosout` (which spans both the Pi and Jetson in
the shared ROS domain), keeps WARN and above since its startup, collapses
duplicate messages by node/severity/normalised text, and reports camera node
presence and camera-related warnings/errors. `conversation` answers health and
camera questions deterministically from that snapshot.

`internet_monitor` publishes `/system/internet_available` using latched QoS
and is launched on the Jetson.

## Verbal Shutdown
`shutdown_manager` exposes `/system/shutdown_check` and `/system/shutdown`. It
reuses the watch controller's `~/.local/share/k9-controller/host.sh` helper,
checks both hosts first, and requests shutdown Pi first then Jetson.

In an active conversation, saying “Shutdown” (or “Shut down”/“Power off”)
triggers a BT dialogue: K9 asks for the spoken authorisation phrase, waits up
to 10 seconds, then either says “Authorisation not received” and returns to
conversation mode, or says “Authorisation received” and requests the shutdown.
The passphrase is validated in `k9_bt_pkg/shutdown_auth.py`.

## Proactive Speech
The BT contains a `Proactive Initiative Manager` that may speak without a
prompt only while:
- a conversation is active (`DIALOGUE_CONVERSATION_ACTIVE`);
- dialogue and `/interaction/activity` are idle and no speech is active;
- the user has been silent for `proactive.silence_seconds` (default 30 s);
- the robot is not in emergency/system-fault mode; and
- fresh structured calendar data is available.

Two triggers are implemented:
- **Calendar lead-in reminder** — a timed event starting within
  `proactive.calendar_reminder_lead_minutes` (default 15) is announced once,
  provided no other timed meeting currently occupies that moment. If another
  meeting is in progress, the reminder is deferred until it is free or skipped
  if the event has started.
- **New news item** — new BBC Science, Nature or arXiv items appearing after
  the initial briefing baseline are queued; one is announced when the diary is
  clear within ±`proactive.diary_buffer_minutes` (default 15 minutes) around
  the current slot, subject to `proactive.news_cooldown_seconds` (default
  3600 s) and `proactive.global_cooldown_seconds` (default 60 s).

The manager speaks through `/voice/speak` with priority 60 and does not
interrupt higher-priority dialogue speech. Calendar lead-in reminders are
handled by the BT rather than directly by the `calendar` node.

## News Briefing
`news` periodically fetches BBC Science (RSS), Nature (RSS) and the latest
arXiv papers for robotics, AI, computer science and physics categories:
`cs.RO`, `cs.LG`, `cs.NE`, `cs.AI`, `cs.SE`, `cs.ET`, `cs.DS`,
`astro-ph.GA`, `astro-ph.SR`, `astro-ph.HE`, `quant-ph`.
(Configuration normalises `cs.R0` to `cs.RO` and upper-case category suffixes.)
It deduplicates and caches items, then publishes a latched JSON briefing on
`/news/briefing`. `conversation` injects the latest headlines into the runtime
context and deterministically answers “What is the news today?”, “Any science
news?” and “Any new papers?”. Configuration lives in `config/news.yaml`;
the default refresh interval is 30 minutes.

## Calendar
`calendar` serves `/get_today_appointments` and `/get_next_appointment` with
text responses (the caller decides whether to speak them). It publishes a
latched `/calendar/context` text summary and a latched `/calendar/events` JSON
snapshot with structured start/end timestamps; `conversation` injects the
summary into the LLM context and the BT uses the structured events for
proactive diary gating and 15-minute lead-in reminders.

Calendar access uses the read-only **secret iCal/ICS address** from Google
Calendar settings. There is no OAuth login, token refresh, or refresh-token
expiry. Configure the secret URL once on the Jetson:

```bash
mkdir -p ~/.config/k9
printf '%s\n' 'https://calendar.google.com/calendar/ical/.../basic.ics' \
  > ~/.config/k9/calendar_ics_url
chmod 600 ~/.config/k9/calendar_ics_url
```

`K9_CALENDAR_ICS_URL` overrides the file if set. The secret URL is ignored by
Git; do not commit it. The node also accepts `~/k9_data/calendar_ics_url` and
installed `assets/calendar_ics_url` as fallback locations. Python dependencies
in `~/k9_venv` are `requests`, `icalendar`, and `recurring-ical-events`.

## K9 Client
Provides a simple set of Python classes that wrap these ROS2 Nodes. The objects and interfaces are generally identical to
those used on the non-ROS version of K9 and can be used to write simple programs without knowledge of ROS.

## Context (legacy, not launched)
This node aggregates information received from other nodes and publishes a
context message. It predates the current conversation/behaviour-tree path and
is not part of the standard launch.

## Ollama Wrap (legacy, not launched)
This node wraps generative LLMs so that a message in English can be turned into a phrase that K9 might say. The active conversation path uses `conversation` and `/conversation/request` instead.


## Shared hardware robot description

`k9_system_pkg` owns the real robot's single `robot_state_publisher`. Geometry
comes from the installed `k9_description` package in `k9-gazebo`, using the
current `model/k9.urdf.xacro` with `sim:=false`. No geometry is duplicated here.

```bash
ros2 launch k9_system_pkg robot_description.launch.py
```

This standalone launch starts only the description publisher: no drive, ear
commands, simulator, GUI or synthetic joint-state publisher. It uses wall time.
Fixed sensor mounts publish immediately; moving-joint transforms require real
`/joint_states`. Wheel odometry/EKF must separately provide `odom -> base_link`.

The normal `k9.launch.py` includes it for `platform:=pi` and `platform:=all`,
but not `platform:=jetson`. Stop the standalone instance before launching the
full Pi system, or pass `enable_robot_description:=false` to avoid duplicates.
Do not run the Gazebo/display description publisher alongside the real one.

Build the shared description and system packages in the Pi workspace:

```bash
colcon build --packages-select k9_description k9_system_pkg
source install/local_setup.bash
```

The description source needs the sibling
`k9_robot/src/description/k9.urdf.xacro` from the same Gazebo checkout. The
confirmed LD06 mounting is `base_link -> base_laser`: (-0.112, 0, 0.53) metres,
zero rotation; nominal `base_footprint -> base_laser` height is 0.5994 m.
Camera height and ear joint calibration discrepancies documented in the
navigation repository remain outstanding; fixed lidar TF does not validate them.

The same standard launch includes `k9_ros2_nav/ld06.launch.py` on Pi/all,
starting the LD06 driver and its self-return filter. It does not start them
on Jetson. `enable_ld06:=false` skips both if they are already running.
The filter cutoff is the `self_return_range_m` launch argument (default 0.20 m;
for example `ros2 launch k9_system_pkg k9.launch.py platform:=pi
self_return_range_m:=0.35`); widen it for the physical head/panel shadow.
The LD06 filter also masks the measured forward blind wedge (`-58.7` to
`+47.6 deg` in `base_laser`, survey_006) on both the real robot and simulator,
so downstream users do not treat that sector as visible LD06 clear space.

`enable_follow` (default true) starts `follow_target_provider` and
`follow_controller` on Pi/all. The provider removes the UWB right-pocket
offset using the tracked person heading, prefers fresh LD06 torso observations
while visible and uses gated UWB position in the forward LD06 blind wedge, and
publishes the person-centre target pose and smoothed velocity in `odom`
(`/k9/follow/target_pose`, `/k9/follow/target_velocity`). The controller uses
the validated sensor-loop defaults and drives through
`twist_mux -> Collision Monitor -> drive_safety_gate`; `k9_bt` is started with
a 0.75 m right standoff for sensor uncertainty. `command_path.launch.py`
also starts `collision_scan_filter`, which masks the co-following person from
the LD06 collision scan while a follow state is active; Collision Monitor
consumes `/k9/safety_scan` and `/oak/obstacles` with the 1.5 s approach and
hard-stop polygons. The tracker defaults to the survey_006-calibrated
per-responder range biases.

Normal distributed startup (in terminals with the same ROS domain/network setup):

```bash
# Pi
ros2 launch k9_system_pkg k9.launch.py platform:=pi
# Jetson
ros2 launch k9_system_pkg k9.launch.py platform:=jetson
```

Before switching from commissioning launches, stop the standalone description,
LD06 driver and filter. Do not launch two owners of the serial device or TF.


### OAK camera in standard bring-up

`k9.launch.py platform:=pi` (or `all`) also includes the installed
`k9_ros2_nav/oak/oak.launch.py` and `oak_floor_filter.launch.py`. Jetson starts
neither; it consumes the Pi topics over domain 9. Sensor configuration stays in
`k9_ros2_nav`, and the driver publishes camera-internal TF under `oakd_link`.

- `enable_oak:=false` skips both the camera and floor filter.
- `enable_oak_floor_filter:=false` keeps the camera and `/oak/points` but skips
  `/oak/obstacles` floor processing. This flag has no effect when OAK is disabled.

Stop standalone OAK and floor-filter processes before starting the full Pi
launch. Do not run two owners of the USB camera. Source ROS Jazzy and the K9
workspace and use the existing domain 9/CycloneDDS networking environment.

Current camera configuration produces a 320x200 cloud, with speckle filtering
on and explicit spatial, temporal and decimation filters off. Floor removal
uses the temporary-mount tuning in `floor_filter.yaml`; the physical camera
mount/TF still needs final calibration before robot-relative navigation.
These launch additions do not connect perception to motor commands or Nav2.
