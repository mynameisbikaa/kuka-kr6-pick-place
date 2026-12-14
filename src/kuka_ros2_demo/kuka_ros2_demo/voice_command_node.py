#!/usr/bin/env python3
"""
voice_command_node.py

Real speech front-end for pick_place_coordinator. Drop-in replacement for
voice_terminal_mock: listens on the mic with Vosk (offline, grammar-
constrained) and publishes canonical target names -- exactly the strings
pick_place_coordinator routes on -- to /voice_command (std_msgs/String),
one message per target, in the order spoken (the coordinator queues them).

The vocabulary is built from hardware_database.py, so it can never offer a
target the coordinator would reject, and a class added there (e.g. after a
YOLO retrain with scissors / pen) becomes speakable automatically.

  "red" / "red cube"        -> red               (cubes -> vision_node)
  "yellow and green cubes"  -> yellow, green
  "black screw"             -> black_screw
  "golden screw" / "gold"   -> golden_screw
  "washer and blue"         -> washer, blue      (two messages, FIFO)
  "scissors" / "pen"        -> scissors / pen    (only once they exist in
                                                  hardware_database.py)

Why grammar mode: with a fixed word list the small en-us model is far more
robust than free dictation (the old voice_ai_node needed aliases like
"right" -> red, "do" -> blue to work at all). Noise that doesn't sound like
any command word is mapped to [unk] and ignored; words recognized with a
per-word confidence below `min_word_conf` are dropped too.

Params (ros2 run ... --ros-args -p name:=value):
  device          '' = system default input, an integer index, or a name
                  substring as printed by `--list-devices`
                  (e.g. 'USB' for the Logitech webcam mic)
  model_path      Vosk model dir (default: vosk-model-small-en-us next to
                  this file)
  sample_rate     0 = the device's native rate (Vosk resamples internally)
  min_word_conf   0.0-1.0, default 0.6
  gain            software gain on the raw samples, default 1.0 -- raise it
                  (2-4) if the log shows peak levels below ~3000

Run (vosk + sounddevice live in voice_venv, not the system python):
  source /opt/ros/jazzy/setup.bash && source ~/kuka_ws/install/setup.bash
  ~/kuka_ws/voice_venv/bin/python \
      ~/kuka_ws/install/kuka_ros2_demo/lib/kuka_ros2_demo/voice_command_node \
      --ros-args -p device:=USB

  List input devices:
  ~/kuka_ws/voice_venv/bin/python \
      ~/kuka_ws/install/kuka_ros2_demo/lib/kuka_ros2_demo/voice_command_node \
      --list-devices
"""

import json
import os
import queue
import sys
import threading
from array import array

from kuka_ros2_demo.hardware_database import KNOWN_COLORS, KNOWN_SCREW_CLASSES

# Extra spoken words for a class, beyond the parts of its own name.
EXTRA_ALIASES = {
    'golden_screw': {'gold'},
    'hex_key': {'allen'},
}

# Words that may appear around a command but never select a target.
FILLER_WORDS = {'screw', 'screws', 'cube', 'cubes', 'block', 'blocks',
                'and', 'the', 'a', 'pick', 'give', 'me', 'please', 'then',
                'reset'}   # 2026-12-08: tray reset, see parse_command


def build_alias_table(colors=KNOWN_COLORS, classes=KNOWN_SCREW_CLASSES):
    """spoken word -> canonical target. Class names are split on '_' and
    the generic word 'screw' is dropped, so 'black_screw' is selected by
    'black'. Colors win over class-name parts on a clash."""
    table = {}
    for cls in classes:
        parts = [p for p in cls.split('_') if p not in FILLER_WORDS] or [cls]
        for word in set(parts) | EXTRA_ALIASES.get(cls, set()):
            table[word] = cls
    for color in colors:
        table[color] = color
    # 2026-12-04: "tray" = lay every part on the Mayo tray (coordinator).
    table['tray'] = 'tray'
    return table


def parse_command(text, table):
    """Recognized text -> list of targets in spoken order, consecutive
    duplicates collapsed ('red red' -> ['red'])."""
    words = text.lower().split()
    # 2026-12-08: "reset" (also "reset tray") = forget what lies on the tray,
    # and nothing else from that phrase. First it needed "tray" as well, but
    # the mic heard only "reset" (1.00) -- user asked for the single word.
    if 'reset' in words:
        return ['tray_reset']
    targets = []
    for word in words:
        target = table.get(word)
        if target and (not targets or targets[-1] != target):
            targets.append(target)
    return targets


def resolve_device(spec):
    """'' -> None (default), '6' -> 6, 'USB' -> first input device whose
    name contains it."""
    import sounddevice as sd
    if spec in ('', None):
        return None
    if str(spec).isdigit():
        return int(spec)
    for i, dev in enumerate(sd.query_devices()):
        if dev['max_input_channels'] > 0 and str(spec).lower() in dev['name'].lower():
            return i
    raise ValueError(f'No input device matching "{spec}"')


def main(args=None):
    if '--list-devices' in sys.argv:
        import sounddevice as sd
        print(sd.query_devices())
        return

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import String
    import sounddevice as sd
    from vosk import Model, KaldiRecognizer, SetLogLevel

    class VoiceCommandNode(Node):

        def __init__(self):
            super().__init__('voice_command_node')
            self.declare_parameter('device', '')
            self.declare_parameter('model_path', '')
            self.declare_parameter('sample_rate', 0)
            self.declare_parameter('min_word_conf', 0.6)
            self.declare_parameter('gain', 1.0)

            model_path = self.get_parameter('model_path').value or os.path.join(
                os.path.dirname(os.path.abspath(__file__)), 'vosk-model-small-en-us')
            self.min_word_conf = float(self.get_parameter('min_word_conf').value)
            self.gain = float(self.get_parameter('gain').value)

            device = resolve_device(str(self.get_parameter('device').value))
            dev_info = sd.query_devices(device, 'input')
            rate = int(self.get_parameter('sample_rate').value) or int(dev_info['default_samplerate'])

            self.table = build_alias_table()
            grammar = sorted(set(self.table) | FILLER_WORDS) + ['[unk]']

            SetLogLevel(-1)
            self.rec = KaldiRecognizer(Model(model_path), rate, json.dumps(grammar))
            self.rec.SetWords(True)

            self.pub = self.create_publisher(String, '/voice_command', 10)

            # Recognition runs on its own thread, not in the PortAudio
            # callback -- Vosk decoding in the callback causes input
            # overflows (dropped audio) on slower machines.
            self._audio = queue.Queue()
            self._peak = 0
            self._running = True
            threading.Thread(target=self._recognize_loop, daemon=True).start()

            self.stream = sd.RawInputStream(
                device=device, samplerate=rate, blocksize=rate // 4,
                dtype='int16', channels=1, callback=self._audio_cb)
            self.stream.start()
            self.create_timer(5.0, self._report_level)

            self.get_logger().info(
                f'Listening on "{dev_info["name"]}" @ {rate} Hz. Say one of: '
                f'{sorted(self.table)}  (e.g. "black screw", "washer and red")')

        def _audio_cb(self, indata, frames, time_info, status):
            if status:
                self.get_logger().warn(f'Audio status: {status}', throttle_duration_sec=5.0)
            samples = array('h', bytes(indata))
            if self.gain != 1.0:
                samples = array('h', (max(-32768, min(32767, int(s * self.gain))) for s in samples))
            self._peak = max(self._peak, max(map(abs, samples), default=0))
            self._audio.put(samples.tobytes())

        def _report_level(self):
            peak, self._peak = self._peak, 0
            hint = '  <-- very quiet, raise mic volume (alsamixer) or the gain param' if peak < 3000 else ''
            self.get_logger().info(f'Mic peak level (last 5s): {peak}/32767{hint}')

        def _recognize_loop(self):
            while self._running:
                try:
                    data = self._audio.get(timeout=0.5)
                except queue.Empty:
                    continue
                if self.rec.AcceptWaveform(data):
                    self._handle_result(json.loads(self.rec.Result()))

        def _handle_result(self, result):
            words = result.get('result', [])
            if not words:
                return
            kept = [w['word'] for w in words if w.get('conf', 0.0) >= self.min_word_conf]
            heard = ' '.join(f"{w['word']}({w.get('conf', 0.0):.2f})" for w in words)
            targets = parse_command(' '.join(kept), self.table)
            if not targets:
                self.get_logger().info(f'Heard: {heard} -> no command')
                return
            self.get_logger().info(f'Heard: {heard} -> {targets}')
            for target in targets:
                msg = String()
                msg.data = target
                self.pub.publish(msg)
                self.get_logger().info(f'Published: "{target}"')

        def destroy_node(self):
            self._running = False
            try:
                self.stream.abort()
                self.stream.close()
            except BaseException:
                pass
            super().destroy_node()

    rclpy.init(args=args)
    node = None
    try:
        node = VoiceCommandNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A second Ctrl+C (launch sends SIGINT again) can land mid-teardown
        try:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
