"""Offline microphone recognition for the simulation control panel."""

from collections import deque
import json
from pathlib import Path
import re
import sys
import threading
import time


MODEL_PATH = Path(__file__).resolve().parent / "models" / "vosk-model-small-en-us-0.15"
COMMANDS = frozenset(("forward", "backward", "left", "right", "stop", "follow", "manual", "pause listening"))
MOVEMENT = {
    "forward": (0.15, 0.0),
    "backward": (-0.15, 0.0),
    "left": (0.0, 0.40),
    "right": (0.0, -0.40),
}
PULSE_SECONDS = 1.0
MIN_MOVEMENT_CONFIDENCE = 0.75


def speech_command(phrase):
    normalized = " ".join(re.findall(r"\w+", phrase.lower()))
    normalized = normalized.removeprefix("robot ")
    return normalized if normalized in COMMANDS else None


def final_phrase_event(result):
    """Keep the original text for display, even when confidence is too low to move."""
    phrase = result.get("text", "")
    if not phrase:
        return None
    if speech_command(phrase) in MOVEMENT:
        words = result.get("result", [])
        if not words or not all(word.get("conf", 0) >= MIN_MOVEMENT_CONFIDENCE for word in words):
            return "uncertain", phrase
    return "phrase", phrase


def microphone_authorized(stop):
    if sys.platform != "darwin":
        return True
    import AVFoundation as av

    device = av.AVCaptureDevice
    status = device.authorizationStatusForMediaType_(av.AVMediaTypeAudio)
    if status == av.AVAuthorizationStatusNotDetermined:
        completed = threading.Event()
        device.requestAccessForMediaType_completionHandler_(
            av.AVMediaTypeAudio, lambda granted: completed.set()
        )
        while not completed.wait(0.1):
            if stop.is_set():
                return False
        status = device.authorizationStatusForMediaType_(av.AVMediaTypeAudio)
    return status == av.AVAuthorizationStatusAuthorized


class VoiceWorker:
    def __init__(self, model_path=MODEL_PATH):
        self.stop = threading.Event()
        self.events = deque(maxlen=16)
        self.thread = threading.Thread(target=self.run, args=(model_path,), daemon=True)
        self.thread.start()

    def publish(self, kind, value):
        self.events.append((kind, value, time.monotonic()))

    def run(self, model_path):
        try:
            import sounddevice as sd
            from vosk import KaldiRecognizer, Model

            if not (model_path / "am" / "final.mdl").is_file():
                self.publish("error", f"Vosk model missing: {model_path}")
                return
            if not microphone_authorized(self.stop):
                self.publish("error", "Allow microphone access in macOS Privacy & Security → Microphone.")
                return
            device = None
            if sys.platform == "darwin":
                device = next((index for index, info in enumerate(sd.query_devices())
                               if info["max_input_channels"] and
                               re.search(r"macbook|built.in|mac microphone", info["name"], re.I)), None)
                if device is None:
                    self.publish("error", "Built-in microphone unavailable. Check macOS microphone access.")
                    return
            rate = int(sd.query_devices(device, "input")["default_samplerate"])
            recognizer = KaldiRecognizer(Model(str(model_path)), rate)
            # Keep the open vocabulary so unrelated speech can remain unrelated.
            # A forced movement vocabulary can turn other words into commands.
            recognizer.SetWords(True)
            if self.stop.is_set():
                return
            with sd.RawInputStream(device=device, samplerate=rate, channels=1, dtype="int16") as stream:
                self.publish("status", "Listening")
                while not self.stop.is_set():
                    audio, overflowed = stream.read(rate // 10)
                    if overflowed:
                        recognizer.Reset()
                    elif recognizer.AcceptWaveform(bytes(audio)):
                        event = final_phrase_event(json.loads(recognizer.Result()))
                        if event is not None:
                            self.publish(*event)
        except ImportError:
            self.publish("error", "Install vosk and sounddevice in the GUI environment.")
        except Exception as error:
            self.publish("error", f"Microphone or model unavailable. Check macOS microphone access. {error}")
