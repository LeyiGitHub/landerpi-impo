"""Device-local wake detection for WonderEcho Pro. Standby audio is never retained."""
import asyncio
import base64
from collections import deque
import logging
from pathlib import Path
import time

from .landerpi_asr import LocalASR
from .landerpi_voice import ALSA, RATE, WAKE, finish_process, play_audio

log = logging.getLogger("landerpi.wake")
ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "models/landerpi-kws"
KEYWORD = ROOT / "deploy/landerpi/xiaohuan.txt"
PROMPTS = ROOT / "deploy/landerpi"


class WakeRecognizer:
    """Keep a streaming detector and recheck short speech at its natural endpoint."""

    def __init__(self, detector, stats):
        import numpy as np
        self.np = np
        self.detector = detector
        self.stream = detector.create_stream()
        self.recent = deque(maxlen=40)  # At most four seconds, local memory only.
        self.noise = deque([14.0], maxlen=40)
        self.voiced = self.silence = 0
        self.stats = stats

    def decode(self, stream, samples):
        stream.accept_waveform(RATE, samples)
        while self.detector.is_ready(stream):
            self.detector.decode_stream(stream)
            if self.detector.get_result(stream):
                return True
        return False

    def accept(self, data):
        np = self.np
        samples = np.frombuffer(data, dtype="<i2").astype(np.float32)
        peak = max(1.0, float(np.max(np.abs(samples))))
        rms = float(np.sqrt(np.mean(samples * samples)))
        self.recent.append(samples)
        if self.decode(self.stream, samples / max(8192.0, peak)):
            return "stream"
        threshold = max(27.0, 2.3 * float(np.percentile(self.noise, 20)))
        self.noise.append(rms)
        if rms >= threshold:
            self.voiced += 1
            self.silence = 0
            return None
        self.silence += 1
        if self.silence != 5 or not self.voiced:
            return None
        voiced = self.voiced
        self.voiced = 0
        if not 2 <= voiced <= 32:
            return None
        # Replay a bounded phrase with leading context and trailing blanks.
        # The same model, phrase and acceptance threshold are used on both passes.
        phrase = np.concatenate(tuple(self.recent))
        scale = max(512.0, float(np.max(np.abs(phrase))) / .65)
        self.stats["rechecked"] += 1
        replay = self.detector.create_stream()
        hit = self.decode(replay, np.pad(phrase / scale, (1600, 12000)))
        self.stream = self.detector.create_stream()
        self.recent.clear()
        return "endpoint" if hit else None


class WakeInputs:
    def __init__(self):
        self.voice = None
        self.asr = LocalASR()
        self.serial_ready = False
        self.local_ready = False
        self.local_enabled = MODEL.is_dir()
        self.capture = asyncio.Lock()
        self.stats = {"rechecked": 0, "endpoint": 0, "stream": 0}
        self.feedback_task = None
        self.mute_until = 0.0

    def standby(self):
        if time.monotonic() < self.mute_until:
            return False
        if self.feedback_task and not self.feedback_task.done():
            return False
        if self.voice is None:
            return True
        voice = self.voice
        return (time.monotonic() >= voice.mute_until
                and (voice.phase == "waiting_for_impo" or (voice.phase == "ready" and not voice.busy)))

    def wake(self, source):
        if not self.standby():
            return
        log.info("Wake detected source=%s", source)
        if self.voice and getattr(self.voice.session, "_link_ended", False):
            self.feedback_task = asyncio.create_task(self.feedback("voice_offline_zh.wav"))
        elif self.voice and self.voice.phase == "waiting_for_impo":
            self.feedback_task = asyncio.create_task(self.feedback("voice_busy_zh.wav"))
        elif self.voice:
            worker = self.voice
            worker.phase = "acknowledging"
            worker.active = asyncio.create_task(worker.turn(source))
        else:
            self.feedback_task = asyncio.create_task(self.feedback("voice_offline_zh.wav"))

    async def feedback(self, filename):
        try:
            await play_audio(base64.b64encode((PROMPTS / filename).read_bytes()))
        except (OSError, ValueError, TimeoutError) as exc:
            log.warning("Wake feedback failed (%s)", type(exc).__name__)
        finally:
            self.mute_until = time.monotonic() + 1.0

    async def hardware(self):
        import serial
        port = serial.Serial(port=None, baudrate=115200, timeout=0, exclusive=True)
        port.dtr = port.rts = False
        port.port = "/dev/ring_mic"
        with port:
            port.reset_input_buffer()
            self.serial_ready = True
            log.info("Wake UART ready")
            pending = b""
            try:
                while True:
                    pending += port.read(256)
                    if WAKE in pending:
                        self.wake("uart")
                    pending = pending[-(len(WAKE)-1):]
                    await asyncio.sleep(.035)
            finally:
                self.serial_ready = False

    @staticmethod
    def load_detector():
        import sherpa_onnx
        return sherpa_onnx.KeywordSpotter(
            tokens=str(MODEL / "tokens.txt"), encoder=str(MODEL / "encoder.onnx"),
            decoder=str(MODEL / "decoder.onnx"), joiner=str(MODEL / "joiner.onnx"),
            keywords_file=str(KEYWORD), num_threads=2, sample_rate=RATE,
            keywords_score=2.0, keywords_threshold=.25, num_trailing_blanks=2,
        )

    async def local(self):
        detector = await asyncio.to_thread(self.load_detector)
        log.info("Local Chinese wake detector loaded")
        while True:
            if not self.standby():
                await asyncio.sleep(.1)
                continue
            async with self.capture:
                recognizer = WakeRecognizer(detector, self.stats)
                mic = await asyncio.create_subprocess_exec(
                    "arecord", "-q", "-D", ALSA, "-t", "raw", "-f", "S16_LE",
                    "-c", "1", "-r", str(RATE), "-", stdout=asyncio.subprocess.PIPE)
                try:
                    while self.standby():
                        data = await asyncio.wait_for(mic.stdout.readexactly(3200), 3)
                        self.local_ready = True
                        if not self.standby():
                            break
                        match = await asyncio.to_thread(recognizer.accept, data)
                        if match and self.standby():
                            self.stats[match] += 1
                            log.info("Local wake match path=%s", match)
                            self.wake("local_zh")
                finally:
                    self.local_ready = False
                    await finish_process(mic)

    async def supervise(self, listen):
        while True:
            try:
                await listen()
            except (OSError, ValueError, RuntimeError, TimeoutError, ImportError, asyncio.IncompleteReadError) as exc:
                log.warning("Wake input %s unavailable (%s); retrying", listen.__name__, exc)
                await asyncio.sleep(4)

    async def run(self, stop):
        listeners = [asyncio.create_task(self.supervise(self.hardware)),
                     asyncio.create_task(self.asr.prepare())]
        if self.local_enabled:
            listeners.append(asyncio.create_task(self.supervise(self.local)))
        try:
            await stop.wait()
        finally:
            if self.feedback_task:
                listeners.append(self.feedback_task)
            for task in listeners:
                task.cancel()
            await asyncio.gather(*listeners, return_exceptions=True)
