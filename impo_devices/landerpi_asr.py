"""On-device transcription for bounded LanderPi conversation turns."""
import asyncio
import io
import logging
from pathlib import Path
import re
import wave

log = logging.getLogger("landerpi.asr")
MODEL = Path(__file__).resolve().parents[1] / "models/landerpi-asr"


class LocalASR:
    def __init__(self):
        self.model = None

    async def prepare(self):
        if not MODEL.is_dir():
            return
        try:
            import sherpa_onnx
            self.model = await asyncio.to_thread(
                sherpa_onnx.OfflineRecognizer.from_sense_voice,
                model=str(MODEL / "model.int8.onnx"), tokens=str(MODEL / "tokens.txt"),
                num_threads=2, use_itn=True, language="auto", provider="cpu")
            log.info("Local speech transcription ready")
        except (OSError, ImportError, RuntimeError, ValueError) as exc:
            log.warning("Local transcription unavailable (%s); original audio route active", type(exc).__name__)

    def transcribe(self, data):
        import numpy as np
        with wave.open(io.BytesIO(data)) as src:
            samples = np.frombuffer(src.readframes(src.getnframes()), dtype="<i2").astype(np.float32)
        scale = max(1024.0, float(np.max(np.abs(samples))) / .8)
        stream = self.model.create_stream()
        stream.accept_waveform(16000, samples / scale)
        self.model.decode_stream(stream)
        text = re.sub(r"<\|[^|]*\|>", "", stream.result.text).strip()
        return text if any(c.isalnum() for c in text) else ""
