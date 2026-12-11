"""Wake-triggered IMPO voice turns on the LanderPi WonderEcho Pro."""
import asyncio
import audioop
import base64
from collections import deque
import contextlib
import io
import logging
import os
import re
from pathlib import Path
import time
import uuid
import wave

from reachy_impo_voice import ImpoVoiceWorker

log = logging.getLogger("landerpi.voice")
ALSA = "plughw:CARD=Device,DEV=0"
WAKE = bytes.fromhex("aa550300fb")
WAKE_PROMPT = Path(__file__).resolve().parents[1] / "deploy/landerpi/wake_ack_zh.wav"
RATE = 16000
CHUNK = 1600  # 50 ms of PCM16 mono


async def finish_process(proc):
    if proc.returncode is None:
        with contextlib.suppress(ProcessLookupError):
            proc.kill()
        await proc.communicate()
    else:
        await proc.wait()


async def record_phrase(on_speech=None):
    proc = await asyncio.create_subprocess_exec(
        "arecord", "-q", "-D", ALSA, "-t", "raw", "-f", "S16_LE", "-c", "1",
        "-r", str(RATE), "--buffer-time=100000", "--period-time=25000", "-", stdout=asyncio.subprocess.PIPE)
    prefix = deque(maxlen=6)
    frames = []
    quiet = loud = peak_rms = 0
    try:
        async with asyncio.timeout(22):
            for tick in range(400):
                chunk = await proc.stdout.readexactly(CHUNK)
                level = audioop.rms(chunk, 2)
                peak_rms = max(peak_rms, level)
                speaking = level >= 55
                if not frames:
                    prefix.append(chunk)
                    loud = loud+1 if speaking else 0
                    if loud >= 2:
                        frames.extend(prefix)
                        if on_speech:
                            on_speech()
                    elif tick >= 159:
                        log.info("No speech onset after 8 s; peak_rms=%d threshold=55", peak_rms)
                        return None
                else:
                    frames.append(chunk)
                    quiet = 0 if speaking else quiet+1
                    if quiet >= 14:
                        break
                    if len(frames) >= 240:
                        raise ValueError("utterance_too_long")
            else:
                # A cut-off sentence could omit a qualifier in a motion request.
                raise ValueError("utterance_too_long")
    finally:
        await finish_process(proc)
    if not frames:
        return None
    buf = io.BytesIO()
    with wave.open(buf,"wb") as out:
        out.setparams((1,2,RATE,0,"NONE",""))
        out.writeframes(b"".join(frames))
    return buf.getvalue()


async def decode_audio(audio):
    # The fixed prompts and local Mandarin synthesizer already produce PCM WAV.
    # espeak's streaming WAV advertises a placeholder length, so bound the read.
    try:
        with wave.open(io.BytesIO(audio)) as src:
            rate, channels = src.getframerate(), src.getnchannels()
            if src.getsampwidth() == 2 and channels in (1, 2) and 8000 <= rate <= 48000:
                pcm = src.readframes(90 * rate + 1)
                if not pcm or len(pcm) > 90 * rate * channels * 2:
                    raise ValueError("invalid_tts_duration")
                return pcm, rate, channels
    except (wave.Error, EOFError):
        pass

    decoder = await asyncio.create_subprocess_exec(
        "ffmpeg","-nostdin","-hide_banner","-loglevel","error","-protocol_whitelist","pipe",
        "-i","pipe:0","-t","91","-f","s16le","-ar","48000","-ac","2","pipe:1",
        stdin=asyncio.subprocess.PIPE,stdout=asyncio.subprocess.PIPE)
    try:
        async with asyncio.timeout(12):
            pcm,_ = await decoder.communicate(audio)
        if decoder.returncode or not pcm:
            raise ValueError("tts_audio_decode_failed")
        if len(pcm) > 90 * 192000:
            raise ValueError("tts_audio_too_long")
        return pcm, 48000, 2
    finally:
        await finish_process(decoder)


async def play_audio(encoded):
    pcm, rate, channels = await decode_audio(base64.b64decode(encoded, validate=True))
    duration = len(pcm) / (rate * channels * 2)
    # Other on-board applications may hold the USB output briefly. Retry only
    # an open failure: after any PCM is accepted it must never be replayed.
    deadline = time.monotonic() + 3
    while True:
        player = await asyncio.create_subprocess_exec(
            "aplay", "-q", "-D", ALSA, "-t", "raw", "-f", "S16_LE", "-r", str(rate), "-c", str(channels), "--buffer-time=100000", "-",
            stdin=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE,
            env={**os.environ, "LC_ALL": "C"})
        try:
            async with asyncio.timeout(duration + 5):
                _, error = await player.communicate(pcm)
            if player.returncode == 0:
                break
            if b"audio open error: Device or resource busy" not in error:
                raise OSError("usb_speaker_write_failed")
            if time.monotonic() >= deadline:
                raise OSError("usb_speaker_busy")
            await asyncio.sleep(.12)
        finally:
            await finish_process(player)
    return round(duration, 2)


class WonderEchoVoice(ImpoVoiceWorker):
    def __init__(self, session, *, node_id, account_ref, state, wake_inputs):
        super().__init__(session,account_ref=account_ref,node_id=node_id,state=state,
                         socket_path=state/"voice.sock", session_id="landerpi-wonderecho-v1")
        self.phase = "starting"
        self.wake_inputs = wake_inputs
        self.last = None
        self.active = None
        self.broadcast = None
        self.cloud_voice_retry_at = 0.0
        self.mute_until = 0.

    def status(self):
        return {"phase":self.phase,"wake_serial_ready":self.wake_inputs.serial_ready,
                "local_wake_listening": self.wake_inputs.local_ready,
                "local_wake_word": "小幻小幻" if self.wake_inputs.local_enabled else None,
                "usb_audio_present":Path("/dev/snd/by-id/usb-0c76_USB_PnP_Audio_Device-00").exists(),
                "wake_candidates": self.wake_inputs.stats.copy(),
                "last_result":self.last}

    async def say(self, invoke_id, text):
        if self.phase not in {"ready", "followup"} or self.broadcast or (self.wake_inputs.feedback_task and not self.wake_inputs.feedback_task.done()):
            return {"ok":False, "error":"voice_box_busy_or_offline"}
        pending = self.active if self.phase == "followup" else None
        self.phase = "speaking"
        self.broadcast = asyncio.current_task()
        try:
            if pending:
                pending.cancel()
                await asyncio.gather(pending, return_exceptions=True)
            result = await self.tts(str(uuid.uuid5(uuid.NAMESPACE_URL,self.node+":"+invoke_id)),text)
            if not result["ok"]:
                return {"ok":False,"error":result.get("error","tts_failed")}
            duration = await play_audio(result["audio_base64"])
            return {"ok":True,"payload":{"status":"usb_playback_finished","duration_s":duration}}
        finally:
            self.broadcast = None
            self.mute_until = time.monotonic()+.6
            self.phase = "ready"

    async def synthesize_reply(self, text, headers, deadline):
        # The IMPO turn already completed. Only synthesize its correlated text.
        now = asyncio.get_running_loop().time()
        if now >= self.cloud_voice_retry_at:
            try:
                return await super().synthesize_reply(text, headers, min(deadline, now + 1.5))
            except (TimeoutError, OSError, RuntimeError, ValueError) as exc:
                self.cloud_voice_retry_at = asyncio.get_running_loop().time() + 30
                log.info("Cloud reply audio unavailable (%s); using local Mandarin TTS", type(exc).__name__)
        spoken = text if len(text) <= 260 else text[:240] + "。完整回复请在 IMPO 查看。"
        proc = await asyncio.create_subprocess_exec(
            "espeak-ng", "-v", "cmn", "-s", "190", "--stdin", "--stdout",
            stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE)
        try:
            async with asyncio.timeout(8):
                audio, _ = await proc.communicate(spoken.encode("utf-8"))
            if proc.returncode or not audio.startswith(b"RIFF"):
                raise ValueError("local_tts_failed")
            return audio
        finally:
            await finish_process(proc)

    async def _prompt(self, key):
        self.phase = "acknowledging"
        try:
            await play_audio(base64.b64encode(WAKE_PROMPT.read_bytes()))
            log.info("wake prompt played; listening for question turn=%s", key)
        except (OSError, ValueError, asyncio.TimeoutError) as exc:
            log.warning("Wake prompt unavailable (%s); listening for question turn=%s", type(exc).__name__, key)

    def _speech_started(self):
        self.phase = "listening"

    async def turn(self, source):
        try:
            key = str(uuid.uuid4())
            log.info("voice turn %s wake source=%s", key, source)
            await self._prompt(key)
            followup = False
            while True:
                self.phase = "followup" if followup else "listening"
                log.info("Listening turn=%s followup=%s", key, followup)
                async with self.wake_inputs.capture:
                    data = await record_phrase(self._speech_started)
                if not data:
                    if not followup:
                        self.last = {"status": "no_speech"}
                    return

                end_of_speech = time.monotonic()
                transcript = None
                asr = self.wake_inputs.asr
                if asr.model is not None:
                    try:
                        transcript = await asyncio.to_thread(asr.transcribe, data)
                    except (RuntimeError, ValueError, OSError) as exc:
                        log.warning("Local ASR failed (%s); using audio input", type(exc).__name__)
                if transcript == "":
                    log.info("No intelligible speech turn=%s", key)
                    return
                if transcript:
                    normalized = re.sub(r"[^\w]", "", transcript)
                    if normalized in {"结束对话", "不用了", "再见"}:
                        log.info("Conversation ended by speaker")
                        return
                    if normalized in {"小幻小幻", "小换小换", "小焕小焕"}:
                        await self._prompt(key)
                        followup = False
                        continue

                asr_ms = round(1000 * (time.monotonic() - end_of_speech))
                self.phase = "waiting_for_impo"
                result = await self.reply(key, data, transcript=transcript)
                self.phase = "playing_reply"
                notice = self.wake_inputs.feedback_task
                if notice and not notice.done():
                    await asyncio.shield(notice)
                if not result["ok"]:
                    self.last = {"status": "voice_turn_failed", "stage": result.get("failed_stage"),
                                 "error": result.get("error"), "wake_source": source}
                    log.info("voice turn %s finished %s", key, self.last)
                    await play_audio(base64.b64encode(WAKE_PROMPT.with_name("voice_failed_zh.wav").read_bytes()))
                    return
                ready_ms = round(1000 * (time.monotonic() - end_of_speech))
                seconds = await play_audio(result["audio_base64"])
                self.last = {"status": "reply_played", "duration_s": seconds, "followup": followup,
                             "reply_message_id": result["metadata"]["reply_message_id"],
                             "asr_ms": asr_ms, "input": "text" if transcript else "audio",
                             "reply_ready_ms": ready_ms, "timing_ms": result["metadata"]["timing_ms"],
                             "wake_source": source}
                log.info("voice turn %s finished %s", key, self.last)
                followup = True
                key = str(uuid.uuid4())
        except (OSError, ValueError, asyncio.TimeoutError, asyncio.IncompleteReadError) as exc:
            self.last = {"status": "voice_device_error", "error": type(exc).__name__}
            log.warning("Conversation stopped: %s", self.last)
        except Exception as exc:
            self.last = {"status": "voice_turn_error", "error": type(exc).__name__}
            log.warning("Conversation stopped: %s", self.last)
        finally:
            self.mute_until = time.monotonic() + .6
            if self.broadcast is None:
                self.phase = "ready"

    async def run(self, stop):
        self.phase = "ready"
        self.session.voice = self
        self.wake_inputs.voice = self
        try:
            await super().run(stop)
        finally:
            self.wake_inputs.voice = None
            self.session.voice = None
            self.wake_inputs.mute_until = time.monotonic() + .6

    async def close(self):
        pending = [task for task in (self.active, self.broadcast) if task and not task.done()]
        for task in pending:
            task.cancel()
        await asyncio.gather(*pending, return_exceptions=True)
        await super().close()
