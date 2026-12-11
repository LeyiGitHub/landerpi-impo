import asyncio
import io
from types import SimpleNamespace
import unittest
import wave
from unittest.mock import AsyncMock, Mock, patch

from impo_devices.landerpi_wake import WakeInputs
from impo_devices.landerpi_voice import WonderEchoVoice, decode_audio
from impo_devices.link import MonitoredLinkSession


class WakeRecoveryTests(unittest.IsolatedAsyncioTestCase):
    async def test_local_prompt_and_streaming_wav_use_actual_pcm_length(self):
        buf = io.BytesIO()
        samples = b"\x00\x00" * 1600
        with wave.open(buf, "wb") as wf:
            wf.setparams((1, 2, 16000, 0, "NONE", ""))
            wf.writeframes(samples)
        wav = buf.getvalue()
        streamed = wav[:40] + (0x7ffff000).to_bytes(4, "little") + wav[44:]
        with patch("asyncio.create_subprocess_exec", side_effect=AssertionError("unneeded decoder")):
            for audio in (wav, streamed):
                self.assertEqual(await decode_audio(audio), (samples, 16000, 1))

    async def test_followup_submits_once_per_phrase_and_quiet_restores_standby(self):
        voice = object.__new__(WonderEchoVoice)
        voice.broadcast = None
        voice._prompt = AsyncMock()
        captured = iter([b"first", b"second", None])
        phases = []

        async def record(on_speech):
            phases.append(voice.phase)
            clip = next(captured)
            if clip:
                on_speech()
            return clip

        asr = SimpleNamespace(model=object(), transcribe={b"first": "三加四", b"second": "再加二呢"}.get)
        voice.wake_inputs = SimpleNamespace(capture=asyncio.Lock(), asr=asr, feedback_task=None)
        voice.reply = AsyncMock(return_value={"ok": True, "audio_base64": "YQ==",
                                              "metadata": {"reply_message_id": "id", "timing_ms": {}}})
        with patch("impo_devices.landerpi_voice.record_phrase", side_effect=record), \
             patch("impo_devices.landerpi_voice.play_audio", new_callable=AsyncMock) as play:
            await voice.turn("local_zh")
        self.assertEqual(phases, ["listening", "followup", "followup"])
        self.assertEqual(play.await_count, 2)
        calls = voice.reply.await_args_list
        self.assertEqual([c.kwargs["transcript"] for c in calls], ["三加四", "再加二呢"])
        self.assertNotEqual(calls[0].args[0], calls[1].args[0])
        voice._prompt.assert_awaited_once()
        self.assertEqual(voice.phase, "ready")
        self.assertTrue(voice.last["followup"])

    async def test_end_conversation_or_unintelligible_audio_is_not_submitted(self):
        for text in ("结束对话。", ""):
            voice = object.__new__(WonderEchoVoice)
            voice._prompt = AsyncMock()
            voice.broadcast = None
            asr = SimpleNamespace(model=object(), transcribe=Mock(return_value=text))
            voice.wake_inputs = SimpleNamespace(capture=asyncio.Lock(), asr=asr)
            voice.reply = AsyncMock()
            with patch("impo_devices.landerpi_voice.record_phrase", new=AsyncMock(return_value=b"x")):
                await voice.turn("local_zh")
            voice.reply.assert_not_awaited()
            self.assertEqual(voice.phase, "ready")

    async def test_repeat_wake_during_cloud_wait_acknowledges_once(self):
        inputs = WakeInputs()
        voice = SimpleNamespace(session=SimpleNamespace(), phase="waiting_for_impo",
                                busy=True, mute_until=0, active=object())
        inputs.voice = voice
        active = voice.active
        with patch.object(inputs, "feedback", new_callable=AsyncMock) as feedback:
            inputs.wake("local_zh")
            first = inputs.feedback_task
            inputs.wake("uart")
            self.assertIs(inputs.feedback_task, first)
            await first
            feedback.assert_awaited_once_with("voice_busy_zh.wav")
        self.assertIs(voice.active, active)
        self.assertEqual(voice.phase, "waiting_for_impo")

    async def test_closed_reader_cannot_start_a_voice_turn(self):
        inputs = WakeInputs()
        inputs.voice = SimpleNamespace(session=SimpleNamespace(_link_ended=True),
                                       phase="ready", busy=False, mute_until=0)
        with patch.object(inputs, "feedback", new_callable=AsyncMock) as feedback:
            inputs.wake("local_zh")
            await inputs.feedback_task
            feedback.assert_awaited_once_with("voice_offline_zh.wav")

    async def test_final_health_probe_does_not_defer_reconnect(self):
        session = object.__new__(MonitoredLinkSession)
        session._ready = asyncio.Event()
        session._ready.set()
        session.registered_at = 1
        session._tasks = set()
        session.CHECK_INTERVAL = 0
        session.record = Mock()

        async def reader_closed():
            session._link_ended = True
            raise ConnectionError("session ended")

        session._identity_check = AsyncMock(side_effect=reader_closed)
        await asyncio.wait_for(session._check_connection(), timeout=1)
        session._identity_check.assert_awaited_once()
        session.record.assert_not_called()
