"""Finite voice notes/TTS on Reachy's original authenticated IMPO link."""
import asyncio
import base64
import hashlib
import io
import json
import os
from pathlib import Path
import re
import socket
import sqlite3
import stat
import struct
import time
import uuid
import wave

from impo_devices.chat import ChatChannel
from impo_devices.turns import TurnReducer

MAX_WAV = 16_000 * 2 * 20 + 4096
MAX_LINE = 1_000_000
MAX_AUDIO = 8 * 1024 * 1024


class HTTPError(RuntimeError):
    def __init__(self, status, body):
        self.details = {'http_status': status}
        try:
            value = json.loads(body)
        except (ValueError, UnicodeError):
            value = None
        if isinstance(value, dict):
            self.details['error_fields'] = list(value)[:12]
            for field in ('error_title', 'backend_error_code', 'code', 'error'):
                code = value.get(field)
                if isinstance(code, str) and re.fullmatch(r'[A-Za-z0-9_.: -]{1,160}', code):
                    self.details[field] = code
        super().__init__('impo_http_' + str(status))


class Response:
    def __init__(self, limit):
        self.done = asyncio.get_running_loop().create_future()
        self.status = None
        self.data = bytearray()
        self.limit = limit

    def on_frame(self, frame):
        if self.done.done():
            return
        if frame.kind == 'reset':
            self.done.set_exception(RuntimeError('impo_stream_reset'))
            return
        if frame.kind == 'response' and self.status is None:
            self.status = frame.value.status
            data = frame.value.body
        elif frame.kind == 'body_chunk' and self.status is not None:
            data = frame.value.data
        else:
            self.done.set_exception(RuntimeError('invalid_impo_response_sequence'))
            return
        self.data.extend(data)
        if len(self.data) > self.limit:
            self.done.set_exception(ValueError('impo_response_too_large'))
        elif frame.value.end_body:
            if 200 <= self.status < 300:
                self.done.set_result(bytes(self.data))
            else:
                self.done.set_exception(HTTPError(self.status, bytes(self.data)))


async def post(session, path, body, headers, limit):
    # These are finite JSON requests. Match the SDK's send_chat framing:
    # include the complete body and end_body in the application request.
    # NoiseTransport itself fragments large encrypted messages. /link-control's
    # open-body stream is a different protocol and must not be copied here.
    start = session._transport.encrypt_http_request('POST', path, body, headers=headers)
    response = Response(limit)
    key = start.stream_id
    session._requests[key] = response
    try:
        async with asyncio.timeout(45):
            await session._send_frames(start.frames)
            return await response.done
    finally:
        session._requests.pop(key, None)
        if not response.done.done():
            response.done.cancel()
        elif not response.done.cancelled():
            response.done.exception()


def check_wave(data):
    if not 44 < len(data) <= MAX_WAV:
        raise ValueError('voice_clip_size')
    with wave.open(io.BytesIO(data)) as source:
        if (source.getnchannels(), source.getsampwidth(), source.getframerate()) != (1, 2, 16000):
            raise ValueError('voice_requires_mono_pcm16_16000')
        if not 3200 <= source.getnframes() <= 320000:
            raise ValueError('voice_requires_0.2_to_20_seconds')
        raw = source.readframes(source.getnframes())
        if len(raw) != source.getnframes() * 2:
            raise ValueError('truncated_voice_clip')
    # The voice-note endpoint is sensitive to optional RIFF chunks such as
    # macOS afconvert's FLLR padding. Submit the minimal PCM WAV we also create
    # for native microphone turns, rather than forwarding arbitrary containers.
    out = io.BytesIO()
    with wave.open(out, 'wb') as target:
        target.setnchannels(1)
        target.setsampwidth(2)
        target.setframerate(16000)
        target.writeframes(raw)
    return out.getvalue()


class ImpoVoiceWorker:
    def __init__(self, session, *, account_ref, node_id, state, socket_path, session_id="reachy-impo-voice-v1"):
        self.session, self.account, self.node = session, account_ref, node_id
        self.session_id = session_id
        self.state, self.path = Path(state), Path(socket_path)
        self.db = sqlite3.connect(self.state / 'voice-operations.sqlite3')
        self.db.execute('CREATE TABLE IF NOT EXISTS operations (id TEXT PRIMARY KEY, digest TEXT, state TEXT, metadata TEXT)')
        self.db.execute("UPDATE operations SET state='unknown' WHERE state='dispatching'")
        self.db.execute('CREATE TABLE IF NOT EXISTS tts_operations (id TEXT PRIMARY KEY, digest TEXT, state TEXT, metadata TEXT)')
        self.db.execute("UPDATE tts_operations SET state='unknown' WHERE state='dispatching'")
        self.db.commit()
        self.server = None
        self.clients = set()
        self.busy = False
        self.closed = False

    async def synthesize_reply(self, text, headers, deadline):
        async with asyncio.timeout_at(deadline):
            return await post(self.session, '/tts', json.dumps({'text': text}).encode(), headers, MAX_AUDIO)

    async def reply(self, key, data, *, transcript=None, synthesize=True):
        uuid.UUID(key)
        if type(synthesize) is not bool:
            raise ValueError('invalid_synthesis_option')
        data = check_wave(data)
        if transcript is not None and (
                not isinstance(transcript, str) or not transcript.strip() or len(transcript) > 4000):
            raise ValueError('invalid_voice_transcript')
        digest = hashlib.sha256(data).hexdigest()
        old = self.db.execute('SELECT digest,state,metadata FROM operations WHERE id=?', (key,)).fetchone()
        if old:
            if old[0] != digest:
                raise ValueError('voice_id_conflict')
            return {'ok': False, 'state': old[1], 'duplicate': True,
                    'error': 'voice_id_already_consumed_no_replay', 'request_id': key}
        if self.busy:
            return {'ok': False, 'error': 'impo_voice_busy', 'not_dispatched': True}
        self.busy = True
        channel = None
        stage = 'subscription'
        started = time.monotonic()
        try:
            reducer = TurnReducer(account_ref=self.account, node_id=self.node,
                session_id=self.session_id, state_path=self.state / 'voice-turns.json')
            if reducer.status in {'awaiting_ack', 'accepted'}:
                reducer.close(reducer.state['active']['request_id'], reason='cancelled')
            channel = ChatChannel(self.session, reducer)
            await channel.start(timeout=15)
            subscribed = time.monotonic()
            self.db.execute('INSERT INTO operations VALUES (?,?,?,?)',
                (key, digest, 'dispatching', json.dumps({'started_at': time.time()})))
            self.db.commit()
            reducer.begin(key)
            body = {'device_id': self.node, 'session_id': self.session_id,
                    'message': transcript or '', 'output_modality': 'text'}
            if transcript is None:
                body['items'] = [{'type': 'file', 'mime_type': 'audio/wav', 'filename': 'voice.wav',
                                  'data_base64': base64.b64encode(data).decode()}]
            deadline = asyncio.get_running_loop().time() + 80
            async with asyncio.timeout_at(deadline):
                stage = 'submission_ack'
                ack = await post(self.session, '/chat/stream', json.dumps(body).encode(),
                    channel._headers(request_id=key), 65536)
                channel._queue(reducer.accept_ack(key, json.loads(ack)))
                acknowledged = time.monotonic()
                stage = 'correlated_reply'
                row = await channel.next_reply(timeout=60)
                text = row['text']
                if not isinstance(text, str) or not text.strip() or len(text) > 4000:
                    raise ValueError('impo_reply_text_limit')
            answered = time.monotonic()
            stage = 'tts'
            audio = await self.synthesize_reply(text, channel._headers(), deadline) if synthesize else b''
            if synthesize and not audio:
                raise ValueError('empty_impo_tts')
            meta = {'request_id': key, 'reply_message_id': row.get('message_id'),
                    'finished_at': time.time(), 'audio_bytes': len(audio),
                    'timing_ms': {'subscribe': round(1000*(subscribed-started)),
                                  'ack': round(1000*(acknowledged-subscribed)),
                                  'agent': round(1000*(answered-acknowledged)),
                                  'tts': round(1000*(time.monotonic()-answered))},
                    'text_chars': len(text), 'physical_playback_verified': False}
            if not synthesize:
                meta['synthesis_deferred'] = True
            self.db.execute('UPDATE operations SET state=?,metadata=? WHERE id=?', ('replied', json.dumps(meta), key))
            self.db.commit()
            # Audio/text are passed once in memory, not retained in the journal.
            result = {'ok': True, 'state': 'replied', 'request_id': key, 'text': text, 'metadata': meta}
            if synthesize:
                result['audio_base64'] = base64.b64encode(audio).decode()
            else:
                result['synthesis_deferred'] = True
            return result
        except asyncio.CancelledError:
            self._finish(key, 'cancelled', 'local_wait_cancelled_remote_tools_not_revoked')
            raise
        except Exception as error:
            # Keep only bounded adapter codes, never a server response body.
            code = str(error) if str(error).startswith(('impo_', 'invalid_impo_', 'empty_impo_')) else type(error).__name__
            code = code[:100]
            self._finish(key, 'unknown', code)
            return {'ok': False, 'request_id': key, 'state': 'unknown',
                    'error': code, 'failed_stage': stage, 'not_retried': True,
                    'details': error.details if isinstance(error, HTTPError) else {}}
        finally:
            if channel:
                if (channel.reducer.state.get('active') or {}).get('request_id') == key:
                    channel.close_turn(key, reason='closed')
                await channel.close()
            self.busy = False

    def _finish(self, key, state, reason):
        self.db.execute('UPDATE operations SET state=?,metadata=? WHERE id=?',
                        (state, json.dumps({'reason': reason, 'finished_at': time.time()}), key))
        self.db.commit()

    async def tts(self, key, text):
        """Finite, explicitly requested speech; never submit text to an agent."""
        uuid.UUID(key)
        if (not isinstance(text, str) or not text.strip() or len(text) > 500 or
                any(ord(c) < 32 and c not in '\n\t' for c in text)):
            raise ValueError('tts_requires_1_to_500_text_characters')
        digest = hashlib.sha256(text.encode()).hexdigest()
        old = self.db.execute('SELECT digest,state FROM tts_operations WHERE id=?', (key,)).fetchone()
        if old:
            if old[0] != digest:
                raise ValueError('tts_id_conflict')
            return {'ok': False, 'request_id': key, 'state': old[1], 'duplicate': True,
                    'error': 'tts_id_already_consumed_no_replay'}
        if self.busy:
            return {'ok': False, 'error': 'impo_voice_busy', 'not_dispatched': True}
        self.busy = True
        self.db.execute('INSERT INTO tts_operations VALUES (?,?,?,?)',
                        (key, digest, 'dispatching', json.dumps({'started_at': time.time()})))
        self.db.commit()
        state, reason = 'unknown', 'tts_outcome_unknown'
        try:
            audio = await post(self.session, '/tts', json.dumps({'text': text}).encode(),
                               ChatChannel._headers(request_id=key), MAX_AUDIO)
            if not audio:
                raise ValueError('empty_impo_tts')
            state, reason = 'synthesized', ''
            return {'ok': True, 'request_id': key, 'audio_base64': base64.b64encode(audio).decode(),
                    'audio_bytes': len(audio), 'text_chars': len(text), 'chat_submitted': False}
        except asyncio.CancelledError:
            state, reason = 'cancelled', 'local_tts_wait_cancelled'
            raise
        except Exception as error:
            reason = str(error) if isinstance(error, HTTPError) else type(error).__name__
            return {'ok': False, 'request_id': key, 'state': 'unknown',
                    'error': reason, 'not_retried': True}
        finally:
            self.db.execute('UPDATE tts_operations SET state=?,metadata=? WHERE id=?',
                (state, json.dumps({'reason': reason, 'finished_at': time.time()}), key))
            self.db.commit()
            self.busy = False

    async def client(self, reader, writer):
        task = asyncio.current_task()
        self.clients.add(task)
        job = disconnect = None
        try:
            sock = writer.get_extra_info('socket')
            uid = struct.unpack('3i', sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))[1]
            if uid != os.getuid() or len(self.clients) > 3:
                return
            packet = json.loads(await asyncio.wait_for(reader.readline(), 5))
            if packet == {'method': 'status'}:
                result = {'ok': True, 'ready': bool(self.session.registered_at), 'busy': self.busy}
            else:
                if isinstance(packet, dict) and set(packet) == {'method', 'id', 'text'} and packet['method'] == 'tts':
                    job = asyncio.create_task(self.tts(packet['id'], packet['text']))
                elif isinstance(packet, dict) and set(packet) == {'method', 'id', 'audio_base64'} and packet['method'] == 'reply':
                    if not isinstance(packet['audio_base64'], str) or len(packet['audio_base64']) > MAX_LINE - 1000:
                        raise ValueError('voice_packet_too_large')
                    data = base64.b64decode(packet['audio_base64'], validate=True)
                    job = asyncio.create_task(self.reply(packet['id'], data))
                else:
                    raise ValueError('invalid_voice_packet')
                disconnect = asyncio.create_task(reader.read(1))
                done, _ = await asyncio.wait({job, disconnect}, return_when=asyncio.FIRST_COMPLETED)
                if job not in done:
                    return
                result = job.result()
            writer.write(json.dumps(result, ensure_ascii=False).encode() + b'\n')
            await writer.drain()
        except (OSError, ValueError, asyncio.TimeoutError):
            pass
        finally:
            for item in (job, disconnect):
                if item and not item.done():
                    item.cancel()
            await asyncio.gather(*(x for x in (job, disconnect) if x), return_exceptions=True)
            writer.close()
            try:
                await writer.wait_closed()
            except OSError:
                pass
            self.clients.discard(task)

    async def run(self, stop):
        if self.path.exists() or self.path.is_symlink():
            info = self.path.lstat()
            if not stat.S_ISSOCK(info.st_mode) or info.st_uid != os.getuid():
                raise RuntimeError('unsafe_voice_socket')
            probe = socket.socket(socket.AF_UNIX)
            probe.settimeout(.25)
            try:
                probe.connect(str(self.path))
            except ConnectionRefusedError:
                self.path.unlink()
            else:
                raise RuntimeError('voice_socket_in_use')
            finally:
                probe.close()
        self.server = await asyncio.start_unix_server(self.client, str(self.path), limit=MAX_LINE)
        self.path.chmod(0o600)
        await stop.wait()

    async def close(self):
        if self.closed:
            return
        self.closed = True
        if self.server:
            self.server.close()
            await self.server.wait_closed()
            self.path.unlink(missing_ok=True)
        for task in list(self.clients):
            task.cancel()
        await asyncio.gather(*list(self.clients), return_exceptions=True)
        self.db.close()


class CombinedWorker:
    def __init__(self, task_worker, voice_worker):
        self.workers = [task_worker, voice_worker]
        self.tasks = []
        self.closed = False

    async def run(self, stop):
        self.tasks = [asyncio.create_task(w.run(stop)) for w in self.workers]
        done, _ = await asyncio.wait(self.tasks, return_when=asyncio.FIRST_COMPLETED)
        for task in done:
            task.result()

    async def close(self):
        if self.closed:
            return
        self.closed = True
        for task in self.tasks:
            task.cancel()
        await asyncio.gather(*self.tasks, return_exceptions=True)
        for worker in reversed(self.workers):
            await worker.close()
