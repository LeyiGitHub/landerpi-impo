"""Bounded /chat/subscribe and one-shot text submission on a paired Noise link.

This adapter uses the pinned official SDK's stream multiplexer. It never
executes tools, generates audio, retries a turn or declares a turn complete.
The caller must freeze the single turn owner before submitting final ASR and
use one playback coordinator for returned final-message records.
"""
from __future__ import annotations

import asyncio
import json
import math
import re

from .sdk import sdk_imports
from .turns import TurnError, TurnReducer

MAX_LINE = 512 * 1024
MAX_ACK = 64 * 1024
MAX_QUEUED = 64


class ChatError(RuntimeError):
    """Credential-free protocol or local state failure."""


class SubmissionUnknown(ChatError):
    """Submission may have reached the server; never transparently retry it."""


def _timeout(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not 0 < value <= 120:
        raise TurnError("Use a finite timeout greater than zero and at most 120 seconds")
    return value


class _Response:
    def __init__(self):
        self.done = asyncio.get_running_loop().create_future()
        self.status = None
        self.body = bytearray()

    def on_frame(self, frame):
        if self.done.done():
            return
        if frame.kind == "reset":
            self.done.set_exception(ChatError("Chat request stream reset"))
            return
        if frame.kind == "response":
            if self.status is not None:
                self.done.set_exception(ChatError("Repeated chat response headers"))
                return
            self.status = frame.value.status
            data, ended = frame.value.body, frame.value.end_body
        elif frame.kind == "body_chunk" and self.status is not None:
            data, ended = frame.value.data, frame.value.end_body
        else:
            self.done.set_exception(ChatError("Chat body arrived before response headers"))
            return
        self.body.extend(data)
        if len(self.body) > MAX_ACK:
            self.done.set_exception(ChatError("Chat ACK exceeds limit"))
        elif ended:
            self.done.set_result((self.status, bytes(self.body)))


class _Subscription:
    def __init__(self, channel):
        self.channel = channel
        loop = asyncio.get_running_loop()
        self.ready = loop.create_future()
        self.done = loop.create_future()
        self.done.add_done_callback(self._ended)
        self.status = None
        self.buffer = bytearray()

    def _ended(self, future):
        # LinkSession terminates pending requests via this future on disconnect.
        error = ChatError("Reply subscription ended; reconnect explicitly")
        if not future.cancelled():
            future.exception()  # consume SDK cleanup failures without logging them
        if self.channel.error is None:
            self.channel.error = error
        self.channel.changed.set()
        if not self.ready.done():
            self.ready.set_exception(error)

    def fail(self, message):
        if not self.done.done():
            self.channel.error = ChatError(message)
            self.done.set_result(None)
            self.channel.changed.set()
            if not self.ready.done():
                self.ready.set_exception(self.channel.error)

    def on_frame(self, frame):
        if self.done.done():
            return
        try:
            if frame.kind == "reset":
                raise ChatError("Reply subscription reset")
            if frame.kind == "response":
                if self.status is not None:
                    raise ChatError("Repeated subscription response headers")
                self.status = frame.value.status
                if not 200 <= self.status < 300:
                    raise ChatError("Reply subscription refused")
                data, ended = frame.value.body, frame.value.end_body
                self.ready.set_result(None)
            elif frame.kind == "body_chunk" and self.status is not None:
                data, ended = frame.value.data, frame.value.end_body
            else:
                raise ChatError("Subscription body arrived before response headers")
            # Split before accumulating: one frame may contain many small lines.
            for part in bytes(data).splitlines(keepends=True):
                self.buffer.extend(part)
                if len(self.buffer) > MAX_LINE:
                    raise ChatError("Reply event exceeds limit")
                if self.buffer.endswith(b"\n"):
                    self._line(bytes(self.buffer).rstrip(b"\r\n"))
                    self.buffer.clear()
            if ended:
                if self.buffer:
                    self._line(bytes(self.buffer))
                    self.buffer.clear()
                self.done.set_result(None)
        except (ChatError, TurnError, UnicodeError, ValueError):
            self.fail("Invalid or unconsumable reply subscription")

    def _line(self, line):
        if not line.strip():
            return  # blank keepalive, no turn completion inference
        event = json.loads(line.decode("utf-8"))
        rows = self.channel.reducer.feed_event(event, **self.channel.reducer.scope)
        self.channel._queue(rows)


class ChatChannel:
    """One account/node/session, one active turn, on one registered SDK link.

    Construct from authenticated deployment scope, never from incoming event
    claims. Keep the enclosing runtime's identity process lock for its lifetime.
    Persist the reducer state outside the repository and reuse it on restart.
    A network failure or task cancellation permanently consumes a submission ID.
    """

    def __init__(self, session, reducer: TurnReducer):
        if session._device.node_id != reducer.scope["node_id"]:
            raise TurnError("Paired transport and reducer node differ")
        if reducer.path is None:
            raise TurnError("Network chat requires durable turn state")
        if not re.fullmatch(r"[A-Za-z0-9-]{1,64}", reducer.scope["session_id"]):
            raise TurnError("Use a stable explicit SDK-compatible session ID")
        self.session, self.reducer = session, reducer
        self.durable_replies = getattr(reducer, "delivery_contract", None) == "impo-reply-outbox-v1"
        self.subscription = None
        self.stream_id = None
        self.error = None
        self.replies = []
        self.changed = asyncio.Event()
        self.submit_lock = asyncio.Lock()

    @staticmethod
    def _headers(*, request_id=None, subscribe=False):
        sdk_imports()
        from impogadget.noise.envelope import Header
        from impogadget.link_client import APP_ID
        result = [Header("Content-Type", "application/json"), Header("x-app-id", APP_ID)]
        if subscribe:
            result.append(Header("Accept", "application/x-ndjson"))
        if request_id is not None:
            result.append(Header("x-request-id", request_id))
        return result

    async def start(self, *, timeout=10):
        _timeout(timeout)
        if self.subscription is not None:
            raise ChatError("Use a new channel after subscription ends; no automatic reconnect")
        if self.session.registered_at is None:
            raise ChatError("Register the authenticated device link before subscribing")
        self.subscription = _Subscription(self)
        encrypted = self.session._transport.encrypt_http_request(
            "POST", "/chat/subscribe", b"{}", headers=self._headers(subscribe=True))
        self.stream_id = encrypted.stream_id
        self.session._requests[self.stream_id] = self.subscription
        try:
            await self.session._send_frames(encrypted.frames)
            await asyncio.wait_for(asyncio.shield(self.subscription.ready), timeout)
            if self.error or self.subscription.done.done():
                raise ChatError("Subscription is not live")
        except BaseException:
            await self.close()
            raise

    def _queue(self, rows):
        if self.durable_replies:
            # Correlation and outbox are already committed in one reducer save.
            # Notifications may be lost; next_reply always checks durable state.
            if rows:
                self.changed.set()
            return
        if len(self.replies) + len(rows) > MAX_QUEUED:
            raise ChatError("Final reply queue is full; stop the local turn")
        self.replies.extend(rows)
        if rows:
            self.changed.set()

    async def submit(self, request_id, message, *, timeout=30):
        _timeout(timeout)
        if not isinstance(request_id, str):
            raise TurnError("Use a stable string request ID")
        if not isinstance(message, str) or not message.strip() or len(message.encode()) > 16 * 1024:
            raise TurnError("Submit one bounded nonempty final text")
        async with self.submit_lock:
            if (self.subscription is None or self.error or self.subscription.done.done() or
                    not self.subscription.ready.done()):
                raise ChatError("A live reply subscription is required before submission")
            if request_id in self.reducer.state["requests"]:
                raise TurnError("Submission ID already consumed; do not resubmit")
            # Durable intent precedes all network effects. Even a crash before
            # the write is intentionally treated as possibly submitted.
            self.reducer.begin(request_id)
            body = json.dumps({"message": message, "output_modality": "text",
                               "device_id": self.reducer.scope["node_id"],
                               "session_id": self.reducer.scope["session_id"]}).encode()
            request = _Response()
            stream_id = None
            try:
                encrypted = self.session._transport.encrypt_http_request(
                    "POST", "/chat/stream", body, headers=self._headers(request_id=request_id))
                stream_id = encrypted.stream_id
                self.session._requests[stream_id] = request
                await self.session._send_frames(encrypted.frames)
                status, data = await asyncio.wait_for(request.done, timeout)
                if not 200 <= status < 300:
                    raise ChatError("Chat submission refused; ID remains consumed")
                ack = json.loads(data)
                self._queue(self.reducer.accept_ack(request_id, ack))
                return {"status": "accepted", "request_id": request_id,
                        "reply_completed": False}
            except asyncio.CancelledError:
                self.reducer.close(request_id, reason="cancelled")
                raise
            except Exception as error:
                self.reducer.close(request_id, reason="timed_out" if isinstance(error, TimeoutError) else "closed")
                raise SubmissionUnknown("Chat submission outcome cannot be safely replayed") from None
            finally:
                if stream_id is not None:
                    self.session._requests.pop(stream_id, None)
                if not request.done.done():
                    request.done.cancel()
                elif not request.done.cancelled():
                    request.done.exception()

    async def next_reply(self, *, timeout=30):
        _timeout(timeout)
        async def take():
            while True:
                if self.error:
                    raise self.error
                if self.durable_replies:
                    row = self.reducer.peek_reply()
                    if row is not None:
                        return row
                if self.replies:
                    return self.replies.pop(0)
                self.changed.clear()
                await self.changed.wait()
        # A quiet interval is only a local wait timeout; never mark turn done.
        return await asyncio.wait_for(take(), timeout)

    def close_turn(self, request_id, *, reason="closed"):
        self.reducer.close(request_id, reason=reason)
        self.replies = [row for row in self.replies if row["request_id"] != request_id]

    def cancel(self, request_id):
        self.close_turn(request_id, reason="cancelled")
        # Local cancellation suppresses output. There is no proven server-agent
        # cancellation contract here; never infer remote tool cancellation.

    async def close(self, *, cancel_active=None):
        # Legacy callers retain their old local-cancel behavior. Durable users
        # close the transport by default and retain ready/unconfirmed replies;
        # cancel() or cancel_active=True is an explicit local turn decision.
        if cancel_active is None:
            cancel_active = not self.durable_replies
        active = self.reducer.state["active"]
        if cancel_active and active and self.reducer.status in {"awaiting_ack", "accepted"}:
            self.cancel(active["request_id"])
        self.replies.clear()
        self.error = ChatError("Reply channel closed locally")
        self.changed.set()
        if self.subscription is not None:
            self.session._requests.pop(self.stream_id, None)
            if not self.subscription.done.done():
                self.subscription.done.set_result(None)
            if not self.subscription.ready.done():
                self.subscription.ready.cancel()
            try:
                frames = self.session._transport.encrypt_reset(self.stream_id, reason="local unsubscribe")
                await asyncio.wait_for(self.session._send_frames(frames), 2)
            except Exception:
                pass  # reset is best effort; never a server turn-cancel receipt
