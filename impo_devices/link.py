"""Application-level liveness for the pinned Impo SDK; never retries actions.

The SDK already checks WebSocket pings. These checks additionally require a
registration acknowledgement and a response over the encrypted HTTP channel.
Uses the pinned SDK's Apache-2.0/MIT LinkSession/_Request implementation; see
vendor/impo_gadget_sdk for Meta Platforms copyright and license notices.
"""
from __future__ import annotations

import asyncio
from datetime import datetime, timezone
import logging
import time

from .sdk import sdk_imports
sdk_imports()

from impogadget.link_client import LinkSession, _Request, _UpgradeRejected

log = logging.getLogger(__name__)


async def tolerant_connect(url, headers):
    """Keep a short latency spike from tearing down a usable control link."""
    from websockets.asyncio.client import connect
    from websockets.exceptions import InvalidStatus
    from impogadget.impo_api import user_agent
    try:
        return await connect(url, additional_headers=headers, user_agent_header=user_agent(),
                             open_timeout=45, ping_interval=20, ping_timeout=60,
                             close_timeout=5, max_size=None)
    except InvalidStatus as error:
        if error.response.status_code in (401, 403):
            raise _UpgradeRejected(error.response.status_code) from None
        raise


class MonitoredLinkSession(LinkSession):
    REGISTER_TIMEOUT = 45.0
    CHECK_INTERVAL = 45.0
    CHECK_TIMEOUT = 30.0
    CHECK_FAILURE_LIMIT = 3
    ACTION_DRAIN_TIMEOUT = 25.0

    def __init__(self, *, recorder=None, **kwargs):
        self._recorder = recorder
        if kwargs.get("connect") is None:
            kwargs["connect"] = tolerant_connect
        super().__init__(**kwargs)
        self._ready = asyncio.Event()
        self._monitor = None
        self._state = {"state": "connecting"}
        self._last_control_received = 0.0

    def record(self, state=None, **fields):
        if state:
            self._state["state"] = state
        self._state.update(fields)
        self._state["updated_at"] = datetime.now(timezone.utc).isoformat()
        if self._recorder is not None:
            self._recorder(dict(self._state))

    async def run(self, stop):
        self.record("connecting")
        try:
            return await super().run(stop)
        finally:
            if self._monitor:
                self._monitor.cancel()
                await asyncio.gather(self._monitor, return_exceptions=True)
            self.record("disconnected")

    async def _open_control_stream(self):
        await super()._open_control_stream()
        self.record("awaiting_registration")
        self._monitor = asyncio.create_task(self._check_connection())

    def _handle(self, message):
        self._last_control_received = time.monotonic()
        result = super()._handle(message)
        if message.get("id") == self._register_id and message.get("method") is None:
            if self.registered_at is not None:
                self.record("registered", last_registration_at=datetime.now(timezone.utc).isoformat())
            self._ready.set()
        return result

    async def _read_loop(self):
        try:
            return await super()._read_loop()
        finally:
            self._link_ended = True

    async def _identity_check(self):
        # Read-only protocol endpoint. No message to the agent and no device
        # command, photo, wake, or motor call is involved.
        request = self._transport.encrypt_http_request("GET", "/identity")
        response = _Request(asyncio.get_running_loop().create_future())
        self._requests[request.stream_id] = response
        try:
            await self._send_frames(request.frames)
            status, _ = await asyncio.wait_for(response.done, self.CHECK_TIMEOUT)
            if status != 200:
                raise ConnectionError(f"Encrypted identity check returned HTTP {status}")
        finally:
            self._requests.pop(request.stream_id, None)

    async def _check_connection(self):
        try:
            await asyncio.wait_for(self._ready.wait(), self.REGISTER_TIMEOUT)
            if self.registered_at is None:
                raise ConnectionError("Registration was rejected")
            failures = 0
            while not getattr(self, "_link_ended", False):
                await asyncio.sleep(self.CHECK_INTERVAL)
                if any(not task.done() for task in self._tasks):
                    continue
                started = time.monotonic()
                try:
                    await self._identity_check()
                except Exception as error:
                    if getattr(self, "_link_ended", False):
                        return
                    # A control command received while this probe waited is
                    # stronger evidence of liveness than the probe timeout.
                    if self._last_control_received >= started:
                        failures = 0
                        self.record("registered", consecutive_check_failures=0,
                                    last_check_error=type(error).__name__)
                        continue
                    failures += 1
                    self.record("suspect", consecutive_check_failures=failures,
                                last_check_error=type(error).__name__)
                    if failures < self.CHECK_FAILURE_LIMIT:
                        log.warning("Encrypted check failed (%s), %d/%d; keeping connection for another check",
                                    type(error).__name__, failures, self.CHECK_FAILURE_LIMIT)
                        continue
                    raise
                failures = 0
                self.record("registered", consecutive_check_failures=0,
                            last_channel_check_at=datetime.now(timezone.utc).isoformat())
        except asyncio.CancelledError:
            raise
        except Exception as error:
            self.record("degraded", failure_type=type(error).__name__)
            log.warning("Encrypted channel check failed (%s); reconnecting without replaying commands", type(error).__name__)
            # An action can arrive while a check is in flight. Give that
            # bounded action time to finish instead of cutting its response.
            pending = [task for task in self._tasks if not task.done()]
            if pending:
                await asyncio.wait(pending, timeout=self.ACTION_DRAIN_TIMEOUT)
            await self._ws.close()

    async def _invoke(self, message):
        command = message.get("command")
        self.record(last_command=command if isinstance(command, str) else "invalid",
                    last_command_received_at=datetime.now(timezone.utc).isoformat())
        try:
            await super()._invoke(message)
            # A successful WebSocket write is not a server delivery receipt.
            self.record(last_result_written_at=datetime.now(timezone.utc).isoformat(),
                        result_delivery="written_to_socket_not_server_acknowledged")
        except asyncio.CancelledError:
            raise
        except Exception as error:
            self.record(result_delivery="unknown", result_failure_type=type(error).__name__)
            log.warning("Result write failed (%s); outcome unknown, command not replayed", type(error).__name__)
            await self._ws.close()


async def run_link_with_uplink(session, stop, worker_factory, *, required=True, retry_delay=5):
    """Use the original registered link, and couple both task lifetimes.

    Required workers close the link on failure. Optional workers retire their
    tasks and re-open their subscription while preserving device control.
    Durable ledgers prevent replay of a consumed submission.
    """
    local_stop = asyncio.Event()
    worker = None

    async def relay_stop():
        await stop.wait()
        local_stop.set()

    async def consume():
        nonlocal worker
        while session.registered_at is None:
            if local_stop.is_set():
                return
            await asyncio.sleep(.05)
        if local_stop.is_set():
            return
        while not local_stop.is_set():
            try:
                worker = worker_factory()
                await worker.run(local_stop)
                if not local_stop.is_set():
                    raise RuntimeError("Uplink worker ended before its link")
                return
            except asyncio.CancelledError:
                raise
            except Exception as error:
                if required:
                    raise
                log.warning("Optional task channel unavailable (%s); keeping device control and restoring subscription", type(error).__name__)
                try:
                    if worker is not None:
                        await worker.close()
                except Exception as close_error:
                    # Retrying after incomplete cleanup could leave two owners.
                    log.warning("Optional task cleanup failed (%s)", type(close_error).__name__)
                    await local_stop.wait()
                    return
                finally:
                    worker = None
                try:
                    await asyncio.wait_for(local_stop.wait(), timeout=retry_delay)
                except asyncio.TimeoutError:
                    pass

    link = asyncio.create_task(session.run(local_stop))
    consumer = asyncio.create_task(consume())
    relay = asyncio.create_task(relay_stop())
    try:
        done, _ = await asyncio.wait({link, consumer}, return_when=asyncio.FIRST_COMPLETED)
        if consumer in done:
            consumer.result()
        if link in done:
            return link.result()
        local_stop.set()
        return await asyncio.wait_for(asyncio.shield(link), 5)
    finally:
        local_stop.set()
        consumer.cancel()
        relay.cancel()
        await asyncio.gather(consumer, relay, return_exceptions=True)
        try:
            if worker is not None:
                await worker.close()
        finally:
            try:
                await asyncio.wait_for(asyncio.shield(link), 5)
            except BaseException:
                link.cancel()
                await asyncio.gather(link, return_exceptions=True)

