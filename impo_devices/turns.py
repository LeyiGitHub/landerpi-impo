"""Pure Gadget chat correlation; no network, ASR, tool execution or playback.

Wire evidence: impoai/impo-gadget-sdk@f554294432dc0af7c5aadbbfa916e5b212f5503c,
esp32/components/impo/impo_chat_link.c and arcs/gadget/gadget_voice_logic.c.
A final message is not an authoritative end-of-turn event. The caller must
explicitly close/cancel a turn and must obtain scope from its authenticated
pairing/transport, never from an untrusted incoming event.
"""
from __future__ import annotations

import json
from pathlib import Path

from .authorize import save_private

MAX_IDS = 10000
MAX_PENDING = 64
MAX_TEXT = 64 * 1024


class TurnError(ValueError):
    pass


def _id(value):
    if not isinstance(value, str) or not 1 <= len(value) <= 160 or any(ord(c) < 32 for c in value):
        raise TurnError("A bounded stable protocol identifier is required")
    return value


class TurnReducer:
    """Emit each correlated final message at most once within durable scope.

    Returned values are evidence records for a future integration. Persisting
    emission is not a playback receipt or an exactly-once delivery guarantee.
    The bounded tombstone store fails closed instead of evicting old IDs and
    accidentally admitting cancelled/replayed responses.
    """

    def __init__(self, *, account_ref, node_id, session_id, state_path=None):
        self.scope = {"account_ref": _id(account_ref), "node_id": _id(node_id), "session_id": _id(session_id)}
        self.path = Path(state_path) if state_path is not None else None
        self.state = {"version": 1, "scope": self.scope, "active": None,
                      "requests": {}, "parents": {}, "emitted": {}, "pending": {}}
        if self.path is not None and self.path.exists():
            if self.path.is_symlink() or self.path.stat().st_size > 16 * 1024 * 1024:
                raise TurnError("Invalid turn state file")
            try:
                loaded = json.loads(self.path.read_text())
            except (OSError, ValueError):
                raise TurnError("Cannot read existing turn state; it must not be silently reset") from None
            if (not isinstance(loaded, dict) or loaded.get("version") != 1 or
                    loaded.get("scope") != self.scope or
                    not all(isinstance(loaded.get(k), dict) for k in ("requests", "parents", "emitted", "pending"))):
                raise TurnError("Turn state belongs to another account, node or session, or is invalid")
            self.state = loaded

    def _save(self):
        if any(len(self.state[k]) > MAX_IDS for k in ("requests", "parents", "emitted")):
            raise TurnError("Turn history limit reached; preserve this state and explicitly start a new session")
        if self.path is not None:
            save_private(self.path, self.state)

    @property
    def status(self):
        active = self.state["active"]
        return active["status"] if active else "idle"

    def begin(self, request_id):
        request_id = _id(request_id)
        active = self.state["active"]
        if active and active["request_id"] == request_id and active["status"] in {"awaiting_ack", "accepted"}:
            return
        if active and active["status"] in {"awaiting_ack", "accepted"}:
            raise TurnError("Explicitly close or cancel the existing turn first")
        if request_id in self.state["requests"]:
            raise TurnError("A closed or cancelled request ID cannot be reused")
        self.state["active"] = {"request_id": request_id, "status": "awaiting_ack", "ack_ids": []}
        self.state["requests"][request_id] = "awaiting_ack"
        self.state["pending"] = {}
        self._save()

    def accept_ack(self, request_id, response):
        active = self._active(request_id)
        if active["status"] not in {"awaiting_ack", "accepted"}:
            raise TurnError("An inactive turn cannot accept an ACK")
        if not isinstance(response, dict):
            raise TurnError("Invalid submission ACK")
        ack = response.get("result", response)
        if not isinstance(ack, dict):
            raise TurnError("Invalid submission ACK")
        ids = [_id(ack.get("message_id"))]
        if ack.get("reply_to_message_id"):
            ids.append(_id(ack["reply_to_message_id"]))
        ids = list(dict.fromkeys(ids))
        if active["ack_ids"] and active["ack_ids"] != ids:
            raise TurnError("Conflicting ACK for the same request")
        if any(self.state["parents"].get(parent, request_id) != request_id for parent in ids):
            raise TurnError("ACK reuses a parent owned by another turn")
        active["ack_ids"] = ids
        active["status"] = "accepted"
        self.state["requests"][request_id] = "accepted"
        for parent in ids:
            self.state["parents"][parent] = request_id
        ready = self._drain()
        self._save()
        return ready

    def _active(self, request_id):
        active = self.state["active"]
        if not active or active["request_id"] != request_id:
            raise TurnError("Request does not own the current turn")
        return active

    def cancel(self, request_id):
        self.close(request_id, reason="cancelled")

    def close(self, request_id, *, reason="closed"):
        if reason not in {"closed", "cancelled", "timed_out"}:
            raise TurnError("Use an explicit local close reason")
        active = self._active(request_id)
        if active["status"] in {"closed", "cancelled", "timed_out"}:
            return
        active["status"] = reason
        self.state["requests"][request_id] = reason
        self.state["pending"] = {}
        self._save()

    def feed_event(self, event, *, account_ref, node_id, session_id):
        """Consume a decoded NDJSON event from a trusted, matching transport.

        Full final text is required. Incremental text alone is never assembled
        into playable output: absent/replayed delta sequence metadata cannot
        establish that an assembled string is complete and duplicate-free.
        """
        if {"account_ref": account_ref, "node_id": node_id, "session_id": session_id} != self.scope:
            raise TurnError("Incoming transport does not own this reducer scope")
        active = self.state["active"]
        if not active or active["status"] not in {"awaiting_ack", "accepted"}:
            return []
        if not isinstance(event, dict) or event.get("type") != "event":
            return []
        payload = event.get("payload")
        if not isinstance(payload, dict):
            return []
        kind = event.get("event") or payload.get("event_name") or payload.get("event")
        if kind not in {"delta.message_start", "delta.text_append", "delta.message_done", "message.assistant"}:
            return []  # device receipts, tool events and user messages are not replies
        message_id = payload.get("message_id") or payload.get("id") or event.get("message_id")
        try:
            message_id = _id(message_id)
        except TurnError:
            return []
        if message_id in self.state["emitted"]:
            return []
        parent = payload.get("reply_to_message_id") or payload.get("parent_message_id")
        if parent is not None:
            try:
                parent = _id(parent)
            except TurnError:
                return []
            previous_owner = self.state["parents"].get(parent)
            if previous_owner is not None and previous_owner != active["request_id"]:
                return []  # cancelled/closed turns stay quarantined on replay
            if active["ack_ids"] and parent not in active["ack_ids"]:
                return []
        pending = self.state["pending"]
        if message_id not in pending:
            if len(pending) >= MAX_PENDING:
                raise TurnError("Provisional reply buffer is full; no output was adopted")
            pending[message_id] = {"parent": None, "final": False, "text": None}
        row = pending[message_id]
        if row["parent"] and parent and row["parent"] != parent:
            raise TurnError("Assistant message changed its parent")
        if parent:
            row["parent"] = parent
        if kind in {"delta.message_done", "message.assistant"} and payload.get("display_text_ready", True) is True:
            text = next((payload[key] for key in ("display_text", "content", "text")
                         if isinstance(payload.get(key), str) and payload[key]), None)
            if text and len(text.encode("utf-8")) <= MAX_TEXT:
                row.update({"final": True, "text": text})
        ready = self._drain()
        self._save()
        return ready

    def _drain(self):
        active = self.state["active"]
        if active["status"] != "accepted":
            return []
        ready = []
        for message_id, row in list(self.state["pending"].items()):
            if row["parent"] and row["parent"] not in active["ack_ids"]:
                del self.state["pending"][message_id]
                continue
            if row["final"] and row["parent"] in active["ack_ids"] and message_id not in self.state["emitted"]:
                ready.append({**self.scope, "request_id": active["request_id"], "message_id": message_id,
                              "parent_message_id": row["parent"], "text": row["text"]})
                self.state["emitted"][message_id] = active["request_id"]
                del self.state["pending"][message_id]
        return ready
