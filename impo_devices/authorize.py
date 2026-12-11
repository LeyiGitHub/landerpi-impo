"""Official no-Bluetooth Gadget enrollment, with resumable consent polling.

Protocol source: impoai/impo commit 45cc0886917d8d864c957545ea4bbb7c5b89fa83,
contracts/developers.md. This is an independent implementation; the existing
Gadget SDK and existing devices' identities and credentials are untouched.
"""
from __future__ import annotations

import argparse
from datetime import datetime
import fcntl
import getpass
import hashlib
import json
import math
import os
from pathlib import Path
import re
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid

DEFAULT_API = "https://impo.ai/api/v1/developers"
MAX_BODY = 64 * 1024


class AuthorizationError(ValueError):
    """A bounded, credential-free error safe to show at the command line."""

    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


def validate_url(value: str) -> str:
    try:
        parsed = urllib.parse.urlsplit(value)
        parsed.port
    except (ValueError, TypeError):
        raise AuthorizationError("invalid_url", "Use a valid HTTPS API URL.") from None
    local = parsed.hostname in {"localhost", "127.0.0.1", "::1"}
    if (not parsed.hostname or parsed.username or parsed.password or parsed.query or
            parsed.fragment or not (parsed.scheme == "https" or (parsed.scheme == "http" and local))):
        raise AuthorizationError("invalid_url", "Use HTTPS; HTTP is allowed only on localhost.")
    return value.rstrip("/")


def save_private(path: Path, value: dict) -> None:
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    if path.parent.is_symlink() or path.is_symlink():
        raise AuthorizationError("unsafe_state", "State paths must not be symbolic links.")
    os.chmod(path.parent, 0o700)
    fd, temporary = tempfile.mkstemp(prefix=".enroll-", dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as output:
            json.dump(value, output, indent=2, allow_nan=False)
            output.write("\n")
            output.flush()
            os.fsync(output.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def _read_private(path: Path) -> dict | None:
    if not path.exists():
        return None
    if path.is_symlink():
        raise AuthorizationError("unsafe_state", "State paths must not be symbolic links.")
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (ValueError, OSError):
        raise AuthorizationError("invalid_state", "Cannot read enrollment state; inspect it before restarting setup.") from None
    if not isinstance(value, dict):
        raise AuthorizationError("invalid_state", "Invalid enrollment state.")
    os.chmod(path, 0o600)
    return value


def _delay(value, default=10) -> float:
    try:
        value = float(value)
    except (TypeError, ValueError):
        return default
    return max(10, value) if math.isfinite(value) else default


def request(api: str, path: str, token: str, body: dict) -> tuple[int, dict, float]:
    """Return status/body/delay; never include server bodies or URLs in errors."""
    req = urllib.request.Request(
        api + path, method="POST", data=json.dumps(body).encode("utf-8"),
        headers={"Authorization": "Bearer " + token, "Content-Type": "application/json",
                 "User-Agent": "impo-devices/0.1.0"},
    )
    try:
        response = urllib.request.build_opener(NoRedirect).open(req, timeout=20)
    except urllib.error.HTTPError as error:
        response = error
    except (urllib.error.URLError, TimeoutError, OSError):
        return 503, {}, 10
    with response:
        raw = response.read(MAX_BODY + 1)
        if len(raw) > MAX_BODY:
            raise AuthorizationError("invalid_response", "Impo returned an oversized setup response.")
        try:
            value = json.loads(raw)
        except (ValueError, UnicodeError):
            value = {}
        return response.code, value if isinstance(value, dict) else {}, _delay(response.headers.get("Retry-After"))


def _terminal(status: int) -> AuthorizationError:
    code, message = {
        400: ("invalid_request", "Impo rejected the setup request."),
        401: ("invalid_credential", "Invalid or revoked setup credential."),
        403: ("denied", "This connection was declined or is not authorized."),
        409: ("conflict", "This request ID has conflicting setup details."),
        410: ("expired", "Setup expired or was revoked; start a new authorization."),
    }.get(status, ("setup_failed", "Setup failed (HTTP %d)." % status))
    return AuthorizationError(code, message)


def _deadline(value, now) -> float:
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
        if parsed.utcoffset() is None:
            raise ValueError
        deadline = parsed.timestamp()
        if not math.isfinite(deadline):
            raise ValueError
        return min(now + 600, deadline)
    except (AttributeError, ValueError, OverflowError):
        raise AuthorizationError("invalid_response", "Impo returned an invalid setup expiry.") from None


def _pairing(value: dict, node_id: str, name: str, now: float) -> dict:
    value = value.get("pairing")
    if not isinstance(value, dict) or not all(
        isinstance(value.get(key), str) and value[key] and len(value[key]) <= 8192
        for key in ("access_token", "refresh_token", "api_url_v2", "noise_host")
    ) or value.get("token_type") != "device":
        raise AuthorizationError("invalid_response", "Impo returned incomplete device credentials.")
    validate_url(value["api_url_v2"])
    host = urllib.parse.urlsplit("https://" + value["noise_host"])
    if (not host.hostname or host.username or host.password or host.path or host.query or host.fragment):
        raise AuthorizationError("invalid_response", "Impo returned an invalid connection host.")
    saved = value.get("access_token_saved_at", now)
    if isinstance(saved, bool) or not isinstance(saved, (int, float)) or not math.isfinite(saved):
        raise AuthorizationError("invalid_response", "Impo returned an invalid credential timestamp.")
    return {key: value[key] for key in ("access_token", "refresh_token", "token_type", "api_url_v2", "noise_host")} | {
        "access_token_saved_at": saved, "node_id": node_id, "display_name": name,
    }


def _authorize(api_base: str = DEFAULT_API, *, product_key: str, name: str, node_id: str,
              state_dir: Path, restart: bool = False, call=request, now=time.time,
              sleep=time.sleep, display=print) -> dict:
    """Enroll one independently configured node; reruns resume the same request.

    The product key is never persisted. The temporary device code and issued
    pairing are private credentials, stored only in this node's state directory.
    Existing pairing files are always preserved; disconnect explicitly in Impo
    and select a fresh state directory when replacing an installation.
    """
    api = validate_url(api_base)
    if (not isinstance(product_key, str) or not product_key.startswith("impo_dev_") or
            any(char.isspace() for char in product_key)):
        raise AuthorizationError("invalid_key", "Enter a Gadget key from the developer portal.")
    if not isinstance(name, str) or not 1 <= len(name.strip()) <= 80:
        raise AuthorizationError("invalid_name", "Use a device name of 1 to 80 characters.")
    name = name.strip()
    if not isinstance(node_id, str) or not re.fullmatch(r"[A-Za-z0-9_.:-]{1,128}", node_id):
        raise AuthorizationError("invalid_node", "Use the independently configured stable node ID.")
    directory = Path(state_dir)
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    if directory.is_symlink():
        raise AuthorizationError("unsafe_state", "State paths must not be symbolic links.")
    pair_path, state_path = directory / "pairing.json", directory / "enrollment.json"
    if pair_path.exists() or pair_path.is_symlink():
        raise AuthorizationError("already_paired", "Pairing already exists; it has been preserved.")
    state = _read_private(state_path)
    expected = {"api": api, "name": name, "node_id": node_id,
                "key_fingerprint": hashlib.sha256(product_key.encode()).hexdigest()}
    if state and any(state.get(key) != value for key, value in expected.items()):
        raise AuthorizationError("state_conflict", "State belongs to different setup details; use its original configuration.")
    if state and state.get("status") in {"denied", "expired", "invalid_credential", "conflict", "paired"} and not restart:
        raise AuthorizationError("terminal_state", "Previous setup ended; explicitly use --restart for a new authorization.")
    if state is None or restart:
        state = {**expected, "requestId": str(uuid.uuid4()), "started_at": now(), "status": "starting"}
        save_private(state_path, state)  # persist before the first external effect
    try:
        uuid.UUID(state["requestId"])
        for key in ("started_at", "deadline", "interval"):
            value = state.get(key, 10)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError
        if "deviceCode" in state and not all(isinstance(state.get(k), str) and state[k] for k in
                                            ("deviceCode", "userCode", "verificationURI")):
            raise ValueError
    except (KeyError, ValueError, TypeError, AttributeError):
        raise AuthorizationError("invalid_state", "Invalid enrollment state; inspect it before restarting setup.") from None
    deadline = min(state["started_at"] + 600, state.get("deadline", float("inf")))

    def fail(status):
        error = _terminal(status)
        state["status"] = error.code
        state.pop("deviceCode", None)
        save_private(state_path, state)
        raise error

    def wait(interval):
        remaining = deadline - now()
        if remaining <= 0:
            fail(410)
        sleep(min(_delay(interval), remaining))
        if now() >= deadline:
            fail(410)

    if "deviceCode" not in state:
        body = {"requestId": state["requestId"], "name": name}
        while True:
            if now() >= deadline:
                fail(410)
            status, response, retry_after = call(api, "/device-authorizations", product_key, body)
            if status in {429, 503} or 500 <= status <= 599:
                wait(retry_after)
                continue
            if status not in {200, 201}:
                fail(status)
            if not all(isinstance(response.get(k), str) and response[k] for k in
                       ("deviceCode", "userCode", "verificationURI", "expiresAt")):
                raise AuthorizationError("invalid_response", "Impo returned incomplete setup details.")
            # A consent link is the sole intentional URL display; it may carry
            # the public user code, never a key, device code or pairing token.
            uri = urllib.parse.urlsplit(response["verificationURI"])
            api_uri = urllib.parse.urlsplit(api)
            if (uri.scheme != api_uri.scheme or uri.netloc != api_uri.netloc or
                    uri.username or uri.password or uri.fragment or
                    any(secret in response["verificationURI"] for secret in (product_key, response["deviceCode"]))):
                raise AuthorizationError("invalid_response", "Impo returned an unsafe consent link.")
            deadline = min(deadline, _deadline(response["expiresAt"], now()))
            state.update({key: response[key] for key in ("deviceCode", "userCode", "verificationURI", "expiresAt")})
            state.update({"deadline": deadline, "interval": _delay(response.get("interval")), "status": "pending"})
            save_private(state_path, state)
            break
    display("Open the official consent link, verify the device name, and approve:")
    display(state["verificationURI"])
    display("Code: " + state["userCode"])
    interval = _delay(state.get("interval"))
    while True:
        wait(interval)
        status, response, retry_after = call(api, "/device-token", state["deviceCode"], {})
        error = response.get("error")
        error_code = error.get("code") if isinstance(error, dict) else None
        slowed = status == 429 or (status == 400 and error_code == "slow_down")
        if status == 202 or slowed or 500 <= status <= 599:
            interval = max(interval + (5 if slowed else 0), _delay(retry_after))
            state["interval"] = interval
            save_private(state_path, state)
            continue
        if status != 200:
            fail(status)
        if response.get("status") != "paired":
            raise AuthorizationError("invalid_response", "Impo returned an unexpected setup status.")
        pairing = _pairing(response, node_id, name, now())
        save_private(pair_path, pairing)
        state["status"] = "paired"
        for key in ("deviceCode", "verificationURI", "userCode"):
            state.pop(key, None)
        save_private(state_path, state)
        display("Connected. Private credentials saved; start this device's restricted adapter.")
        return pairing


def authorize(api_base: str = DEFAULT_API, *, product_key: str, name: str, node_id: str,
              state_dir: Path, restart: bool = False, call=request, now=time.time,
              sleep=time.sleep, display=print) -> dict:
    """Authorize exactly one local enrollment process for an independent node.

    The lock prevents concurrent helpers from minting different request UUIDs
    before either has persisted its first authorization. It has no credentials.
    """
    directory = Path(state_dir)
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    if directory.is_symlink():
        raise AuthorizationError("unsafe_state", "State paths must not be symbolic links.")
    lock_path = directory / "enrollment.lock"
    if lock_path.is_symlink():
        raise AuthorizationError("unsafe_state", "State paths must not be symbolic links.")
    descriptor = os.open(lock_path, os.O_CREAT | os.O_RDWR | getattr(os, "O_NOFOLLOW", 0), 0o600)
    try:
        os.fchmod(descriptor, 0o600)
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise AuthorizationError("setup_busy", "Another setup process is using this node's state directory.") from None
        return _authorize(api_base, product_key=product_key, name=name, node_id=node_id,
                          state_dir=directory, restart=restart, call=call, now=now,
                          sleep=sleep, display=display)
    finally:
        os.close(descriptor)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--api", default=DEFAULT_API)
    parser.add_argument("--state-dir", type=Path, required=True)
    parser.add_argument("--node-id", required=True)
    parser.add_argument("--name", required=True)
    parser.add_argument("--restart", action="store_true", help="Start a new authorization after a terminal setup; preserves existing pairings.")
    args = parser.parse_args(argv)
    try:
        key = os.environ.get("IMPO_API_KEY") or getpass.getpass("Gadget API key: ")
        authorize(args.api, product_key=key, name=args.name, node_id=args.node_id,
                  state_dir=args.state_dir, restart=args.restart)
    except (AuthorizationError, OSError) as error:
        message = str(error) if isinstance(error, AuthorizationError) else "Could not read or write private enrollment state."
        parser.exit(1, message + "\n")
    except KeyboardInterrupt:
        parser.exit(130, "Setup paused. Run the same command to resume before expiry.\n")


if __name__ == "__main__":
    main()
