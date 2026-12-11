"""LanderPi's camera and mobile manipulation gadget, running on the robot."""
import asyncio
import base64
from datetime import datetime, timezone
import hashlib
from io import BytesIO
import json
import sqlite3
import socket
import logging
import os
from pathlib import Path
import signal
import time
from types import SimpleNamespace
import urllib.request
import uuid

from PIL import Image

from .link import MonitoredLinkSession, run_link_with_uplink
from .landerpi_route import LanderPiGatewayRoute
from .motutu_link import device_api_transport
from impogadget import config
from impogadget.link_client import DeviceDescription, Outcome
from impogadget.service import Service, DEFAULT_NOISE_HOST

PRODUCT = "7ab58ba7-dd87-4311-a4eb-175b6df7a21b"
URL = "http://127.0.0.1:8080/snapshot?topic=/ascamera/camera_publisher/rgb0/image"
COMMAND = "camera.capture"
SPEC = {"description": "Take one fresh LanderPi forward camera JPEG.",
        "required": {}, "optional": {}, "timeout_ms": 12000}
log = logging.getLogger("landerpi")


class Description(DeviceDescription):
    def register_params(self):
        return {**super().register_params(), "product_id": PRODUCT,
                "model_id": "landerpi-mecanum", "capabilities": {"camera": True}}


def capture(command, params, timeout_ms=None):
    if command != COMMAND or params:
        return {"ok": False, "error": "Expected camera.capture with no arguments"}
    try:
        with urllib.request.urlopen(URL, timeout=min(8, (timeout_ms or 12000) / 1000)) as response:
            raw = response.read(1024 * 1024 + 1)
        received = datetime.now(timezone.utc).isoformat()
        if len(raw) > 1024 * 1024 or not raw.endswith(b"\xff\xd9"):
            raise ValueError("invalid JPEG")
        with Image.open(BytesIO(raw)) as frame:
            if frame.format != "JPEG" or frame.size != (640, 400):
                raise ValueError("unexpected camera frame")
            out = BytesIO()
            frame.convert("RGB").save(out, format="JPEG", quality=80)
            data = out.getvalue()
        digest = hashlib.sha256(data).hexdigest()
        photo_id = uuid.uuid4().hex
        log.info("Fresh camera frame photo_id=%s sha256=%s bytes=%d", photo_id, digest, len(data))
        return {"ok": True, "payload": {"format": "jpeg-base64", "data_base64": base64.b64encode(data).decode(),
                "width": 640, "height": 400, "source": "LanderPi Aurora 930", "sha256": digest,
                "photo_id": photo_id, "captured_at": received, "reused": False}}
    except (OSError, ValueError) as error:
        return {"ok": False, "error": f"Camera capture failed: {error}"}


MANIFEST = json.loads((Path(__file__).resolve().parents[1] / "config/manifests/landerpi-camera.json").read_text())
SPECS = {COMMAND: SPEC}
for entry in MANIFEST["commands"]:
    name = entry["name"]
    if name != COMMAND:
        properties = entry["parameters"]["properties"]
        required = entry["parameters"]["required"]
        SPECS[name] = {"description": entry["description"],
                       "required": {k:properties[k] for k in required},
                       "optional": {k:v for k,v in properties.items() if k not in required},
                       "timeout_ms": {"block.pick": 90000, "motion.dance": 30000, "speaker.say": 120000}.get(name, 20000)}


def motion(command, params, invoke_id, end):
    required = SPECS[command]["required"]
    schema = {**required, **SPECS[command]["optional"]}
    if not isinstance(params, dict) or not required.keys() <= params.keys() <= schema.keys():
        return {"ok": False, "error": "Invalid motion arguments"}
    for key,value in params.items():
        rule = schema[key]
        if "enum" in rule and value not in rule["enum"]:
            return {"ok":False, "error":f"Invalid {key}"}
        if rule["type"] == "boolean" and type(value) is not bool:
            return {"ok":False, "error":f"Invalid {key}"}
        if rule["type"] == "integer" and (type(value) is not int or not rule["minimum"] <= value <= rule["maximum"]):
            return {"ok":False, "error":f"Invalid {key}"}
    try:
        if command not in ("motion.status", "motion.stop", "block.select", "tabletop.map", "transport.plan"):
            path = Path(os.environ["IMPOGADGET_STATE_DIR"]) / "motion-invocations.sqlite"
            with sqlite3.connect(path) as db:
                db.execute("CREATE TABLE IF NOT EXISTS processed (id TEXT PRIMARY KEY)")
                if not db.execute("INSERT OR IGNORE INTO processed VALUES (?)",(invoke_id,)).rowcount:
                    return {"ok":False,"error":"Duplicate invocation; motion was not repeated"}
        if end <= time.monotonic():
            return {"ok":False,"error":"Invocation expired before execution"}
        with socket.socket(socket.AF_UNIX) as client:
            client.settimeout(max(0.05,end-time.monotonic()))
            client.connect("\0impo-landerpi-motion")
            client.sendall((json.dumps({"command":command,"params":params,"deadline":end})+"\n").encode())
            with client.makefile("rb") as stream:
                result = json.loads(stream.readline(65536))
        if result["ok"] and command == "motion.observe":
            photo = capture(COMMAND, {}, max(1,int((end-time.monotonic())*1000)))
            if photo["ok"]:
                result["payload"].update(photo["payload"])
            else:
                result["payload"]["photo_error"] = photo["error"]
        return result
    except (ValueError, OSError, sqlite3.Error) as error:
        return {"ok":False, "error":f"Motion result unavailable: {error}"}


class MotionSession(MonitoredLinkSession):
    voice = None

    async def voice_command(self, name, params, invoke_id, seconds):
        if name == "voice.status" and params == {}:
            status = self.voice.status() if self.voice else {"phase": "offline", "wake_serial_ready": False}
            return {"ok": True, "payload": status}
        if (name != "speaker.say" or not isinstance(params, dict) or set(params) != {"text"}
                or not isinstance(params["text"], str) or not 1 <= len(params["text"].strip()) <= 500):
            return {"ok": False, "error": "invalid_voice_arguments"}
        if self.voice is None:
            return {"ok": False, "error": "voice_box_offline"}
        try:
            return await asyncio.wait_for(self.voice.say(invoke_id, params["text"]), seconds)
        except asyncio.TimeoutError:
            return {"ok": False, "error": "playback_deadline_exceeded"}
        except (OSError, ValueError) as exc:
            return {"ok": False, "error": str(exc)[:160]}

    async def _invoke(self, message):
        name = message.get("command")
        if name not in SPECS or name == COMMAND:
            return await super()._invoke(message)
        invoke_id = message.get("id")
        if not isinstance(invoke_id,str) or not invoke_id:
            return
        maximum = SPECS[name]["timeout_ms"]
        timeout = message.get("timeout_ms") or maximum
        if not isinstance(timeout, (float,int)) or timeout <= 0:
            result = {"ok":False,"error":"Invalid deadline"}
        elif name in ("voice.status", "speaker.say"):
            result = await self.voice_command(name, message.get("params", {}), invoke_id, min(maximum, timeout) / 1000)
        else:
            end = time.monotonic()+min(maximum,timeout)/1000
            result = await asyncio.to_thread(motion,name,message.get("params",{}),invoke_id,end)
        log.info("%s result=%s",name,result.get("error") or result.get("payload",{}).get("status","ok"))
        await self.send({"method":"link.result","id":invoke_id,**result})


class CameraService(Service):
    def __init__(self, *args, route=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.route = route if route is not None else LanderPiGatewayRoute()

    async def run(self):
        # Keep the official API/refresh protocol; adapt its transport for the
        # entire lifetime, including the fetch before the first Noise session.
        with device_api_transport(self.route):
            await super().run()

    async def _session(self, vm, pairing):
        device = Description(self.identity.node_id, self.display_name, MANIFEST["minFirmware"], SPECS)
        session = MotionSession(noise_host=pairing.get("noise_host") or DEFAULT_NOISE_HOST,
                                      vm_id=vm["vm_id"] or vm["vm_name"], vm_auth_token=vm["vm_auth_token"],
                                      device=device, run_command=capture, connect=self.route.connect)
        self._current = session
        try:
            account = vm["vm_id"] or vm["vm_name"]
            state = Path(os.environ["IMPOGADGET_STATE_DIR"]) / ("voice-" + hashlib.sha256(account.encode()).hexdigest()[:16])

            def voice_worker():
                from .landerpi_voice import WonderEchoVoice
                state.mkdir(mode=0o700, exist_ok=True)
                return WonderEchoVoice(session, node_id=self.identity.node_id, account_ref=account, state=state,
                                       wake_inputs=self.wake_inputs)

            outcome = await run_link_with_uplink(session, self._stop, voice_worker, required=False)
        except Exception as error:
            log.warning("Connection ended: %s", type(error).__name__)
            outcome = Outcome.CLOSED
        finally:
            self._current = None
        return outcome, time.monotonic() - (session.registered_at or time.monotonic())


async def main():
    pairing = config.load_json(config.PAIRING_FILE)
    service = CameraService(SimpleNamespace(node_id=pairing["node_id"]), None, display_name="LanderPi 小车")
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, service.stop)
    socket_path = Path(os.environ["IMPOGADGET_STATE_DIR"]) / "chat.sock"
    server = await service.serve_local(socket_path)
    from .landerpi_wake import WakeInputs
    service.wake_inputs = WakeInputs()
    async with server:
        wake_task = asyncio.create_task(service.wake_inputs.run(service._stop))
        try:
            await service.run()
        finally:
            service._stop.set()
            await wake_task


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    asyncio.run(main())
