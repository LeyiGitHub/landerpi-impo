"""LanderPi's official China route with credential-free transport observations."""
from datetime import datetime, timezone
import json
import logging
import os
from pathlib import Path
import tempfile
import urllib.error

from .motutu_link import GatewayRoute

log = logging.getLogger("landerpi.route")


class LanderPiGatewayRoute(GatewayRoute):
    def state(self):
        with self._lock:
            now = self.clock()
            remaining = max(0, self._off_until - now)
            relay = self._relay and not remaining
            return {"gateway_route": "official_china_relay" if relay else "cloud",
                    "gateway_tls_policy": "certificate_and_hostname_required",
                    "fallback_remaining_seconds": round(remaining, 1),
                    "relay_consecutive_failures": self._failures,
                    "route_cache_remaining_seconds": round(max(0, self._expires - now), 1),
                    "route_reason": ("three_relay_failures" if remaining else
                                     "country_CN" if self._relay else
                                     "country_not_CN_or_query_unavailable")}

    def _observe(self, channel, outcome, peer=None):
        # Policy describes the NEXT attempt, not proof of the previous peer.
        record = {"updated_at": datetime.now(timezone.utc).isoformat(),
                  "channel": channel, "outcome": outcome,
                  "policy": self.state()}
        if peer:
            record["tcp_peer"] = list(peer[:2])
        log.info("Transport observation %s", json.dumps(record, sort_keys=True))
        root = os.environ.get("IMPOGADGET_STATE_DIR")
        if not root:
            return
        temp = None
        try:
            # Separate files retain the most recent API and Noise observation.
            with tempfile.NamedTemporaryFile(mode="w", dir=root, prefix=".route-", delete=False) as f:
                temp = Path(f.name)
                os.fchmod(f.fileno(), 0o600)
                json.dump(record, f)
            temp.replace(Path(root) / ("route-" + channel + ".json"))
        except OSError:
            log.warning("Could not save route observation")
        finally:
            if temp:
                temp.unlink(missing_ok=True)

    def urlopen(self, request, *args, **kwargs):
        try:
            response = super().urlopen(request, *args, **kwargs)
        except urllib.error.HTTPError:
            self._observe("device-api", "http_response")
            raise
        except Exception:
            self._observe("device-api", "transport_error")
            raise
        self._observe("device-api", "http_response")
        return response

    async def connect(self, url, headers):
        try:
            ws = await super().connect(url, headers)
        except Exception:
            self._observe("noise", "connect_error")
            raise
        transport = getattr(ws, "transport", None)
        peer = transport.get_extra_info("peername") if transport else None
        self._observe("noise", "connected", peer)
        return ws
