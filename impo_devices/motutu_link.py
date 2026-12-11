"""Official China TLS passthrough route for QiuQiu's Mac gateway.

Route contract: pinned SDK esp32/components/impo_cloud_route. Device API,
token refresh, Noise and commands remain implemented by the pinned SDK.
Only this process's device API transport is adapted; no global urllib patch.
"""
from __future__ import annotations

import asyncio
from contextlib import contextmanager
import http.client
import json
import socket
import ssl
import threading
import time
from types import SimpleNamespace
import urllib.error
import urllib.parse
import urllib.request

from .link import MonitoredLinkSession

CLOUD = 'gadgets.impo.ai'
RELAY = 'gadget.itoy.cn'
PORT = 9443
TLS_NAME = 'gw.itoy.cn'


class MotutuLinkSession(MonitoredLinkSession):
    CHECK_INTERVAL = 15.0
    CHECK_TIMEOUT = 10.0
    CHECK_FAILURE_LIMIT = 2


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


class RelayHTTPSConnection(http.client.HTTPSConnection):
    def connect(self):
        # Host and certificate name remain gw.itoy.cn; only the TCP endpoint
        # changes. Never disable certificate or hostname verification.
        if self._tunnel_host:
            raise OSError('Relay transport does not accept an HTTP tunnel')
        raw = socket.create_connection((RELAY, PORT), self.timeout, self.source_address)
        try:
            self.sock = self._context.wrap_socket(raw, server_hostname=TLS_NAME)
        except BaseException:
            raw.close()
            raise


class RelayHTTPSHandler(urllib.request.HTTPSHandler):
    def https_open(self, request):
        return self.do_open(RelayHTTPSConnection, request, context=self._context)


class GatewayRoute:
    def __init__(self, *, clock=time.monotonic, where=None, direct_open=None):
        self.clock = clock
        self._where_override = where
        self.direct_open = direct_open or urllib.request.urlopen
        self.opener = urllib.request.build_opener(
            urllib.request.ProxyHandler({}), NoRedirect(),
            RelayHTTPSHandler(context=ssl.create_default_context()))
        self._lock = threading.Lock()
        self._relay = False
        self._expires = 0.0
        self._off_until = 0.0
        self._failures = 0

    def _where(self):
        if self._where_override:
            return self._where_override()
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), NoRedirect())
        url = f'https://{RELAY}:{PORT}/where?name={TLS_NAME}'
        with opener.open(url, timeout=5) as response:
            raw = response.read(1025)
        if len(raw) > 1024:
            raise ValueError('Oversized country response')
        return json.loads(raw).get('country')

    def use_relay(self, host):
        if host != CLOUD:
            return False
        with self._lock:
            now = self.clock()
            if now >= self._expires:
                try:
                    country = self._where()
                except Exception:
                    country = None
                self._relay = country == 'CN'
                self._expires = now + (12*3600 if country in ('CN', 'other') else 300)
                self._failures = 0
                self._off_until = 0
            return self._relay and now >= self._off_until

    def report(self, ok):
        with self._lock:
            if ok:
                self._failures = 0
            else:
                self._failures += 1
                if self._failures >= 3:
                    self._failures = 0
                    self._off_until = self.clock() + 600

    def urlopen(self, request, *args, **kwargs):
        url = request.full_url if isinstance(request, urllib.request.Request) else request
        parsed = urllib.parse.urlsplit(url)
        if parsed.scheme != 'https' or parsed.port not in (None, 443) or not self.use_relay(parsed.hostname):
            return self.direct_open(request, *args, **kwargs)
        if parsed.username or parsed.password:
            raise ValueError('Unexpected gateway URL credentials')
        target = urllib.parse.urlunsplit(('https', TLS_NAME, parsed.path, parsed.query, ''))
        original = request if isinstance(request, urllib.request.Request) else urllib.request.Request(request)
        headers = {k:v for k,v in original.header_items() if k.lower() != 'host'}
        routed = urllib.request.Request(target, data=original.data, headers=headers,
                                        method=original.get_method())
        try:
            response = self.opener.open(routed, *args, **kwargs)
        except urllib.error.HTTPError:
            self.report(True)  # an HTTP answer proves TLS passthrough worked
            raise
        except Exception:
            self.report(False)
            raise  # never transparently replay a POST or an uncertain request
        self.report(True)
        return response

    async def connect(self, url, headers):
        from websockets.asyncio.client import connect
        from websockets.exceptions import InvalidStatus
        from impogadget.impo_api import user_agent
        from impogadget.link_client import _UpgradeRejected
        parsed = urllib.parse.urlsplit(url)
        relay = parsed.scheme == 'wss' and parsed.port in (None,443) and await asyncio.to_thread(self.use_relay, parsed.hostname)
        options = dict(additional_headers=headers, user_agent_header=user_agent(),
                       open_timeout=40, ping_interval=20, ping_timeout=60,
                       close_timeout=5, max_size=None)
        if relay:
            target = urllib.parse.urlunsplit(('wss', TLS_NAME, parsed.path, parsed.query, ''))
            options.update(host=RELAY, port=PORT, server_hostname=TLS_NAME, proxy=None)
        else:
            target = url
        try:
            ws = await connect(target, **options)
        except InvalidStatus as error:
            if relay:
                self.report(True)
            if error.response.status_code in (401,403):
                raise _UpgradeRejected(error.response.status_code) from None
            raise
        except Exception:
            if relay:
                self.report(False)
            raise
        if relay:
            self.report(True)
        return ws

    def state(self):
        return {'gateway_route': 'official_china_relay' if self._relay and self.clock() >= self._off_until else 'cloud',
                'gateway_tls_policy': 'certificate_and_hostname_required'}


@contextmanager
def device_api_transport(route):
    from impogadget import impo_api
    original = impo_api.urllib
    # Preserve the real SDK's JSON parsing, headers, refresh-token handling and
    # error semantics. This binding is private to impo_api, not urllib itself.
    impo_api.urllib = SimpleNamespace(
        request=SimpleNamespace(Request=urllib.request.Request, urlopen=route.urlopen),
        error=urllib.error)
    try:
        yield
    finally:
        impo_api.urllib = original
