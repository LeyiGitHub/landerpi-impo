import asyncio
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, Mock, patch
import urllib.error
import urllib.request

from impogadget import impo_api
from impogadget.service import Service
from impo_devices.landerpi import CameraService, capture
from impo_devices.landerpi_route import LanderPiGatewayRoute


class RouteIntegrationTests(unittest.IsolatedAsyncioTestCase):
    async def test_api_scope_includes_service_start_and_restores_on_failure(self):
        original = impo_api.urllib
        route = LanderPiGatewayRoute(where=lambda: 'CN')
        async def run(service):
            self.assertIs(impo_api.urllib.request.urlopen.__self__, route)
            # Camera and external media retain the real stdlib transport.
            self.assertIsNot(impo_api.urllib.request, urllib.request)
            raise RuntimeError('test stop')
        service = CameraService(SimpleNamespace(node_id='test-node'), None, route=route)
        with patch.object(Service, 'run', run):
            with self.assertRaises(RuntimeError):
                await service.run()
        self.assertIs(impo_api.urllib, original)

    async def test_noise_and_voice_share_the_route_without_dispatch(self):
        route = LanderPiGatewayRoute(where=lambda: 'CN')
        service = CameraService(SimpleNamespace(node_id='test-node'), None, route=route)
        with tempfile.TemporaryDirectory() as root, patch.dict(os.environ, {'IMPOGADGET_STATE_DIR': root}), \
             patch('impo_devices.landerpi.MotionSession') as session, \
             patch('impo_devices.landerpi.run_link_with_uplink', new=AsyncMock(return_value='stopped')) as run:
            session.return_value.registered_at = None
            await service._session({'vm_id': 'vm', 'vm_auth_token': 'test-token'}, {})
        self.assertIs(session.call_args.kwargs['connect'].__self__, route)
        self.assertIs(session.call_args.kwargs['run_command'], capture)
        self.assertIs(run.call_args.args[0], session.return_value)
        self.assertIsNone(service._current)

    async def test_noise_observation_records_peer_and_no_credentials(self):
        route = LanderPiGatewayRoute(where=lambda: 'CN')
        ws = SimpleNamespace(transport=SimpleNamespace(get_extra_info=lambda name: ('39.108.110.91', 9443)))
        with tempfile.TemporaryDirectory() as root, patch.dict(os.environ, {'IMPOGADGET_STATE_DIR': root}), \
             patch('websockets.asyncio.client.connect', new=AsyncMock(return_value=ws)) as connect:
            await route.connect('wss://gadgets.impo.ai/v1/noise?vm_id=private-test', {'Authorization': 'secret-test'})
            saved = Path(root) / 'route-noise.json'
            data = json.loads(saved.read_text())
            self.assertEqual(data['tcp_peer'], ['39.108.110.91', 9443])
            self.assertEqual(data['policy']['gateway_route'], 'official_china_relay')
            self.assertNotIn('secret-test', saved.read_text())
            self.assertNotIn('private-test', saved.read_text())
            self.assertEqual(saved.stat().st_mode & 0o777, 0o600)
            self.assertEqual(connect.call_args.kwargs['server_hostname'], 'gw.itoy.cn')

    async def test_uncertain_api_failure_is_not_replayed_and_fallback_is_visible(self):
        route = LanderPiGatewayRoute(where=lambda: 'CN')
        route.opener = Mock()
        route.opener.open.side_effect = urllib.error.URLError('credential-bearing error must not be logged')
        with tempfile.TemporaryDirectory() as root, patch.dict(os.environ, {'IMPOGADGET_STATE_DIR': root}):
            for _ in range(3):
                with self.assertRaises(urllib.error.URLError):
                    route.urlopen(urllib.request.Request('https://gadgets.impo.ai/device_token/refresh', data=b'secret'))
            saved = Path(root) / 'route-device-api.json'
            self.assertEqual(route.opener.open.call_count, 3)
            policy = json.loads(saved.read_text())['policy']
            self.assertEqual(policy['gateway_route'], 'cloud')
            self.assertGreater(policy['fallback_remaining_seconds'], 590)
            self.assertEqual(policy['route_reason'], 'three_relay_failures')
            self.assertNotIn('credential-bearing', saved.read_text())


if __name__ == '__main__':
    unittest.main()
