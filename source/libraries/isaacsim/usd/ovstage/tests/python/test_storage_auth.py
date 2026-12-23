# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Exercise rotating native credentials without a simulator or service identity."""

from __future__ import annotations

import base64
import importlib.util
import json
import os
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

_RESOURCE_ROOT = Path(os.environ.get("ISAACSIM_TEST_RESOURCE_ROOT", Path(__file__).resolve().parents[2]))
_SOURCE = _RESOURCE_ROOT / "python/impl/storage_auth.py"
_SPEC = importlib.util.spec_from_file_location("storage_auth_test_subject", _SOURCE)
auth = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(auth)
ORIGIN = "https://storage.example.invalid"


def _token(expiry: float) -> str:
    payload = base64.urlsafe_b64encode(json.dumps({"exp": expiry}).encode()).decode().rstrip("=")
    return "synthetic." + payload + ".not-a-signature"


class TestStorageAuth(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.path = Path(temporary.name) / "session.toml"
        self.write_token(_token(time.time() + 900))
        self.library = Mock()
        self.library.omniClientRegisterStorageAuthCallback.return_value = 7
        self.library.omniClientSetStorageAccessToken.return_value = True
        self.session = auth._TokenFileSession(self.library, self.path, ORIGIN)
        self.session.start()
        self.addCleanup(self.session.close)

    def write_token(self, token):
        self.path.write_text(f"[{json.dumps(ORIGIN)}]\naccessToken = {json.dumps(token)}\n")

    def test_rotated_snapshot_is_delivered_to_existing_and_new_handles(self):
        self.assertTrue(self.session._callback(None, 42, ORIGIN.encode()))
        first = self.session._token
        self.library.omniClientSetStorageAccessToken.assert_called_with(42, first.encode())
        second = _token(time.time() + 1800)
        self.write_token(second)
        self.session._refresh()
        self.library.omniClientSetStorageAccessToken.assert_called_with(42, second.encode())
        self.assertTrue(self.session._callback(None, 43, ORIGIN.encode()))
        self.library.omniClientSetStorageAccessToken.assert_called_with(43, second.encode())

    def test_callback_does_not_disclose_tokens_to_other_origins(self):
        for origin in (ORIGIN + ".untrusted.invalid", ORIGIN + "/path", "http://storage.example.invalid"):
            self.assertFalse(self.session._callback(None, 42, origin.encode()))
        self.library.omniClientSetStorageAccessToken.assert_not_called()

    def test_refresh_failure_cancels_handles_and_marks_supervisor(self):
        self.assertTrue(self.session._callback(None, 42, ORIGIN.encode()))
        self.session._stop.set()
        self.session._thread.join(timeout=5)
        self.session._stop.clear()
        self.path.unlink()
        self.session._watch()
        self.assertTrue((self.path.parent / ".worker-failed").is_file())
        self.assertTrue(self.session._stop.is_set())
        self.library.omniClientAuthenticationCancel.assert_called_with(42)
        self.assertEqual(self.session._token, "")

    def test_malformed_or_expired_snapshot_is_not_delivered(self):
        for contents in ("malformed", 'accessToken = "sensitive-unfinished', None):
            if contents is None:
                self.write_token(_token(0))
            else:
                self.path.write_text(contents)
            with self.assertRaises(RuntimeError) as raised:
                self.session._refresh()
            self.assertNotIn("sensitive", str(raised.exception))
        self.library.omniClientSetStorageAccessToken.assert_not_called()

    def test_expired_token_cancels_without_interactive_fallback(self):
        self.session._expiry = 0
        self.assertTrue(self.session._callback(None, 42, ORIGIN.encode()))
        self.library.omniClientSetStorageAccessToken.assert_not_called()
        self.library.omniClientAuthenticationCancel.assert_called_once_with(42)

    def test_callback_exception_cannot_unwind_into_native_code(self):
        self.library.omniClientSetStorageAccessToken.side_effect = RuntimeError("sensitive native error")
        self.assertTrue(self.session._callback(None, 42, ORIGIN.encode()))
        self.assertTrue((self.path.parent / ".worker-failed").exists())

    def test_rejected_delivery_cannot_fall_back_to_interactive_auth(self):
        self.library.omniClientSetStorageAccessToken.return_value = False
        self.assertTrue(self.session._callback(None, 42, ORIGIN.encode()))
        self.library.omniClientAuthenticationCancel.assert_called_with(42)
        self.assertTrue((self.path.parent / ".worker-failed").exists())

    def test_close_is_idempotent_and_unregisters_before_callback_is_released(self):
        self.session.close()
        self.session.close()
        self.library.omniClientUnregisterCallback.assert_called_once_with(7)
        self.assertFalse(self.session._thread.is_alive())

    def test_discovery_is_owned_and_stopped_before_auth_registration(self):
        def discover(origin, user_data, callback):
            self.assertEqual(origin, ORIGIN.encode())
            callback(None, 0, None)
            return 99

        self.library.omniClientRegisterStorageFromDiscovery.side_effect = discover
        self.session.discover()
        self.session.close()
        self.library.omniClientStop.assert_called_once_with(99)

    def test_discovery_failure_closes_session(self):
        self.library.omniClientRegisterStorageFromDiscovery.return_value = 0
        with self.assertRaisesRegex(RuntimeError, "invalid native request"):
            self.session.discover(timeout=0)
        self.assertTrue(self.session._stop.is_set())
        self.library.omniClientReconnect.assert_not_called()

    def test_discovery_reconnects_after_connection_failure_and_keeps_successful_request(self):
        def discover(origin, user_data, callback):
            attempt = self.library.omniClientRegisterStorageFromDiscovery.call_count
            callback(None, 4 if attempt == 1 else 0, None)
            return 98 + attempt

        self.library.omniClientRegisterStorageFromDiscovery.side_effect = discover
        self.session.discover()
        self.library.omniClientStop.assert_called_once_with(99)
        self.library.omniClientReconnect.assert_called_once_with(ORIGIN.encode())
        self.assertFalse(self.session._stop.is_set())
        self.session.close()
        self.assertEqual([call.args[0] for call in self.library.omniClientStop.call_args_list], [99, 100])

    def test_discovery_does_not_retry_non_connection_failures(self):
        for result in (3, 5, 6, 7, 13):
            with self.subTest(result=result):
                self.library.reset_mock()
                self.session._stop.clear()

                def discover(origin, user_data, callback):
                    callback(None, result, None)
                    return 99

                self.library.omniClientRegisterStorageFromDiscovery.side_effect = discover
                with self.assertRaisesRegex(RuntimeError, f"native result {result}"):
                    self.session.discover()
                self.library.omniClientRegisterStorageFromDiscovery.assert_called_once()
                self.library.omniClientReconnect.assert_not_called()
                self.assertTrue(self.session._stop.is_set())

    def test_discovery_connection_retries_are_bounded(self):
        def discover(origin, user_data, callback):
            callback(None, 4, None)
            return self.library.omniClientRegisterStorageFromDiscovery.call_count

        self.library.omniClientRegisterStorageFromDiscovery.side_effect = discover
        with self.assertRaisesRegex(RuntimeError, "native result 4"):
            self.session.discover()
        self.assertEqual(self.library.omniClientRegisterStorageFromDiscovery.call_count, 3)
        self.assertEqual(self.library.omniClientReconnect.call_count, 2)
        self.assertEqual([call.args[0] for call in self.library.omniClientStop.call_args_list], [1, 2, 3])
        self.assertTrue(self.session._stop.is_set())

    def test_discovery_timeout_drains_callback_without_retry(self):
        self.library.omniClientRegisterStorageFromDiscovery.return_value = 99
        with self.assertRaisesRegex(RuntimeError, "discovery timed out"):
            self.session.discover(timeout=0)
        self.library.omniClientStop.assert_called_once_with(99)
        self.library.omniClientReconnect.assert_not_called()
        self.assertTrue(self.session._stop.is_set())

    def test_discovery_cannot_succeed_after_credential_delivery_fails(self):
        def discover(origin, user_data, callback):
            self.session._stop.set()
            callback(None, 0, None)
            return 99

        self.library.omniClientRegisterStorageFromDiscovery.side_effect = discover
        with self.assertRaisesRegex(RuntimeError, "credential delivery failed"):
            self.session.discover()
        self.library.omniClientStop.assert_called_once_with(99)
        self.library.omniClientReconnect.assert_not_called()

    def test_discovery_connection_retry_preserves_overall_deadline(self):
        def discover(origin, user_data, callback):
            callback(None, 4, None)
            return 99

        self.library.omniClientRegisterStorageFromDiscovery.side_effect = discover
        with self.assertRaisesRegex(RuntimeError, "discovery timed out"):
            self.session.discover(timeout=0)
        self.library.omniClientRegisterStorageFromDiscovery.assert_called_once()
        self.library.omniClientStop.assert_called_once_with(99)
        self.library.omniClientReconnect.assert_not_called()

    def test_runtime_without_explicit_file_does_not_load_client(self):
        with patch.dict(auth.os.environ, {}, clear=True), patch.object(auth.ctypes, "CDLL") as constructor:
            auth._configure_storage_auth(Path("missing-library"))
        constructor.assert_not_called()

    def test_rotation_racing_delivery_replays_latest_token_without_locking_native_call(self):
        fresh = _token(time.time() + 1800)
        entered = threading.Event()

        def rotate():
            with self.session._lock:
                self.session._token = fresh
                entered.set()

        def deliver(handle, token):
            thread = threading.Thread(target=rotate, daemon=True)
            thread.start()
            self.assertTrue(entered.wait(1), "The native call must not hold the session lock")
            thread.join(timeout=1)
            return True

        self.library.omniClientSetStorageAccessToken.side_effect = deliver
        self.assertTrue(self.session._callback(None, 42, ORIGIN.encode()))
        self.library.omniClientSetStorageAccessToken.assert_called_with(42, fresh.encode())

    def test_rejected_rotated_token_stops_and_reports_to_supervisor(self):
        self.assertTrue(self.session._callback(None, 42, ORIGIN.encode()))
        self.session._stop.set()
        self.session._thread.join(timeout=5)
        self.session._stop.clear()
        self.write_token(_token(time.time() + 1800))
        self.library.omniClientSetStorageAccessToken.return_value = False
        self.session._watch()
        self.assertTrue((self.path.parent / ".worker-failed").exists())
        self.library.omniClientAuthenticationCancel.assert_called_with(42)


if __name__ == "__main__":
    unittest.main()
