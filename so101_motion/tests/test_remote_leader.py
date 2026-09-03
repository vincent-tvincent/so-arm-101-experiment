from __future__ import annotations

import tempfile
import unittest
import uuid
import importlib.util
import os
import socket
import struct
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from so101_motion.interactive.physical_server import (
    _camera_catalog,
    _deployment_preflight,
    _discover_v4l2_cameras,
    _default_camera_selection,
    _linux_character_device_errors,
    _selected_device_config,
    _validate_local_tailscale_bind,
)
from so101_motion.interactive.remote_leader import (
    MAX_DATAGRAM_BYTES,
    RemoteLeaderPublisher,
    RemoteLeaderPoseSource,
    decode_challenge_packet,
    decode_hello_packet,
    decode_pose_packet,
    encode_challenge_packet,
    encode_hello_packet,
    encode_pose_packet,
    load_auth_token,
    validate_tailscale_ipv4,
)
from so101_motion.interactive.server import create_app
from so101_motion.models import ALL_JOINT_NAMES


TOKEN = b"0123456789abcdef0123456789abcdef"
POSE = {name: float(index) for index, name in enumerate(ALL_JOINT_NAMES)}


class MutableClock:
    def __init__(self, now_ns=10_000_000_000):
        self.now_ns = now_ns

    def __call__(self):
        return self.now_ns


TEST_RECEIVER_SESSION = str(uuid.uuid4())
TEST_CHALLENGE = "receiver-challenge-for-tests"


def packet(
    session, sequence, *, epoch=0, token=TOKEN,
    robot_id="waveshare_leader", sender_time=1, source=None,
    receiver_session_id=TEST_RECEIVER_SESSION,
    receiver_challenge=TEST_CHALLENGE,
):
    if source is not None:
        receiver_session_id = source.receiver_session_id
        receiver_challenge = next(reversed(source._challenges))
    return encode_pose_packet(
        POSE,
        auth_token=token,
        robot_id=robot_id,
        session_id=session,
        reconnect_epoch=epoch,
        sequence=sequence,
        receiver_session_id=receiver_session_id,
        receiver_challenge=receiver_challenge,
        sender_wall_time_ns=sender_time,
    )


def authorize(source, session, epoch=0, challenge=TEST_CHALLENGE):
    now_ns = source._clock_ns()
    source._challenges[challenge] = (
        (session, epoch), now_ns, now_ns + 1_000_000_000
    )


class RemoteLeaderProtocolTests(unittest.TestCase):
    def test_pose_is_rejected_before_receiver_challenge(self):
        clock = MutableClock()
        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", clock_ns=clock,
        )
        self.assertFalse(
            source._accept_datagram(
                packet(str(uuid.uuid4()), 0), "100.80.1.2", clock.now_ns
            )
        )
        with self.assertRaises(RuntimeError):
            source.read_pose()

    def test_authenticated_hello_issues_bound_challenge(self):
        clock = MutableClock()
        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", clock_ns=clock,
        )
        session = str(uuid.uuid4())
        sent = []
        sock = SimpleNamespace(sendto=lambda data, address: sent.append((data, address)))
        hello = encode_hello_packet(
            auth_token=TOKEN, robot_id="waveshare_leader",
            session_id=session, reconnect_epoch=4,
        )
        self.assertTrue(
            source._accept_hello(hello, ("100.80.1.2", 3456), clock.now_ns, sock)
        )
        challenge = decode_challenge_packet(
            sent[0][0], auth_token=TOKEN, expected_robot_id="waveshare_leader"
        )
        self.assertEqual(challenge["publisher_session_id"], session)
        self.assertEqual(challenge["receiver_session_id"], source.receiver_session_id)

    def test_delayed_ordered_pose_cannot_use_expired_challenge(self):
        clock = MutableClock()
        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", clock_ns=clock,
        )
        session = str(uuid.uuid4())
        authorize(source, session)
        delayed = packet(session, 1, source=source)
        clock.now_ns += 1_100_000_000
        self.assertFalse(
            source._accept_datagram(delayed, "100.80.1.2", clock.now_ns)
        )
        with self.assertRaises(RuntimeError):
            source.read_pose()

    def test_challenge_age_cannot_exceed_pose_freshness_even_if_expiry_is_larger(self):
        clock = MutableClock()
        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", freshness_timeout_s=0.6,
            heartbeat_timeout_s=1.5, challenge_ttl_s=0.5, clock_ns=clock,
        )
        session = str(uuid.uuid4())
        authorize(source, session)
        source._challenges[TEST_CHALLENGE] = (
            (session, 0), clock.now_ns, clock.now_ns + 900_000_000
        )
        delayed = packet(session, 1, source=source)
        clock.now_ns += 700_000_000
        self.assertFalse(
            source._accept_datagram(delayed, "100.80.1.2", clock.now_ns)
        )
        with self.assertRaises(RuntimeError):
            source.read_pose()

    def test_receiver_restart_and_challenge_rotation_reject_old_packets(self):
        clock = MutableClock()
        session = str(uuid.uuid4())
        first = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", clock_ns=clock,
        )
        authorize(first, session, challenge="first-challenge")
        historical = packet(session, 1, source=first)
        second = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", clock_ns=clock,
        )
        authorize(second, session, challenge="second-challenge")
        self.assertFalse(
            second._accept_datagram(historical, "100.80.1.2", clock.now_ns)
        )
        current = packet(session, 2, source=second)
        self.assertTrue(
            second._accept_datagram(current, "100.80.1.2", clock.now_ns)
        )

    def test_overlapping_challenge_accepts_inflight_pose_and_duplicate_hello_is_harmless(self):
        clock = MutableClock()
        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", clock_ns=clock,
        )
        session = str(uuid.uuid4())
        authorize(source, session, challenge="old-challenge")
        self.assertTrue(
            source._accept_datagram(
                packet(session, 1, source=source), "100.80.1.2", clock.now_ns
            )
        )
        sent = []
        sock = SimpleNamespace(sendto=lambda data, address: sent.append((data, address)))
        hello = encode_hello_packet(
            auth_token=TOKEN, robot_id="waveshare_leader",
            session_id=session, reconnect_epoch=0, hello_sequence=1,
        )
        self.assertTrue(source._accept_hello(hello, ("100.80.1.2", 9999), clock.now_ns, sock))
        self.assertFalse(source._accept_hello(hello, ("100.80.1.2", 9999), clock.now_ns, sock))
        inflight = packet(
            session, 2,
            receiver_session_id=source.receiver_session_id,
            receiver_challenge="old-challenge",
        )
        self.assertTrue(source._accept_datagram(inflight, "100.80.1.2", clock.now_ns))
        self.assertEqual(source.read_pose(), POSE)

    def test_lower_epoch_or_new_session_hello_cannot_take_over_fresh_state(self):
        clock = MutableClock()
        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", clock_ns=clock,
        )
        session = str(uuid.uuid4())
        authorize(source, session, epoch=2)
        source._accept_datagram(
            packet(session, 1, epoch=2, source=source),
            "100.80.1.2", clock.now_ns,
        )
        sock = SimpleNamespace(sendto=lambda *_args: None)
        lower = encode_hello_packet(
            auth_token=TOKEN, robot_id="waveshare_leader",
            session_id=session, reconnect_epoch=1, hello_sequence=0,
        )
        other = encode_hello_packet(
            auth_token=TOKEN, robot_id="waveshare_leader",
            session_id=str(uuid.uuid4()), reconnect_epoch=0, hello_sequence=0,
        )
        self.assertFalse(source._accept_hello(lower, ("100.80.1.2", 9999), clock.now_ns, sock))
        self.assertFalse(source._accept_hello(other, ("100.80.1.2", 9999), clock.now_ns, sock))
        self.assertEqual(source.read_pose(), POSE)
    def test_round_trip_is_bounded_authenticated_and_versioned(self):
        session = str(uuid.uuid4())
        encoded = packet(session, 7)
        self.assertLessEqual(len(encoded), MAX_DATAGRAM_BYTES)
        decoded = decode_pose_packet(
            encoded, auth_token=TOKEN, expected_robot_id="waveshare_leader"
        )
        self.assertEqual(decoded.sequence, 7)
        self.assertEqual(decoded.session_id, session)
        self.assertEqual(decoded.pose, POSE)

    def test_tamper_wrong_secret_and_wrong_robot_are_rejected(self):
        encoded = packet(str(uuid.uuid4()), 0)
        with self.assertRaises(PermissionError):
            decode_pose_packet(
                encoded, auth_token=b"x" * 32, expected_robot_id="waveshare_leader"
            )
        with self.assertRaises(ValueError):
            decode_pose_packet(encoded, auth_token=TOKEN, expected_robot_id="other")
        with self.assertRaises(ValueError):
            decode_pose_packet(b"x" * (MAX_DATAGRAM_BYTES + 1), auth_token=TOKEN, expected_robot_id="waveshare_leader")

    def test_receiver_replaces_latest_and_rejects_reorder_and_retired_session(self):
        clock = MutableClock()
        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36",
            port=9876,
            allowed_sender_ip="100.80.1.2",
            auth_token=TOKEN,
            expected_robot_id="waveshare_leader",
            clock_ns=clock,
        )
        first = str(uuid.uuid4())
        second = str(uuid.uuid4())
        authorize(source, first)
        self.assertTrue(source._accept_datagram(packet(first, 1, source=source), "100.80.1.2", clock.now_ns))
        self.assertTrue(source._accept_datagram(packet(first, 9, source=source), "100.80.1.2", clock.now_ns + 1))
        self.assertFalse(source._accept_datagram(packet(first, 8, source=source), "100.80.1.2", clock.now_ns + 2))
        self.assertEqual(source.read_pose(), POSE)
        authorize(source, second)
        self.assertTrue(source._accept_datagram(packet(second, 0, source=source), "100.80.1.2", clock.now_ns + 3))
        self.assertFalse(source._accept_datagram(packet(first, 10, source=source), "100.80.1.2", clock.now_ns + 4))
        self.assertEqual(source.generation, 2)
        self.assertEqual(source.polling_stats()["samples"], 3)
        self.assertEqual(source.polling_stats()["reordered"], 1)
        self.assertEqual(source.polling_stats()["sequence_gaps"], 7)

    def test_epoch_change_requires_new_generation(self):
        clock = MutableClock()
        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", clock_ns=clock,
        )
        session = str(uuid.uuid4())
        authorize(source, session, 2)
        self.assertTrue(source._accept_datagram(packet(session, 3, epoch=2, source=source), "100.80.1.2", clock.now_ns))
        self.assertFalse(source._accept_datagram(packet(session, 4, epoch=1, source=source), "100.80.1.2", clock.now_ns + 1))
        authorize(source, session, 3)
        self.assertTrue(source._accept_datagram(packet(session, 0, epoch=3, source=source), "100.80.1.2", clock.now_ns + 2))
        self.assertEqual(source.generation, 2)

    def test_freshness_uses_receiver_arrival_not_sender_clock(self):
        clock = MutableClock()
        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", freshness_timeout_s=0.6,
            heartbeat_timeout_s=1.5, clock_ns=clock,
        )
        session = str(uuid.uuid4())
        authorize(source, session)
        future_sender_clock = 9_000_000_000_000_000_000
        source._accept_datagram(
            packet(session, 0, sender_time=future_sender_clock, source=source),
            "100.80.1.2", clock.now_ns,
        )
        self.assertEqual(source.read_pose(), POSE)
        clock.now_ns += 700_000_000
        with self.assertRaisesRegex(RuntimeError, "stale"):
            source.read_pose()
        clock.now_ns += 1_000_000_000
        with self.assertRaisesRegex(RuntimeError, "disconnected"):
            source.read_pose()

    def test_unapproved_sender_never_replaces_state(self):
        clock = MutableClock()
        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", clock_ns=clock,
        )
        self.assertFalse(source._accept_datagram(packet(str(uuid.uuid4()), 0), "100.80.1.3", clock.now_ns))
        with self.assertRaises(RuntimeError):
            source.read_pose()

    def test_unauthenticated_spam_does_not_poison_valid_state_but_timeout_does(self):
        clock = MutableClock()
        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", clock_ns=clock,
        )
        session = str(uuid.uuid4())
        authorize(source, session)
        self.assertTrue(
            source._accept_datagram(
                packet(session, 0, source=source), "100.80.1.2", clock.now_ns
            )
        )
        for _ in range(10):
            source._accept_datagram(b"not authenticated", "100.80.1.2", clock.now_ns)
            source._accept_datagram(packet(session, 1, source=source), "100.80.1.3", clock.now_ns)
        self.assertEqual(source.read_pose(), POSE)
        self.assertEqual(source.polling_stats()["rejected"], 20)
        clock.now_ns += 700_000_000
        with self.assertRaisesRegex(RuntimeError, "stale"):
            source.read_pose()

    def test_future_arrival_is_clamped_and_cannot_extend_freshness(self):
        clock = MutableClock()
        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", clock_ns=clock,
        )
        session = str(uuid.uuid4())
        authorize(source, session)
        source._accept_datagram(
            packet(session, 0, source=source),
            "100.80.1.2",
            clock.now_ns + 99_000_000_000,
        )
        self.assertEqual(source.polling_stats()["sample_age_ms"], 0.0)
        clock.now_ns += 700_000_000
        with self.assertRaisesRegex(RuntimeError, "stale"):
            source.read_pose()

    def test_nonfinite_or_excessive_remote_timeouts_are_rejected(self):
        common = dict(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader",
        )
        for values in (
            {"freshness_timeout_s": float("inf")},
            {"freshness_timeout_s": 2.1},
            {"heartbeat_timeout_s": 5.1},
            {"challenge_ttl_s": float("nan")},
            {"freshness_timeout_s": 0.6, "challenge_ttl_s": 0.7},
        ):
            with self.assertRaises(ValueError):
                RemoteLeaderPoseSource(**common, **values)

    def test_auth_token_requires_private_owned_regular_file(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            token = root / "leader.token"
            token.write_bytes(TOKEN)
            token.chmod(0o600)
            self.assertEqual(load_auth_token(token), TOKEN)
            token.chmod(0o644)
            with self.assertRaisesRegex(ValueError, "0600"):
                load_auth_token(token)
            token.chmod(0o600)
            symlink = root / "linked.token"
            symlink.symlink_to(token)
            with self.assertRaisesRegex(ValueError, "symlink"):
                load_auth_token(symlink)
            with patch(
                "so101_motion.interactive.remote_leader.os.geteuid",
                return_value=os.stat(token).st_uid + 1,
            ):
                with self.assertRaisesRegex(ValueError, "owned"):
                    load_auth_token(token)
            if hasattr(os, "mkfifo"):
                fifo = root / "token.fifo"
                os.mkfifo(fifo)
                with self.assertRaisesRegex(ValueError, "regular file"):
                    load_auth_token(fifo)

    def test_tailscale_scope_rejects_public_or_wildcard_addresses(self):
        self.assertEqual(validate_tailscale_ipv4("100.110.26.36"), "100.110.26.36")
        for address in ("0.0.0.0", "127.0.0.1", "192.168.1.4", "8.8.8.8"):
            with self.assertRaises(ValueError):
                validate_tailscale_ipv4(address)

    def test_local_tailscale_bind_must_match_assigned_interface(self):
        self.assertEqual(
            _validate_local_tailscale_bind(
                "100.110.26.36", {"100.110.26.36"}
            ),
            "100.110.26.36",
        )
        with self.assertRaisesRegex(ValueError, "not assigned to tailscale0"):
            _validate_local_tailscale_bind(
                "100.110.26.36", {"100.80.1.2"}
            )

    def test_publisher_drops_backpressure_instead_of_queueing(self):
        class DatagramSocket:
            def setblocking(self, value):
                self.blocking = value

            def sendto(self, _packet, _destination):
                raise BlockingIOError()

            def recvfrom(self, _size):
                raise BlockingIOError()

            def bind(self, address):
                self.bound = address

            def close(self):
                return None

        fake = DatagramSocket()
        publisher = RemoteLeaderPublisher(
            destination_ip="100.110.26.36",
            port=9876,
            auth_token=TOKEN,
            robot_id="waveshare_leader",
            source_ip="100.88.71.113",
            socket_factory=lambda *_args: fake,
        )
        self.assertEqual(publisher.publish(POSE), 0)
        self.assertEqual(publisher.sequence, 0)
        self.assertFalse(fake.blocking)

    def test_publisher_sends_no_pose_before_receiver_handshake(self):
        class DatagramSocket:
            def __init__(self):
                self.sent = []
                self.received = []

            def setblocking(self, _value):
                return None

            def sendto(self, data, destination):
                self.sent.append((data, destination))
                return len(data)

            def recvfrom(self, _size):
                if not self.received:
                    raise BlockingIOError()
                return self.received.pop(0)

            def close(self):
                return None

            def bind(self, address):
                self.bound = address

        fake = DatagramSocket()
        publisher = RemoteLeaderPublisher(
                destination_ip="100.110.26.36", port=9876,
                auth_token=TOKEN, robot_id="waveshare_leader",
                source_ip="100.88.71.113",
                socket_factory=lambda *_args: fake,
            )
        try:
            publisher.publish(POSE)
            self.assertIn(b"so101.leader_hello", fake.sent[-1][0])
            receiver_session = str(uuid.uuid4())
            fake.received.append(
                (
                    encode_challenge_packet(
                        auth_token=TOKEN,
                        robot_id="waveshare_leader",
                        publisher_session_id=publisher.session_id,
                        reconnect_epoch=publisher.reconnect_epoch,
                        receiver_session_id=receiver_session,
                        challenge="live-challenge",
                        expires_after_ms=1000,
                        hello_sequence=0,
                    ),
                    ("100.110.26.36", 9876),
                )
            )
            publisher.publish(POSE)
            decoded = decode_pose_packet(
                fake.sent[-1][0],
                auth_token=TOKEN,
                expected_robot_id="waveshare_leader",
            )
            self.assertEqual(decoded.receiver_session_id, receiver_session)
            self.assertEqual(decoded.receiver_challenge, "live-challenge")
            refresh_deadline = publisher._challenge_refresh_ns
            fake.received.append(
                (
                    encode_challenge_packet(
                        auth_token=TOKEN,
                        robot_id="waveshare_leader",
                        publisher_session_id=publisher.session_id,
                        reconnect_epoch=publisher.reconnect_epoch,
                        receiver_session_id=receiver_session,
                        challenge="live-challenge",
                        expires_after_ms=1000,
                        hello_sequence=0,
                    ),
                    ("100.110.26.36", 9876),
                )
            )
            publisher._poll_challenges()
            self.assertEqual(publisher._challenge_refresh_ns, refresh_deadline)
        finally:
            publisher.close()

    def test_publisher_accepts_120_and_170_ms_challenge_rtt(self):
        for delay_ms in (120, 170):
            clock = MutableClock()

            class DatagramSocket:
                def __init__(self):
                    self.sent = []
                    self.received = []
                def setblocking(self, _value): pass
                def bind(self, _address): pass
                def sendto(self, data, destination):
                    self.sent.append((data, destination))
                    return len(data)
                def recvfrom(self, _size):
                    if not self.received: raise BlockingIOError()
                    return self.received.pop(0)
                def close(self): pass

            fake = DatagramSocket()
            publisher = RemoteLeaderPublisher(
                destination_ip="100.110.26.36", port=9876,
                source_ip="100.88.71.113", auth_token=TOKEN,
                robot_id="waveshare_leader", socket_factory=lambda *_args: fake,
                clock_ns=clock,
            )
            publisher.publish(POSE)
            first_hello = decode_hello_packet(
                fake.sent[-1][0], auth_token=TOKEN,
                expected_robot_id="waveshare_leader",
            )
            clock.now_ns += 100_000_000
            publisher.publish(POSE)
            clock.now_ns += (delay_ms - 100) * 1_000_000
            fake.received.append(
                (
                    encode_challenge_packet(
                        auth_token=TOKEN, robot_id="waveshare_leader",
                        publisher_session_id=publisher.session_id,
                        reconnect_epoch=publisher.reconnect_epoch,
                        receiver_session_id=str(uuid.uuid4()),
                        challenge=f"challenge-{delay_ms}", expires_after_ms=500,
                        hello_sequence=first_hello[2],
                    ),
                    ("100.110.26.36", 9876),
                )
            )
            publisher.publish(POSE)
            self.assertEqual(publisher._challenge, f"challenge-{delay_ms}")
            self.assertEqual(publisher.sequence, 1)

    def test_publisher_tolerates_lost_and_reordered_challenge_responses(self):
        clock = MutableClock()

        class DatagramSocket:
            def __init__(self): self.sent, self.received = [], []
            def setblocking(self, _value): pass
            def bind(self, _address): pass
            def sendto(self, data, destination):
                self.sent.append((data, destination)); return len(data)
            def recvfrom(self, _size):
                if not self.received: raise BlockingIOError()
                return self.received.pop(0)
            def close(self): pass

        fake = DatagramSocket()
        publisher = RemoteLeaderPublisher(
            destination_ip="100.110.26.36", port=9876,
            source_ip="100.88.71.113", auth_token=TOKEN,
            robot_id="waveshare_leader", socket_factory=lambda *_args: fake,
            clock_ns=clock,
        )
        publisher.publish(POSE)
        clock.now_ns += 100_000_000
        publisher.publish(POSE)
        receiver_session = str(uuid.uuid4())
        for hello_sequence in (1, 0):
            fake.received.append(
                (
                    encode_challenge_packet(
                        auth_token=TOKEN, robot_id="waveshare_leader",
                        publisher_session_id=publisher.session_id,
                        reconnect_epoch=0,
                        receiver_session_id=receiver_session,
                        challenge=f"challenge-{hello_sequence}",
                        expires_after_ms=500,
                        hello_sequence=hello_sequence,
                    ),
                    ("100.110.26.36", 9876),
                )
            )
        clock.now_ns += 70_000_000
        publisher.publish(POSE)
        self.assertIsNotNone(publisher._challenge)
        self.assertEqual(publisher.sequence, 1)

    def test_real_udp_socket_hello_challenge_pose_exchange(self):
        publisher_socket, receiver = socket.socketpair(type=socket.SOCK_DGRAM)
        receiver.settimeout(1.0)

        class LoopbackAdapter:
            def __init__(self):
                self.sock = publisher_socket
            def setblocking(self, value): self.sock.setblocking(value)
            def bind(self, _address): pass
            def sendto(self, data, _destination): return self.sock.send(data)
            def recvfrom(self, size):
                data = self.sock.recv(size)
                return data, ("100.110.26.36", 9876)
            def close(self): self.sock.close()

        adapter = LoopbackAdapter()
        publisher = RemoteLeaderPublisher(
            destination_ip="100.110.26.36", port=9876,
            source_ip="100.88.71.113", auth_token=TOKEN,
            robot_id="waveshare_leader", socket_factory=lambda *_args: adapter,
        )
        try:
            publisher.publish(POSE)
            hello_data = receiver.recv(MAX_DATAGRAM_BYTES)
            session_id, epoch, hello_sequence = decode_hello_packet(
                hello_data, auth_token=TOKEN,
                expected_robot_id="waveshare_leader",
            )
            receiver_session = str(uuid.uuid4())
            receiver.send(
                encode_challenge_packet(
                    auth_token=TOKEN, robot_id="waveshare_leader",
                    publisher_session_id=session_id, reconnect_epoch=epoch,
                    receiver_session_id=receiver_session,
                    challenge="real-socket-challenge", expires_after_ms=500,
                    hello_sequence=hello_sequence,
                )
            )
            publisher.publish(POSE)
            pose_data = receiver.recv(MAX_DATAGRAM_BYTES)
            decoded = decode_pose_packet(
                pose_data, auth_token=TOKEN,
                expected_robot_id="waveshare_leader",
            )
            self.assertEqual(decoded.pose, POSE)
            self.assertEqual(decoded.receiver_session_id, receiver_session)
        finally:
            publisher.close()
            receiver.close()

    def test_valid_then_noise_batch_keeps_valid_pose_and_drain_is_bounded(self):
        clock = MutableClock()
        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader", clock_ns=clock,
        )
        session = str(uuid.uuid4())
        authorize(source, session)
        batch = [
            (packet(session, 1, source=source), ("100.80.1.2", 9000), clock.now_ns),
            (b"noise", ("100.80.1.2", 9000), clock.now_ns),
        ]
        source._process_batch(batch, SimpleNamespace(sendto=lambda *_args: None))
        self.assertEqual(source.read_pose(), POSE)

        class EndlessNoise:
            def __init__(self):
                self.calls = 0

            def recvmsg(self, *_args):
                self.calls += 1
                return b"noise", [], 0, ("100.80.1.2", 9000)

        endless = EndlessNoise()
        drained = source._drain_batch(endless)
        self.assertEqual(len(drained), 64)
        self.assertEqual(endless.calls, 64)

    def test_publisher_udp_oserror_is_retried_without_process_failure(self):
        class FailingSocket:
            def setblocking(self, _value): pass
            def bind(self, _address): pass
            def recvfrom(self, _size): raise OSError("temporary receive failure")
            def sendto(self, _data, _address): raise OSError("network unreachable")
            def close(self): pass

        publisher = RemoteLeaderPublisher(
                destination_ip="100.110.26.36", port=9876,
                source_ip="100.88.71.113", auth_token=TOKEN,
                robot_id="waveshare_leader",
                socket_factory=lambda *_args: FailingSocket(),
            )
        self.assertEqual(publisher.publish(POSE), 0)
        self.assertIsNone(publisher._challenge)
        self.assertGreater(publisher._network_retry_after_ns, 0)

        class SendFailingSocket(FailingSocket):
            def recvfrom(self, _size): raise BlockingIOError()

        publisher = RemoteLeaderPublisher(
                destination_ip="100.110.26.36", port=9876,
                source_ip="100.88.71.113", auth_token=TOKEN,
                robot_id="waveshare_leader",
                socket_factory=lambda *_args: SendFailingSocket(),
            )
        self.assertEqual(publisher.publish(POSE), 0)
        self.assertGreater(publisher._network_retry_after_ns, 0)

    def test_same_receiver_object_reconnect_rotates_all_protocol_state(self):
        class FakeSocket:
            def setsockopt(self, *_args): pass
            def settimeout(self, _value): pass
            def bind(self, _address): pass
            def close(self): pass

        class FakeThread:
            def start(self): pass
            def join(self, timeout=None): pass

        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36", port=9876,
            allowed_sender_ip="100.80.1.2", auth_token=TOKEN,
            expected_robot_id="waveshare_leader",
            socket_factory=lambda *_args: FakeSocket(),
        )
        with patch(
            "so101_motion.interactive.remote_leader.threading.Thread",
            return_value=FakeThread(),
        ):
            source.connect()
            first_receiver = source.receiver_session_id
            session = str(uuid.uuid4())
            authorize(source, session)
            source._accept_datagram(
                packet(session, 1, source=source),
                "100.80.1.2", source._clock_ns(),
            )
            source.close()
            source.connect()
        self.assertNotEqual(source.receiver_session_id, first_receiver)
        self.assertEqual(source.generation, 0)
        self.assertEqual(len(source._challenges), 0)
        with self.assertRaises(RuntimeError):
            source.read_pose()

    def test_kernel_buffered_burst_collapses_to_newest_old_packet(self):
        clock = MutableClock(now_ns=10_000_000_000)
        wall_now = 100_000_000_000
        session = str(uuid.uuid4())
        kernel_arrival_wall = wall_now - 2_000_000_000
        seconds, nanoseconds = divmod(kernel_arrival_wall, 1_000_000_000)
        timestamp_option = 35
        ancillary = [
            (
                socket.SOL_SOCKET,
                timestamp_option,
                struct.pack("@ll", seconds, nanoseconds),
            )
        ]

        class BufferedSocket:
            def __init__(self):
                self.items = [
                    (packet(session, sequence), ancillary, 0, ("100.80.1.2", 9000))
                    for sequence in (1, 5, 9)
                ]

            def recvmsg(self, *_args):
                if not self.items:
                    raise BlockingIOError()
                return self.items.pop(0)

        source = RemoteLeaderPoseSource(
            bind_ip="100.110.26.36",
            port=9876,
            allowed_sender_ip="100.80.1.2",
            auth_token=TOKEN,
            expected_robot_id="waveshare_leader",
            freshness_timeout_s=0.6,
            heartbeat_timeout_s=1.5,
            clock_ns=clock,
            wall_clock_ns=lambda: wall_now,
        )
        source._kernel_timestamps = True
        source._timestamp_socket_option = timestamp_option
        authorize(source, session)
        buffered = BufferedSocket()
        buffered.items = [
            (packet(session, sequence, source=source), ancillary, 0, ("100.80.1.2", 9000))
            for sequence in (1, 5, 9)
        ]
        batch = source._drain_batch(buffered)
        source._process_batch(batch, buffered)
        stats = source.polling_stats()
        self.assertEqual(stats["samples"], 1)
        self.assertEqual(stats["latest_sequence"], 9)
        with self.assertRaisesRegex(RuntimeError, "disconnected"):
            source.read_pose()


class LinuxCameraDiscoveryTests(unittest.TestCase):
    def test_only_stable_index0_v4l_paths_are_listed(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name in (
                "usb-global-video-index0", "usb-global-video-index1",
                "usb-wrist-video-index0", "usb-wrist-video-index1",
            ):
                (root / name).touch()
            devices = _discover_v4l2_cameras(root)
            self.assertEqual(len(devices), 2)
            self.assertTrue(all(str(item["id"]).endswith("video-index0") for item in devices))
            catalog = _camera_catalog(devices)
            self.assertTrue(all(str(item["key"]).startswith("v4l2:/") for item in catalog))
            selected = _default_camera_selection(
                catalog,
                global_selector=str(catalog[0]["key"]),
                wrist_selector=str(catalog[1]["key"]),
                expected_global_serial="global",
                expected_wrist_serial="wrist",
            )
            self.assertNotEqual(selected["global"], selected["wrist"])
            config = _selected_device_config(
                catalog[0], role="global", verified_fps=30, resolution_key="640x480"
            )
            self.assertIsInstance(config.index, Path)

    def test_verified_serials_receive_role_labels_without_video_numbers(self):
        devices = [
            {"id": "/dev/v4l/by-id/usb-Arducam_Arducam-5648-5MP-S-HDR_SN0001-video-index0", "backend_api": "V4L2"},
            {"id": "/dev/v4l/by-id/usb-CN02KX4NLG0004ABK00_USB_Camera_CN02KX4NLG0004ABK00-video-index0", "backend_api": "V4L2"},
        ]
        catalog = _camera_catalog(devices)
        self.assertTrue(catalog[0]["name"].startswith("Global ·"))
        self.assertTrue(catalog[1]["name"].startswith("Wrist ·"))
        self.assertNotIn("/dev/video", str(catalog))

    def test_extra_camera_does_not_change_identity_derived_defaults(self):
        devices = [
            {"id": "/dev/v4l/by-id/usb-AAA-extra-video-index0", "backend_api": "V4L2"},
            {"id": "/dev/v4l/by-id/usb-Arducam_SN0001-video-index0", "backend_api": "V4L2"},
            {"id": "/dev/v4l/by-id/usb-CN02KX4NLG0004ABK00-video-index0", "backend_api": "V4L2"},
        ]
        catalog = _camera_catalog(devices)
        selected = _default_camera_selection(
            catalog, global_selector=None, wrist_selector=None
        )
        self.assertIn("SN0001", selected["global"])
        self.assertIn("CN02KX4NLG0004ABK00", selected["wrist"])

    def test_swapped_or_missing_verified_roles_are_rejected(self):
        devices = [
            {"id": "/dev/v4l/by-id/usb-Arducam_SN0001-video-index0", "backend_api": "V4L2"},
            {"id": "/dev/v4l/by-id/usb-CN02KX4NLG0004ABK00-video-index0", "backend_api": "V4L2"},
        ]
        catalog = _camera_catalog(devices)
        with self.assertRaisesRegex(ValueError, "global camera"):
            _default_camera_selection(
                catalog,
                global_selector=str(devices[1]["id"]),
                wrist_selector=str(devices[0]["id"]),
            )
        with self.assertRaisesRegex(ValueError, "exactly one stable wrist"):
            _default_camera_selection(
                _camera_catalog(devices[:1]),
                global_selector=None,
                wrist_selector=None,
            )

    def test_broken_and_non_character_stable_paths_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            broken = root / "camera-video-index0"
            broken.symlink_to(root / "missing")
            self.assertIn(
                "broken",
                " ".join(
                    _linux_character_device_errors(
                        broken, "camera", index0=True
                    )
                ),
            )
            regular = root / "regular"
            regular.touch()
            non_character = root / "other-video-index0"
            non_character.symlink_to(regular)
            errors = " ".join(
                _linux_character_device_errors(
                    non_character, "camera", index0=True
                )
            )
            self.assertIn("does not resolve to a character device", errors)

    def test_camera_permission_failure_is_reported(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            regular = root / "regular"
            regular.touch()
            camera = root / "camera-video-index0"
            camera.symlink_to(regular)
            with patch(
                "so101_motion.interactive.physical_server.os.access",
                return_value=False,
            ):
                errors = _linux_character_device_errors(
                    camera, "camera", index0=True
                )
            self.assertIn("not readable/writable", " ".join(errors))

    def test_preflight_reports_dialout_fix_without_opening_serial(self):
        with tempfile.TemporaryDirectory() as directory:
            workspace = Path(directory)
            serial = workspace / "follower"
            serial.touch()
            calibration = workspace / "calibration/so_follower"
            calibration.mkdir(parents=True)
            (calibration / "waveshare_follower.json").write_text("{}")
            urdf = workspace / "robot.urdf"
            urdf.write_text("<robot/>")
            boundary = workspace / "boundary.json"
            boundary.write_text("{}")
            args = SimpleNamespace(
                serial_port=str(serial),
                calibration_dir=Path("calibration/so_follower"),
                urdf=Path("robot.urdf"),
                camera_boundary=Path("boundary.json"),
                robot_id="waveshare_follower",
                remote_leader_auth_token_file=None,
                ui_auth_token_file=None,
            )
            with (
                patch("so101_motion.interactive.physical_server.sys.platform", "linux"),
                patch("so101_motion.interactive.physical_server.os.access", return_value=False),
                patch(
                    "so101_motion.interactive.physical_server._discover_v4l2_cameras",
                    return_value=[{"id": "a"}, {"id": "b"}],
                ),
                patch.dict("os.environ", {"USER": "blue-lobster"}),
            ):
                errors = _deployment_preflight(args, workspace)
            joined = " ".join(errors)
            self.assertIn("sudo usermod -aG dialout blue-lobster", joined)
            self.assertIn("do not chmod", joined)
            self.assertIn("stable /dev/serial/by-id identity", joined)


@unittest.skipUnless(
    importlib.util.find_spec("fastapi")
    and importlib.util.find_spec("starlette.testclient"),
    "interactive UI optional dependencies are unavailable",
)
class RemoteUiPolicyTests(unittest.TestCase):
    class Runtime:
        def __init__(self):
            self.control_client_id = None
            self.closed = False
            self.handled = []
            self.released = []

        async def run(self, _publish):
            while not self.closed:
                import asyncio
                await asyncio.sleep(0.01)

        def close(self):
            self.closed = True

        def register_client(self, client_id):
            if self.control_client_id is None:
                self.control_client_id = client_id
                return "control"
            return "observer"

        def release_client(self, client_id):
            self.released.append(client_id)
            if self.control_client_id == client_id:
                self.control_client_id = None

        def handle_control_message(self, _client_id, message):
            self.handled.append(dict(message))

        def render_jpeg(self, *_args, **_kwargs):
            return b"jpeg"

    def test_remote_ui_requires_cookie_and_exact_origin(self):
        from fastapi.testclient import TestClient

        origin = "http://100.110.26.36:8765"
        app = create_app(
            self.Runtime(), port=8765, allowed_origins=(origin,), auth_token=TOKEN
        )
        with TestClient(app, base_url=origin) as client:
            self.assertEqual(client.get("/").status_code, 401)
            self.assertEqual(client.get("/app.js").status_code, 401)
            self.assertEqual(client.post("/auth", data={"token": "bad"}).status_code, 403)
            response = client.post(
                "/auth", data={"token": TOKEN.decode()}, follow_redirects=False
            )
            self.assertEqual(response.status_code, 303)
            self.assertEqual(client.get("/").status_code, 200)
            cookie = client.cookies.get("so101_ui_session")
            self.assertIsNotNone(cookie)
            with client.websocket_connect(
                "/ws",
                headers={
                    "origin": origin,
                    "cookie": f"so101_ui_session={cookie}",
                },
            ) as websocket:
                self.assertEqual(websocket.receive_json()["role"], "control")
            with self.assertRaises(Exception):
                with client.websocket_connect(
                    "/ws",
                    headers={
                        "origin": "http://100.110.26.37:8765",
                        "cookie": f"so101_ui_session={cookie}",
                    },
                ):
                    pass

    def test_remote_ui_rejects_wildcard_origin_configuration(self):
        with self.assertRaisesRegex(ValueError, "wildcard"):
            create_app(
                self.Runtime(),
                port=8765,
                allowed_origins=("http://0.0.0.0:8765",),
                auth_token=TOKEN,
            )

    def test_expired_challenge_drops_queued_motion_and_requires_reacquire(self):
        from fastapi.testclient import TestClient

        clock = MutableClock()
        origin = "http://100.110.26.36:8765"
        runtime = self.Runtime()
        app = create_app(
            runtime,
            port=8765,
            allowed_origins=(origin,),
            auth_token=TOKEN,
            clock_ns=clock,
            control_challenge_ttl_s=0.5,
        )
        with TestClient(app, base_url=origin) as client:
            client.post("/auth", data={"token": TOKEN.decode()})
            cookie = client.cookies.get("so101_ui_session")
            headers = {
                "origin": origin,
                "cookie": f"so101_ui_session={cookie}",
            }
            with client.websocket_connect("/ws", headers=headers) as websocket:
                initial = websocket.receive_json()
                old = initial["control_challenge"]
                clock.now_ns += 600_000_000
                websocket.send_json(
                    {"type": "heartbeat", "sequence": 0, "control_challenge": old}
                )
                observer = websocket.receive_json()
                self.assertEqual(observer["role"], "observer")
                websocket.receive_json()
                newest = observer["control_challenge"]
                for sequence, message in enumerate(
                    (
                        {"type": "arm", "confirmed": True},
                        {"type": "key_down", "code": "KeyK"},
                        {
                            "type": "request_transition",
                            "event": "request_home",
                            "confirmed": True,
                        },
                    ),
                    start=1,
                ):
                    websocket.send_json(
                        {
                            **message,
                            "sequence": sequence,
                            "control_challenge": old,
                        }
                    )
                    newest_message = websocket.receive_json()
                    newest = newest_message["control_challenge"]
                    websocket.receive_json()
                self.assertEqual(runtime.handled, [])
                self.assertIsNone(runtime.control_client_id)
                websocket.send_json(
                    {
                        "type": "take_control",
                        "sequence": 4,
                        "control_challenge": newest,
                    }
                )
                self.assertEqual(websocket.receive_json()["role"], "control")
                self.assertIsNotNone(runtime.control_client_id)

    def test_random_ui_session_expires_and_restart_invalidates_cookie(self):
        from fastapi.testclient import TestClient

        clock = MutableClock()
        origin = "http://100.110.26.36:8765"
        app = create_app(
            self.Runtime(), port=8765, allowed_origins=(origin,),
            auth_token=TOKEN, clock_ns=clock, ui_session_ttl_s=1.0,
        )
        with TestClient(app, base_url=origin) as client:
            client.post("/auth", data={"token": TOKEN.decode()})
            cookie = client.cookies.get("so101_ui_session")
            self.assertEqual(client.get("/").status_code, 200)
            clock.now_ns += 1_100_000_000
            self.assertEqual(client.get("/").status_code, 401)

    def test_expired_live_websocket_is_closed_and_capacity_is_reusable(self):
        from fastapi.testclient import TestClient

        class PublishingRuntime(self.Runtime):
            async def run(self, publish):
                import asyncio

                while not self.closed:
                    await publish({"type": "session_snapshot", "armed": False})
                    await asyncio.sleep(0.01)

        clock = MutableClock()
        origin = "http://100.110.26.36:8765"
        runtime = PublishingRuntime()
        app = create_app(
            runtime, port=8765, allowed_origins=(origin,), auth_token=TOKEN,
            clock_ns=clock, ui_session_ttl_s=1.0,
        )
        with TestClient(app, base_url=origin) as client:
            client.post("/auth", data={"token": TOKEN.decode()})
            cookie = client.cookies.get("so101_ui_session")
            headers = {
                "origin": origin,
                "cookie": f"so101_ui_session={cookie}",
            }
            with client.websocket_connect("/ws", headers=headers) as websocket:
                websocket.receive_json()
                clock.now_ns += 1_100_000_000
                with self.assertRaises(Exception):
                    while True:
                        websocket.receive_json()
            self.assertIsNone(runtime.control_client_id)
            client.post("/auth", data={"token": TOKEN.decode()})
            replacement_cookie = client.cookies.get("so101_ui_session")
            with client.websocket_connect(
                "/ws",
                headers={
                    "origin": origin,
                    "cookie": f"so101_ui_session={replacement_cookie}",
                },
            ) as replacement:
                self.assertEqual(replacement.receive_json()["role"], "control")
        restarted = create_app(
            self.Runtime(), port=8765, allowed_origins=(origin,),
            auth_token=TOKEN,
        )
        with TestClient(restarted, base_url=origin) as client:
            client.cookies.set("so101_ui_session", cookie)
            self.assertEqual(client.get("/").status_code, 401)

    def test_auth_and_websocket_payload_bounds(self):
        from fastapi.testclient import TestClient

        origin = "http://100.110.26.36:8765"
        runtime = self.Runtime()
        app = create_app(
            runtime, port=8765, allowed_origins=(origin,), auth_token=TOKEN
        )
        with TestClient(app, base_url=origin) as client:
            self.assertEqual(
                client.post("/auth", content=b"x" * 4097).status_code, 413
            )
            client.post("/auth", data={"token": TOKEN.decode()})
            cookie = client.cookies.get("so101_ui_session")
            with client.websocket_connect(
                "/ws",
                headers={
                    "origin": origin,
                    "cookie": f"so101_ui_session={cookie}",
                },
            ) as websocket:
                websocket.receive_json()
                websocket.send_text("x" * 16_385)
                self.assertEqual(websocket.receive_json()["role"], "observer")
                error = websocket.receive_json()
                self.assertEqual(error["type"], "protocol_error")
                self.assertEqual(runtime.handled, [])

    def test_remote_ui_enforces_bounded_client_count(self):
        from fastapi.testclient import TestClient

        origin = "http://100.110.26.36:8765"
        app = create_app(
            self.Runtime(), port=8765, allowed_origins=(origin,), auth_token=TOKEN
        )
        with TestClient(app, base_url=origin) as client:
            client.post("/auth", data={"token": TOKEN.decode()})
            cookie = client.cookies.get("so101_ui_session")
            headers = {
                "origin": origin,
                "cookie": f"so101_ui_session={cookie}",
            }
            contexts = []
            try:
                for _ in range(8):
                    context = client.websocket_connect("/ws", headers=headers)
                    websocket = context.__enter__()
                    websocket.receive_json()
                    contexts.append(context)
                with self.assertRaises(Exception):
                    with client.websocket_connect("/ws", headers=headers):
                        pass
            finally:
                for context in reversed(contexts):
                    context.__exit__(None, None, None)

    def test_concurrent_websocket_handshakes_respect_pending_capacity(self):
        from fastapi.testclient import TestClient

        origin = "http://100.110.26.36:8765"
        app = create_app(
            self.Runtime(), port=8765, allowed_origins=(origin,), auth_token=TOKEN
        )
        with TestClient(app, base_url=origin) as client:
            client.post("/auth", data={"token": TOKEN.decode()})
            cookie = client.cookies.get("so101_ui_session")
            headers = {
                "origin": origin,
                "cookie": f"so101_ui_session={cookie}",
            }
            start = threading.Barrier(10)
            release = threading.Event()
            result_lock = threading.Lock()
            accepted = []
            rejected = []

            def connect(index):
                start.wait()
                try:
                    with client.websocket_connect("/ws", headers=headers) as websocket:
                        websocket.receive_json()
                        with result_lock:
                            accepted.append(index)
                        release.wait(timeout=3.0)
                except Exception:
                    with result_lock:
                        rejected.append(index)

            threads = [threading.Thread(target=connect, args=(index,)) for index in range(9)]
            for thread in threads:
                thread.start()
            start.wait()
            deadline = time.monotonic() + 3.0
            while len(accepted) + len(rejected) < 9 and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertEqual(len(accepted), 8)
            self.assertEqual(len(rejected), 1)
            release.set()
            for thread in threads:
                thread.join(timeout=3.0)
