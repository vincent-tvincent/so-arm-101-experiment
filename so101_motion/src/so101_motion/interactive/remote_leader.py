"""Authenticated latest-state transport for split-host SO-101 leader input."""

from __future__ import annotations

import hashlib
import hmac
import ipaddress
import json
import math
import os
import secrets
import socket
import stat
import struct
import sys
import threading
import time
import uuid
from collections import OrderedDict, deque
from dataclasses import dataclass
from typing import Callable, Mapping

from ..models import ALL_JOINT_NAMES


PROTOCOL_VERSION = 1
MESSAGE_TYPE = "so101.leader_pose"
HELLO_TYPE = "so101.leader_hello"
CHALLENGE_TYPE = "so101.receiver_challenge"
MAX_DATAGRAM_BYTES = 4096
MIN_AUTH_TOKEN_BYTES = 16
MAX_DRAIN_DATAGRAMS = 64


def _canonical_json(value: Mapping[str, object]) -> bytes:
    return json.dumps(
        value, sort_keys=True, separators=(",", ":"), ensure_ascii=True
    ).encode("ascii")


def load_auth_token(path) -> bytes:
    path = os.fspath(path)
    try:
        initial = os.lstat(path)
        if stat.S_ISLNK(initial.st_mode):
            raise ValueError(f"authentication token must not be a symlink: {path}")
        if not stat.S_ISREG(initial.st_mode):
            raise ValueError(f"authentication token is not a regular file: {path}")
    except OSError as exc:
        raise ValueError(f"authentication token cannot be inspected safely: {path}: {exc}") from exc
    flags = (
        os.O_RDONLY
        | getattr(os, "O_CLOEXEC", 0)
        | getattr(os, "O_NOFOLLOW", 0)
        | getattr(os, "O_NONBLOCK", 0)
    )
    try:
        descriptor = os.open(path, flags)
    except OSError as exc:
        raise ValueError(f"authentication token cannot be opened safely: {path}: {exc}") from exc
    try:
        info = os.fstat(descriptor)
        if not stat.S_ISREG(info.st_mode):
            raise ValueError(f"authentication token is not a regular file: {path}")
        if os.name == "posix":
            if info.st_uid != os.geteuid():
                raise ValueError(f"authentication token is not owned by the current user: {path}")
            if stat.S_IMODE(info.st_mode) & 0o077:
                raise ValueError(f"authentication token permissions must be 0600 or stricter: {path}")
        token = os.read(descriptor, 4097).strip()
        if len(token) > 4096:
            raise ValueError("authentication token file exceeds 4096 bytes")
    finally:
        os.close(descriptor)
    if len(token) < MIN_AUTH_TOKEN_BYTES:
        raise ValueError(
            f"authentication token in {path} must contain at least "
            f"{MIN_AUTH_TOKEN_BYTES} bytes"
        )
    return token


def _has_valid_hmac(data: bytes, auth_token: bytes) -> bool:
    if not data or len(data) > MAX_DATAGRAM_BYTES:
        return False
    try:
        message = json.loads(data.decode("utf-8"))
        if not isinstance(message, dict):
            return False
        signature = message.pop("auth")
        expected = hmac.new(auth_token, _canonical_json(message), hashlib.sha256).hexdigest()
        return isinstance(signature, str) and hmac.compare_digest(signature, expected)
    except Exception:
        return False


def validate_tailscale_ipv4(value: str) -> str:
    address = ipaddress.ip_address(value)
    network = ipaddress.ip_network("100.64.0.0/10")
    if address.version != 4 or address not in network:
        raise ValueError(f"{value!r} is not a Tailscale IPv4 address in 100.64.0.0/10")
    return str(address)


def encode_pose_packet(
    pose: Mapping[str, float],
    *,
    auth_token: bytes,
    robot_id: str,
    session_id: str,
    reconnect_epoch: int,
    sequence: int,
    receiver_session_id: str,
    receiver_challenge: str,
    sender_wall_time_ns: int | None = None,
) -> bytes:
    if len(auth_token) < MIN_AUTH_TOKEN_BYTES:
        raise ValueError("auth_token is too short")
    uuid.UUID(session_id)
    uuid.UUID(receiver_session_id)
    if not receiver_challenge or len(receiver_challenge) > 128:
        raise ValueError("receiver_challenge must contain 1-128 characters")
    if not robot_id or len(robot_id) > 128:
        raise ValueError("robot_id must contain 1-128 characters")
    if isinstance(reconnect_epoch, bool) or not 0 <= reconnect_epoch < 2**63:
        raise ValueError("reconnect_epoch must be a non-negative 63-bit integer")
    if isinstance(sequence, bool) or not 0 <= sequence < 2**63:
        raise ValueError("sequence must be a non-negative 63-bit integer")
    if set(pose) != set(ALL_JOINT_NAMES):
        raise ValueError("pose must contain exactly the six SO-101 joints")
    normalized = {name: float(pose[name]) for name in ALL_JOINT_NAMES}
    if not all(math.isfinite(value) for value in normalized.values()):
        raise ValueError("pose contains a non-finite value")
    payload = {
        "version": PROTOCOL_VERSION,
        "type": MESSAGE_TYPE,
        "robot_id": robot_id,
        "session_id": session_id,
        "reconnect_epoch": reconnect_epoch,
        "sequence": sequence,
        "receiver_session_id": receiver_session_id,
        "receiver_challenge": receiver_challenge,
        # Informational only. Receivers use their own arrival clock for age.
        "sender_wall_time_ns": time.time_ns()
        if sender_wall_time_ns is None
        else int(sender_wall_time_ns),
        "pose": normalized,
    }
    signature = hmac.new(auth_token, _canonical_json(payload), hashlib.sha256).hexdigest()
    encoded = _canonical_json({**payload, "auth": signature})
    if len(encoded) > MAX_DATAGRAM_BYTES:
        raise ValueError("encoded leader packet exceeds the protocol size bound")
    return encoded


@dataclass(frozen=True, slots=True)
class DecodedPosePacket:
    robot_id: str
    session_id: str
    reconnect_epoch: int
    sequence: int
    receiver_session_id: str
    receiver_challenge: str
    sender_wall_time_ns: int
    pose: dict[str, float]


def decode_pose_packet(
    data: bytes, *, auth_token: bytes, expected_robot_id: str
) -> DecodedPosePacket:
    if len(auth_token) < MIN_AUTH_TOKEN_BYTES:
        raise ValueError("auth_token is too short")
    if not data or len(data) > MAX_DATAGRAM_BYTES:
        raise ValueError("leader packet is empty or exceeds the size bound")
    try:
        message = json.loads(data.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ValueError("leader packet is not valid UTF-8 JSON") from exc
    if not isinstance(message, dict):
        raise ValueError("leader packet must be a JSON object")
    required = {
        "version", "type", "robot_id", "session_id", "reconnect_epoch",
        "sequence", "receiver_session_id", "receiver_challenge",
        "sender_wall_time_ns", "pose", "auth",
    }
    if set(message) != required:
        raise ValueError("leader packet fields do not match protocol version 1")
    signature = message.pop("auth")
    if not isinstance(signature, str) or len(signature) != 64:
        raise ValueError("leader packet authentication field is malformed")
    expected = hmac.new(auth_token, _canonical_json(message), hashlib.sha256).hexdigest()
    if not hmac.compare_digest(signature, expected):
        raise PermissionError("leader packet authentication failed")
    if message["version"] != PROTOCOL_VERSION or message["type"] != MESSAGE_TYPE:
        raise ValueError("unsupported leader protocol version or message type")
    if message["robot_id"] != expected_robot_id:
        raise ValueError("leader packet robot_id does not match the configured leader")
    session_id = str(message["session_id"])
    uuid.UUID(session_id)
    receiver_session_id = str(message["receiver_session_id"])
    uuid.UUID(receiver_session_id)
    receiver_challenge = message["receiver_challenge"]
    if not isinstance(receiver_challenge, str) or not 1 <= len(receiver_challenge) <= 128:
        raise ValueError("leader packet receiver challenge is malformed")
    epoch = message["reconnect_epoch"]
    sequence = message["sequence"]
    sender_time = message["sender_wall_time_ns"]
    if any(
        isinstance(value, bool)
        or not isinstance(value, int)
        or not 0 <= value < 2**63
        for value in (epoch, sequence, sender_time)
    ):
        raise ValueError("leader packet counters/timestamp must be non-negative 63-bit integers")
    pose = message["pose"]
    if not isinstance(pose, dict) or set(pose) != set(ALL_JOINT_NAMES):
        raise ValueError("leader packet pose must contain exactly six joints")
    if any(
        isinstance(pose[name], bool) or not isinstance(pose[name], (int, float))
        for name in ALL_JOINT_NAMES
    ):
        raise ValueError("leader packet pose values must be JSON numbers")
    normalized = {name: float(pose[name]) for name in ALL_JOINT_NAMES}
    if not all(math.isfinite(value) for value in normalized.values()):
        raise ValueError("leader packet pose contains non-finite data")
    return DecodedPosePacket(
        robot_id=expected_robot_id,
        session_id=session_id,
        reconnect_epoch=epoch,
        sequence=sequence,
        receiver_session_id=receiver_session_id,
        receiver_challenge=receiver_challenge,
        sender_wall_time_ns=sender_time,
        pose=normalized,
    )


def _encode_signed(payload: Mapping[str, object], auth_token: bytes) -> bytes:
    signature = hmac.new(auth_token, _canonical_json(payload), hashlib.sha256).hexdigest()
    encoded = _canonical_json({**payload, "auth": signature})
    if len(encoded) > MAX_DATAGRAM_BYTES:
        raise ValueError("remote leader protocol message exceeds size bound")
    return encoded


def _decode_signed(data: bytes, auth_token: bytes) -> dict[str, object]:
    if not data or len(data) > MAX_DATAGRAM_BYTES:
        raise ValueError("protocol message is empty or oversized")
    try:
        message = json.loads(data.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ValueError("protocol message is not valid UTF-8 JSON") from exc
    if not isinstance(message, dict) or "auth" not in message:
        raise ValueError("protocol message is not an authenticated object")
    signature = message.pop("auth")
    if not isinstance(signature, str) or len(signature) != 64:
        raise ValueError("protocol authentication field is malformed")
    expected = hmac.new(auth_token, _canonical_json(message), hashlib.sha256).hexdigest()
    if not hmac.compare_digest(signature, expected):
        raise PermissionError("protocol authentication failed")
    return message


def encode_hello_packet(
    *, auth_token: bytes, robot_id: str, session_id: str,
    reconnect_epoch: int, hello_sequence: int = 0,
) -> bytes:
    uuid.UUID(session_id)
    return _encode_signed(
        {
            "version": PROTOCOL_VERSION,
            "type": HELLO_TYPE,
            "robot_id": robot_id,
            "session_id": session_id,
            "reconnect_epoch": reconnect_epoch,
            "hello_sequence": hello_sequence,
        },
        auth_token,
    )


def decode_hello_packet(data: bytes, *, auth_token: bytes, expected_robot_id: str) -> tuple[str, int, int]:
    message = _decode_signed(data, auth_token)
    if set(message) != {"version", "type", "robot_id", "session_id", "reconnect_epoch", "hello_sequence"}:
        raise ValueError("hello fields do not match protocol version 1")
    if message["version"] != PROTOCOL_VERSION or message["type"] != HELLO_TYPE:
        raise ValueError("unsupported hello message")
    if message["robot_id"] != expected_robot_id:
        raise ValueError("hello robot_id mismatch")
    session_id = str(message["session_id"])
    uuid.UUID(session_id)
    epoch = message["reconnect_epoch"]
    hello_sequence = message["hello_sequence"]
    if isinstance(epoch, bool) or not isinstance(epoch, int) or not 0 <= epoch < 2**63:
        raise ValueError("hello reconnect epoch is invalid")
    if isinstance(hello_sequence, bool) or not isinstance(hello_sequence, int) or not 0 <= hello_sequence < 2**63:
        raise ValueError("hello sequence is invalid")
    return session_id, epoch, hello_sequence


def encode_challenge_packet(
    *, auth_token: bytes, robot_id: str, publisher_session_id: str,
    reconnect_epoch: int, receiver_session_id: str, challenge: str,
    expires_after_ms: int, hello_sequence: int,
) -> bytes:
    return _encode_signed(
        {
            "version": PROTOCOL_VERSION,
            "type": CHALLENGE_TYPE,
            "robot_id": robot_id,
            "publisher_session_id": publisher_session_id,
            "reconnect_epoch": reconnect_epoch,
            "receiver_session_id": receiver_session_id,
            "challenge": challenge,
            "expires_after_ms": expires_after_ms,
            "hello_sequence": hello_sequence,
        },
        auth_token,
    )


def decode_challenge_packet(data: bytes, *, auth_token: bytes, expected_robot_id: str) -> dict[str, object]:
    message = _decode_signed(data, auth_token)
    required = {
        "version", "type", "robot_id", "publisher_session_id",
        "reconnect_epoch", "receiver_session_id", "challenge", "expires_after_ms",
        "hello_sequence",
    }
    if set(message) != required or message["version"] != PROTOCOL_VERSION or message["type"] != CHALLENGE_TYPE:
        raise ValueError("challenge fields do not match protocol version 1")
    if message["robot_id"] != expected_robot_id:
        raise ValueError("challenge robot_id mismatch")
    uuid.UUID(str(message["publisher_session_id"]))
    uuid.UUID(str(message["receiver_session_id"]))
    if (
        isinstance(message["reconnect_epoch"], bool)
        or not isinstance(message["reconnect_epoch"], int)
        or not 0 <= message["reconnect_epoch"] < 2**63
    ):
        raise ValueError("challenge reconnect epoch is invalid")
    if not isinstance(message["challenge"], str) or not message["challenge"]:
        raise ValueError("challenge nonce is invalid")
    if (
        isinstance(message["expires_after_ms"], bool)
        or not isinstance(message["expires_after_ms"], int)
        or not 250 <= message["expires_after_ms"] <= 5000
    ):
        raise ValueError("challenge expiry is invalid")
    if (
        isinstance(message["hello_sequence"], bool)
        or not isinstance(message["hello_sequence"], int)
        or not 0 <= message["hello_sequence"] < 2**63
    ):
        raise ValueError("challenge hello sequence is invalid")
    return message


class RemoteLeaderPoseSource:
    """UDP receiver that exposes only the newest authenticated leader pose."""

    is_remote = True

    def __init__(
        self,
        *,
        bind_ip: str,
        port: int,
        allowed_sender_ip: str,
        auth_token: bytes,
        expected_robot_id: str,
        freshness_timeout_s: float = 0.6,
        heartbeat_timeout_s: float = 1.5,
        challenge_ttl_s: float = 0.5,
        socket_factory: Callable[..., socket.socket] = socket.socket,
        clock_ns: Callable[[], int] = time.monotonic_ns,
        wall_clock_ns: Callable[[], int] = time.time_ns,
    ) -> None:
        self.bind_ip = validate_tailscale_ipv4(bind_ip)
        self.allowed_sender_ip = validate_tailscale_ipv4(allowed_sender_ip)
        if not 1 <= int(port) <= 65535:
            raise ValueError("remote leader port must be in [1, 65535]")
        if not all(
            math.isfinite(float(value))
            for value in (freshness_timeout_s, heartbeat_timeout_s, challenge_ttl_s)
        ):
            raise ValueError("remote timing thresholds must be finite")
        if not 0 < freshness_timeout_s <= 2.0:
            raise ValueError("remote freshness must be in (0, 2] seconds")
        if not freshness_timeout_s <= heartbeat_timeout_s <= 5.0:
            raise ValueError("remote heartbeat must be between freshness and 5 seconds")
        if not 0.25 <= challenge_ttl_s <= freshness_timeout_s:
            raise ValueError(
                "remote challenge TTL must be at least 0.25 seconds and no "
                "larger than pose freshness"
            )
        if len(auth_token) < MIN_AUTH_TOKEN_BYTES:
            raise ValueError("auth_token is too short")
        self.port = int(port)
        self.auth_token = bytes(auth_token)
        self.expected_robot_id = expected_robot_id
        self.freshness_timeout_s = float(freshness_timeout_s)
        self.heartbeat_timeout_s = float(heartbeat_timeout_s)
        self.challenge_ttl_s = float(challenge_ttl_s)
        self._socket_factory = socket_factory
        self._clock_ns = clock_ns
        self._wall_clock_ns = wall_clock_ns
        self._socket: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.RLock()
        self._latest: DecodedPosePacket | None = None
        self._arrival_ns: int | None = None
        self._active_key: tuple[str, int] | None = None
        self._retired_sessions: set[str] = set()
        self._generation = 0
        self._accepted_times: deque[int] = deque(maxlen=512)
        self._rejected = 0
        self._reordered = 0
        self._sequence_gaps = 0
        self._last_error: str | None = None
        self._last_rejection_error: str | None = None
        self._fault_generation = 0
        self._reported_fault_generation = 0
        self._kernel_timestamps = False
        self._timestamp_socket_option: int | None = None
        self.receiver_session_id = ""
        self._challenges: OrderedDict[
            str, tuple[tuple[str, int], int, int]
        ] = OrderedDict()
        self._hello_sequences: dict[tuple[str, int], int] = {}
        self._reset_protocol_state_locked()

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._socket is not None

    @property
    def generation(self) -> int:
        with self._lock:
            return self._generation

    def connect(self) -> None:
        with self._lock:
            if self._socket is not None:
                return
            self._reset_protocol_state_locked()
            sock = self._socket_factory(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                # Keep only a few bounded packets even before userspace gets
                # scheduled. Linux doubles this value internally.
                sock.setsockopt(
                    socket.SOL_SOCKET, socket.SO_RCVBUF, MAX_DATAGRAM_BYTES
                )
                if sys.platform.startswith("linux"):
                    timestamp_option = getattr(socket, "SO_TIMESTAMPNS", 35)
                    sock.setsockopt(socket.SOL_SOCKET, timestamp_option, 1)
                    self._timestamp_socket_option = timestamp_option
                    self._kernel_timestamps = True
                sock.settimeout(0.2)
                sock.bind((self.bind_ip, self.port))
            except BaseException:
                sock.close()
                raise
            self._socket = sock
            self._stop.clear()
            self._thread = threading.Thread(
                target=self._receive_loop, name="so101-remote-leader", daemon=True
            )
            self._thread.start()

    def _reset_protocol_state_locked(self) -> None:
        self.receiver_session_id = str(uuid.uuid4())
        self._latest = None
        self._arrival_ns = None
        self._active_key = None
        self._retired_sessions.clear()
        self._generation = 0
        self._accepted_times.clear()
        self._rejected = 0
        self._reordered = 0
        self._sequence_gaps = 0
        self._last_error = None
        self._last_rejection_error = None
        self._fault_generation = 0
        self._reported_fault_generation = 0
        self._challenges.clear()
        self._hello_sequences.clear()

    def _receive_loop(self) -> None:
        while not self._stop.is_set():
            with self._lock:
                sock = self._socket
            if sock is None:
                return
            try:
                batch = self._drain_batch(sock)
            except socket.timeout:
                continue
            except OSError as exc:
                if not self._stop.is_set():
                    with self._lock:
                        self._last_error = f"{type(exc).__name__}: {exc}"
                return
            except Exception as exc:
                with self._lock:
                    self._rejected += 1
                    self._last_error = f"{type(exc).__name__}: {exc}"
                    self._last_rejection_error = self._last_error
                    self._fault_generation += 1
                continue
            # Hold the state lock across the bounded batch so the motion loop
            # can observe only its final newest eligible state, never each
            # historical packet drained from the kernel.
            with self._lock:
                self._process_batch(batch, sock)

    def _process_batch(self, batch, sock: socket.socket) -> None:
        hellos = []
        poses = []
        for data, sender, arrival_ns in batch[:MAX_DRAIN_DATAGRAMS]:
            if sender[0] != self.allowed_sender_ip:
                self._record_rejection(
                    f"leader sender {sender[0]} is not allowed", fault=False
                )
                continue
            if not _has_valid_hmac(data, self.auth_token):
                self._record_rejection("unauthenticated remote datagram", fault=False)
                continue
            try:
                message_type = json.loads(data.decode("utf-8")).get("type")
            except Exception:
                self._record_rejection("authenticated malformed datagram", fault=True)
                continue
            item = (data, sender, arrival_ns)
            if message_type == HELLO_TYPE:
                hellos.append(item)
            elif message_type == MESSAGE_TYPE:
                poses.append(item)
            else:
                self._record_rejection(
                    "authenticated unsupported datagram type", fault=True
                )
        for data, sender, arrival_ns in hellos:
            self._accept_hello(data, sender, arrival_ns, sock)
        # Search newest-to-oldest and accept at most one eligible pose. Noise
        # or an expired trailing packet cannot discard the earlier newest
        # valid pose, and no motion history is exposed one packet at a time.
        for data, sender, arrival_ns in reversed(poses):
            if self._accept_datagram(data, sender[0], arrival_ns):
                break

    def _receive_one(
        self, sock: socket.socket, *, flags: int = 0
    ) -> tuple[bytes, tuple[str, int], int]:
        if hasattr(sock, "recvmsg"):
            data, ancillary, _message_flags, address = sock.recvmsg(
                MAX_DATAGRAM_BYTES + 1, 64, flags
            )
            arrival_ns = self._arrival_from_ancillary(ancillary)
            return data, (address[0], int(address[1])), arrival_ns
        if flags:
            raise BlockingIOError()
        data, address = sock.recvfrom(MAX_DATAGRAM_BYTES + 1)
        return data, (address[0], int(address[1])), self._clock_ns()

    def _arrival_from_ancillary(self, ancillary) -> int:
        if self._kernel_timestamps:
            option = self._timestamp_socket_option
            size = struct.calcsize("@ll")
            for level, kind, value in ancillary:
                if level == socket.SOL_SOCKET and kind == option and len(value) >= size:
                    seconds, nanoseconds = struct.unpack("@ll", value[:size])
                    kernel_wall_ns = seconds * 1_000_000_000 + nanoseconds
                    # Translate the local kernel realtime timestamp into the
                    # receiver's monotonic domain at dequeue. No sender clock
                    # participates in this calculation.
                    now_ns = self._clock_ns()
                    translated = kernel_wall_ns + (now_ns - self._wall_clock_ns())
                    return min(now_ns, max(0, translated))
            raise RuntimeError("Linux UDP packet lacked the required kernel receive timestamp")
        return self._clock_ns()

    def _drain_batch(
        self, sock: socket.socket
    ) -> list[tuple[bytes, tuple[str, int], int]]:
        """Read one bounded wakeup batch; never drain an infinite ingress stream."""

        batch = [self._receive_one(sock)]
        dontwait = getattr(socket, "MSG_DONTWAIT", 0)
        if not dontwait:
            return batch
        while len(batch) < MAX_DRAIN_DATAGRAMS:
            try:
                batch.append(self._receive_one(sock, flags=dontwait))
            except (BlockingIOError, socket.timeout):
                break
        return batch

    def _accept_hello(
        self,
        data: bytes,
        sender: tuple[str, int],
        arrival_ns: int,
        sock: socket.socket,
    ) -> bool:
        try:
            if sender[0] != self.allowed_sender_ip:
                raise PermissionError(f"leader sender {sender[0]} is not allowed")
            if not _has_valid_hmac(data, self.auth_token):
                self._record_rejection("unauthenticated leader hello", fault=False)
                return False
            session_id, epoch, hello_sequence = decode_hello_packet(
                data,
                auth_token=self.auth_token,
                expected_robot_id=self.expected_robot_id,
            )
            challenge = secrets.token_urlsafe(24)
            expires_after_ms = int(round(self.challenge_ttl_s * 1000.0))
            with self._lock:
                publisher_key = (session_id, epoch)
                if session_id in self._retired_sessions:
                    self._record_rejection(
                        "hello belongs to a retired publisher session", fault=False
                    )
                    return False
                previous_hello = self._hello_sequences.get(publisher_key, -1)
                if hello_sequence <= previous_hello:
                    self._record_rejection("hello was replayed or reordered", fault=False)
                    return False
                if self._active_key is not None and publisher_key != self._active_key:
                    active_session, active_epoch = self._active_key
                    if session_id == active_session and epoch <= active_epoch:
                        self._record_rejection(
                            "hello reconnect epoch did not advance", fault=False
                        )
                        return False
                    active_fresh = (
                        self._arrival_ns is not None
                        and self._clock_ns() - self._arrival_ns
                        <= int(self.freshness_timeout_s * 1e9)
                    )
                    if session_id != active_session and active_fresh:
                        self._record_rejection(
                            "new publisher session deferred while active state is fresh",
                            fault=False,
                        )
                        return False
                self._hello_sequences[publisher_key] = hello_sequence
                issued_ns = self._clock_ns()
                expiry_ns = issued_ns + int(self.challenge_ttl_s * 1e9)
                for nonce, (_key, _issued, expiry) in tuple(self._challenges.items()):
                    if issued_ns > expiry:
                        self._challenges.pop(nonce, None)
                self._challenges[challenge] = (publisher_key, issued_ns, expiry_ns)
                while len(self._challenges) > 4:
                    self._challenges.popitem(last=False)
            response = encode_challenge_packet(
                auth_token=self.auth_token,
                robot_id=self.expected_robot_id,
                publisher_session_id=session_id,
                reconnect_epoch=epoch,
                receiver_session_id=self.receiver_session_id,
                challenge=challenge,
                expires_after_ms=expires_after_ms,
                hello_sequence=hello_sequence,
            )
            sock.sendto(response, sender)
            return True
        except Exception as exc:
            self._record_rejection(
                f"{type(exc).__name__}: {exc}",
                fault=sender[0] == self.allowed_sender_ip and _has_valid_hmac(data, self.auth_token),
            )
            return False

    def _accept_datagram(self, data: bytes, sender_ip: str, arrival_ns: int) -> bool:
        """Validate and atomically replace the current state; never enqueue it."""

        try:
            if sender_ip != self.allowed_sender_ip:
                self._record_rejection(
                    f"leader sender {sender_ip} is not allowed", fault=False
                )
                return False
            if not _has_valid_hmac(data, self.auth_token):
                self._record_rejection("unauthenticated leader datagram", fault=False)
                return False
            packet = decode_pose_packet(
                data,
                auth_token=self.auth_token,
                expected_robot_id=self.expected_robot_id,
            )
            with self._lock:
                key = (packet.session_id, packet.reconnect_epoch)
                if packet.receiver_session_id != self.receiver_session_id:
                    self._record_rejection(
                        "packet targets a previous receiver session", fault=False
                    )
                    return False
                challenge_record = self._challenges.get(packet.receiver_challenge)
                if challenge_record is None:
                    self._record_rejection(
                        "packet does not echo a current receiver challenge", fault=False
                    )
                    return False
                challenged_key, issued_ns, expiry_ns = challenge_record
                now_ns = self._clock_ns()
                if now_ns > expiry_ns or now_ns - issued_ns > int(
                    self.freshness_timeout_s * 1e9
                ):
                    self._challenges.pop(packet.receiver_challenge, None)
                    self._record_rejection(
                        "receiver challenge expired or exceeded pose freshness",
                        fault=False,
                    )
                    return False
                if key != challenged_key:
                    self._record_rejection(
                        "packet publisher session does not match the challenge",
                        fault=False,
                    )
                    return False
                if packet.session_id in self._retired_sessions:
                    self._record_rejection(
                        "packet belongs to a retired leader session", fault=False
                    )
                    return False
                if self._active_key == key:
                    if self._latest is not None and packet.sequence <= self._latest.sequence:
                        self._reordered += 1
                        self._record_rejection(
                            "replayed or reordered leader packet", fault=False
                        )
                        return False
                    if self._latest is not None and packet.sequence > self._latest.sequence + 1:
                        self._sequence_gaps += packet.sequence - self._latest.sequence - 1
                elif self._active_key is not None:
                    old_session, old_epoch = self._active_key
                    if packet.session_id == old_session:
                        if packet.reconnect_epoch <= old_epoch:
                            raise ValueError("leader reconnect epoch did not advance")
                    else:
                        self._retired_sessions.add(old_session)
                    self._generation += 1
                else:
                    self._generation = 1
                self._active_key = key
                self._latest = packet
                bounded_arrival_ns = min(self._clock_ns(), max(0, int(arrival_ns)))
                self._arrival_ns = bounded_arrival_ns
                self._accepted_times.append(bounded_arrival_ns)
                self._last_error = None
            return True
        except Exception as exc:
            self._record_rejection(f"{type(exc).__name__}: {exc}", fault=True)
            return False

    def _record_rejection(self, message: str, *, fault: bool) -> None:
        with self._lock:
            self._rejected += 1
            if not fault:
                return
            self._last_error = message
            self._last_rejection_error = message
            self._fault_generation += 1

    def read_pose(self) -> dict[str, float]:
        with self._lock:
            packet, arrival_ns, error = self._latest, self._arrival_ns, self._last_error
            if self._fault_generation > self._reported_fault_generation:
                self._reported_fault_generation = self._fault_generation
                rejection = self._last_rejection_error or "invalid remote leader data"
            else:
                rejection = None
        if rejection is not None:
            raise RuntimeError(f"remote leader datagram was rejected: {rejection}")
        if error is not None:
            raise RuntimeError(f"latest remote leader datagram was rejected: {error}")
        if packet is None or arrival_ns is None:
            raise RuntimeError(error or "no authenticated remote leader sample has arrived")
        # Never compare the sender's clock with this host. Arrival age is local.
        age_s = max(0.0, (self._clock_ns() - arrival_ns) / 1e9)
        if age_s > self.freshness_timeout_s:
            state = "disconnected" if age_s > self.heartbeat_timeout_s else "stale"
            raise RuntimeError(f"remote leader is {state} ({age_s * 1000.0:.0f} ms since receiver arrival)")
        return dict(packet.pose)

    def polling_stats(self) -> dict[str, float | int | str | None]:
        with self._lock:
            times = tuple(self._accepted_times)
            arrival = self._arrival_ns
            rejected = self._rejected
            reordered = self._reordered
            sequence_gaps = self._sequence_gaps
            error = self._last_error
            generation = self._generation
            packet = self._latest
            fault_generation = self._fault_generation
        hz = 0.0
        if len(times) >= 2 and times[-1] > times[0]:
            hz = (len(times) - 1) * 1e9 / (times[-1] - times[0])
        return {
            "target_hz": None,
            "actual_hz": hz,
            "sample_age_ms": None
            if arrival is None
            else max(0.0, (self._clock_ns() - arrival) / 1e6),
            "samples": len(times),
            "rejected": rejected,
            "reordered": reordered,
            "sequence_gaps": sequence_gaps,
            "generation": generation,
            "session_id": None if packet is None else packet.session_id,
            "reconnect_epoch": None if packet is None else packet.reconnect_epoch,
            "latest_sequence": None if packet is None else packet.sequence,
            "error": error,
            "fault_generation": fault_generation,
            "transport": "udp-hmac-v1",
            "receiver_session_id": self.receiver_session_id,
            "challenge_active": any(
                self._clock_ns() <= expiry
                for _key, _issued, expiry in self._challenges.values()
            ),
        }

    def close(self) -> None:
        self._stop.set()
        with self._lock:
            sock, self._socket = self._socket, None
        if sock is not None:
            sock.close()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)
        self._thread = None


class RemoteLeaderPublisher:
    """Publish sampled poses as replaceable UDP state datagrams."""

    def __init__(
        self, *, destination_ip: str, port: int, auth_token: bytes,
        robot_id: str, source_ip: str | None = None, reconnect_epoch: int = 0,
        socket_factory: Callable[..., socket.socket] = socket.socket,
        clock_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        self.destination_ip = validate_tailscale_ipv4(destination_ip)
        if source_ip is None:
            raise ValueError("source_ip is required for the Mac Tailscale publisher")
        self.source_ip = validate_tailscale_ipv4(source_ip)
        self.port = int(port)
        if not 1 <= self.port <= 65535:
            raise ValueError("remote leader port must be in [1, 65535]")
        self.auth_token = bytes(auth_token)
        if len(self.auth_token) < MIN_AUTH_TOKEN_BYTES:
            raise ValueError("auth_token is too short")
        self.robot_id = robot_id
        self.session_id = str(uuid.uuid4())
        self.reconnect_epoch = int(reconnect_epoch)
        if not 0 <= self.reconnect_epoch < 2**63:
            raise ValueError("reconnect_epoch must be a non-negative 63-bit integer")
        self.sequence = 0
        self._receiver_session_id: str | None = None
        self._challenge: str | None = None
        self._challenge_refresh_ns = 0
        self._next_hello_ns = 0
        self._hello_sequence = 0
        self._pending_hello_sequence: int | None = None
        self._outstanding_hellos: OrderedDict[int, int] = OrderedDict()
        self._network_retry_after_ns = 0
        self._network_backoff_s = 0.05
        self._clock_ns = clock_ns
        self.socket = socket_factory(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setblocking(False)
        self.socket.bind((self.source_ip, 0))

    def publish(self, pose: Mapping[str, float]) -> int:
        self._poll_challenges()
        now_ns = self._clock_ns()
        if now_ns < self._network_retry_after_ns:
            return 0
        if self._challenge is None or now_ns >= self._challenge_refresh_ns:
            self._receiver_session_id = None
            self._challenge = None
            if now_ns < self._next_hello_ns:
                return 0
            hello = encode_hello_packet(
                auth_token=self.auth_token,
                robot_id=self.robot_id,
                session_id=self.session_id,
                reconnect_epoch=self.reconnect_epoch,
                hello_sequence=self._hello_sequence,
            )
            self._pending_hello_sequence = self._hello_sequence
            self._outstanding_hellos[self._hello_sequence] = now_ns
            while len(self._outstanding_hellos) > 8:
                self._outstanding_hellos.popitem(last=False)
            self._hello_sequence += 1
            self._next_hello_ns = now_ns + int(0.1e9)
            return self._send_datagram(hello)
        packet = encode_pose_packet(
            pose,
            auth_token=self.auth_token,
            robot_id=self.robot_id,
            session_id=self.session_id,
            reconnect_epoch=self.reconnect_epoch,
            sequence=self.sequence,
            receiver_session_id=self._receiver_session_id,
            receiver_challenge=self._challenge,
        )
        sent = self._send_datagram(packet)
        self.sequence += 1
        return sent

    def _send_datagram(self, data: bytes) -> int:
        try:
            sent = self.socket.sendto(data, (self.destination_ip, self.port))
            self._network_backoff_s = 0.05
            return sent
        except (BlockingIOError, OSError):
            self._receiver_session_id = None
            self._challenge = None
            self._pending_hello_sequence = None
            self._outstanding_hellos.clear()
            now_ns = self._clock_ns()
            self._network_retry_after_ns = now_ns + int(self._network_backoff_s * 1e9)
            self._network_backoff_s = min(1.0, self._network_backoff_s * 2.0)
            return 0

    def _poll_challenges(self) -> None:
        newest = None
        for _ in range(MAX_DRAIN_DATAGRAMS):
            try:
                data, address = self.socket.recvfrom(MAX_DATAGRAM_BYTES + 1)
            except BlockingIOError:
                break
            except OSError:
                self._receiver_session_id = None
                self._challenge = None
                self._pending_hello_sequence = None
                self._outstanding_hellos.clear()
                now_ns = self._clock_ns()
                self._network_retry_after_ns = now_ns + int(
                    self._network_backoff_s * 1e9
                )
                self._network_backoff_s = min(1.0, self._network_backoff_s * 2.0)
                return
            if address[0] != self.destination_ip or int(address[1]) != self.port:
                continue
            try:
                message = decode_challenge_packet(
                    data, auth_token=self.auth_token, expected_robot_id=self.robot_id
                )
            except (ValueError, PermissionError):
                continue
            if (
                message["publisher_session_id"] == self.session_id
                and message["reconnect_epoch"] == self.reconnect_epoch
                and message["hello_sequence"] in self._outstanding_hellos
                and self._clock_ns()
                - self._outstanding_hellos[message["hello_sequence"]]
                <= int(1e9)
            ):
                newest = message
        if newest is None:
            return
        message = newest
        ttl_ms = message["expires_after_ms"]
        if isinstance(ttl_ms, bool) or not isinstance(ttl_ms, int) or not 250 <= ttl_ms <= 5000:
            raise ValueError("receiver challenge expiry is invalid")
        self._receiver_session_id = str(message["receiver_session_id"])
        self._challenge = str(message["challenge"])
        self._pending_hello_sequence = None
        self._outstanding_hellos.clear()
        # The TTL began at receiver issuance, before network delivery. Refresh
        # very conservatively from receipt so delay cannot create a long period
        # where the publisher assumes an already-expired challenge is live.
        refresh_delay_ns = min(int(ttl_ms * 0.2e6), int(0.1e9))
        self._challenge_refresh_ns = self._clock_ns() + refresh_delay_ns

    def close(self) -> None:
        self.socket.close()
