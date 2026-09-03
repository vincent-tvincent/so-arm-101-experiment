"""Mac-side SO-101 leader sampler and authenticated latest-state publisher."""

from __future__ import annotations

import argparse
import time
from pathlib import Path

from .leader_control import LeaderArmReader, make_official_leader_factory
from .remote_leader import RemoteLeaderPublisher, load_auth_token


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Publish Mac SO-101 leader pose to Linux")
    parser.add_argument("--leader-port", required=True)
    parser.add_argument("--leader-id", default="waveshare_leader")
    parser.add_argument("--leader-calibration-dir", type=Path, required=True)
    parser.add_argument("--destination-ip", required=True, help="Linux Tailscale IPv4")
    parser.add_argument("--destination-port", type=int, default=9876)
    parser.add_argument("--source-ip", required=True, help="Mac Tailscale IPv4 source bind")
    parser.add_argument("--auth-token-file", type=Path, required=True)
    parser.add_argument("--poll-rate", type=float, default=260.0)
    parser.add_argument("--publish-rate", type=float, default=120.0)
    parser.add_argument("--reconnect-epoch", type=int, default=0)
    return parser


def main() -> int:
    args = _parser().parse_args()
    if not 1.0 <= args.publish_rate <= args.poll_rate:
        raise ValueError("publish-rate must be between 1 Hz and poll-rate")
    # Validate the actual local Tailscale interface before constructing or
    # opening the leader serial reader.
    from .physical_server import _validate_local_tailscale_bind

    _validate_local_tailscale_bind(args.source_ip)
    reader = LeaderArmReader(
        make_official_leader_factory(
            port=args.leader_port,
            robot_id=args.leader_id,
            calibration_dir=args.leader_calibration_dir.resolve(),
        ),
        poll_rate_hz=args.poll_rate,
    )
    publisher = RemoteLeaderPublisher(
        destination_ip=args.destination_ip,
        port=args.destination_port,
        source_ip=args.source_ip,
        auth_token=load_auth_token(args.auth_token_file),
        robot_id=args.leader_id,
        reconnect_epoch=args.reconnect_epoch,
    )
    try:
        reader.connect()
        print(
            f"Publishing latest {args.leader_id} state to "
            f"{args.destination_ip}:{args.destination_port}; session={publisher.session_id}",
            flush=True,
        )
        period = 1.0 / args.publish_rate
        while True:
            started = time.monotonic()
            publisher.publish(reader.read_pose())
            remaining = period - (time.monotonic() - started)
            if remaining > 0:
                time.sleep(remaining)
    except KeyboardInterrupt:
        return 0
    finally:
        publisher.close()
        reader.close()


if __name__ == "__main__":
    raise SystemExit(main())
