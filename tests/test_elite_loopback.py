"""Opt-in native libpyelite test with a local, output-only RTSI simulator."""

import os
import socket
import struct
import subprocess
import sys
import time
import unittest
from concurrent.futures import ThreadPoolExecutor


def simulate(listener):
    with listener.accept()[0] as client:
        client.settimeout(5)

        def send(tag, data):
            client.sendall(struct.pack(">Hc", len(data) + 3, tag) + data)

        with client.makefile("rb") as stream:
            for tag, response in (
                (b"V", b"\x01"),
                (b"v", struct.pack(">4I", 2, 15, 0, 1)),
                (
                    b"O",
                    b"\x01DOUBLE,VECTOR6D,VECTOR6D,VECTOR6D,VECTOR6D,INT32,UINT32,VECTOR6D",
                ),
                (b"S", b"\x01"),
            ):
                size, request = struct.unpack(">Hc", stream.read(3))
                if tag != request:
                    raise AssertionError(f"unexpected RTSI request {request}")
                data = stream.read(size - 3)
                if tag == b"O" and data[8:] != (
                    b"timestamp,actual_TCP_pose,actual_joint_positions,actual_joint_speeds,"
                    b"actual_joint_torques,robot_mode,safety_status,actual_TCP_force"
                ):
                    raise AssertionError("wrong feedback subscription")
                send(tag, response)

            for i in range(500):
                time.sleep(0.004)
                try:
                    send(
                        b"U",
                        struct.pack(
                            ">Bd6d", 1, 1 + i / 250, 0.5, -0.25, 0.125, 0.1, 0.2, -0.3
                        )
                        + bytes(3 * 48 + 8 + 48),
                    )
                except (BrokenPipeError, ConnectionResetError):
                    break


@unittest.skipUnless(
    os.environ.get("TEST_ELITE_RTSI") == "1",
    "requires native libpyelite and loopback port 30004",
)
class NativeEliteTest(unittest.TestCase):
    def test_pose_command(self):
        with socket.socket() as listener, ThreadPoolExecutor(max_workers=1) as executor:
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind(("127.0.0.1", 30004))
            listener.listen(1)
            listener.settimeout(8)
            worker = executor.submit(simulate, listener)
            result = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "handeye",
                    "pose",
                    "--robot",
                    "elite-cs66",
                    "--address",
                    "127.0.0.1",
                ],
                capture_output=True,
                text=True,
                timeout=12,
            )
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn("[500.0, -250.0, 125.0, 0.1, 0.2, -0.3]", result.stdout)
            worker.result(timeout=3)
