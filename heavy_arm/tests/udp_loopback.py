"""Mock the electrical controller with Python's struct/socket and check the C++ follower."""

import argparse
import math
from pathlib import Path
import socket
import struct
import subprocess
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_IMAGE = ROOT.parent / "mujoco_scene/preview/assembly/head_camera_rgb.png"
PACKET = struct.Struct("<8f")
LOCAL = "127.0.0.1"


def verify(build, image):
    config = ROOT / "configs/heavy.yaml"
    csv = subprocess.check_output([build / "heavy", config, image], text=True, timeout=5)
    expected = tuple(map(float, csv.splitlines()[1].split(",")[-8:]))
    actual = PACKET.pack(0.1, -0.2, 0.3, -0.4, -0.1, 0.2, -0.3, 0.4)
    with tempfile.TemporaryDirectory() as tmp, socket.socket(
        socket.AF_INET, socket.SOCK_DGRAM
    ) as peer:
        peer.bind((LOCAL, 0))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserved:
            reserved.bind((LOCAL, 0))
            vision = reserved.getsockname()
        udp = Path(tmp) / "udp.yaml"
        udp.write_text(
            f"local_ip: {LOCAL}\nlocal_port: {vision[1]}\n"
            f"peer_ip: {LOCAL}\npeer_port: {peer.getsockname()[1]}\n"
        )
        process = subprocess.Popen([build / "heavy_udp", config, udp, "--image", image])

        def exchange():
            # Feedback runs faster than the 20 Hz servo. No one-to-one reply is assumed.
            deadline = time.monotonic() + 4
            peer.settimeout(0.01)
            while time.monotonic() < deadline and process.poll() is None:
                peer.sendto(actual, vision)
                try:
                    data, endpoint = peer.recvfrom(1024)
                except socket.timeout:
                    continue
                target = PACKET.unpack(data)
                if endpoint != vision or not all(
                    math.isclose(a, b, abs_tol=5e-7) for a, b in zip(target, expected)
                ):
                    raise AssertionError((endpoint, target, expected))
                print(f"{len(data)} bytes, target (rad):", *(f"{q:.7f}" for q in target))
                return
            raise RuntimeError(f"No target from heavy_udp, exit code {process.poll()}")

        def expect_silence():
            peer.settimeout(0.2)
            try:
                data, _ = peer.recvfrom(1024)
            except socket.timeout:
                return
            raise AssertionError(f"Unexpected target {data.hex()}")

        try:
            exchange()
            # Drain in-flight responses and wait for a full interval without fresh feedback.
            time.sleep(0.2)
            peer.setblocking(False)
            for _ in range(32):
                try:
                    peer.recvfrom(1024)
                except BlockingIOError:
                    break
            expect_silence()
            peer.sendto(actual, vision)
            expect_silence()  # The first frame after the interruption is confirmation only.
            exchange()
        finally:
            if process.poll() is None:
                process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            if process.returncode:
                raise RuntimeError(f"heavy_udp exited with {process.returncode}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, default=ROOT / "build")
    parser.add_argument("--image", type=Path, default=DEFAULT_IMAGE)
    args = parser.parse_args()
    verify(args.build.resolve(), args.image.resolve())
