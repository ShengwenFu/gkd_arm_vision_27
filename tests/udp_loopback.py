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
DEFAULT_IMAGE = ROOT / "mujoco_scene/preview/assembly/head_camera_rgb.png"
PACKET = struct.Struct("<8f")
LOCAL = "127.0.0.1"


def verify(build, image):
    config = ROOT / "configs/gkdheavy.yaml"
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
        # Test the packaged single-file layout without using any configured hardware endpoints.
        isolated = Path(tmp) / config.name
        ports = {
            "local_ip": LOCAL,
            "local_port": vision[1],
            "peer_ip": LOCAL,
            "peer_port": peer.getsockname()[1],
            "feedback_port": peer.getsockname()[1],
        }
        lines = config.read_text(encoding="utf-8").splitlines()
        for i, line in enumerate(lines):
            key = line.partition(":")[0].rstrip()
            if key in ports:
                lines[i] = f"{key}: {ports[key]}"
        isolated.write_text("\n".join(lines) + "\n", encoding="utf-8")
        process = subprocess.Popen([build / "heavy_udp", isolated, "--image", image])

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
