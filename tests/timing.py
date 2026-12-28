"""Integration checks for Javelin's command line and binary FIFO protocol."""

import os
import re
import select
import signal
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

# Resolve the executable before switching the child to an isolated directory.
binary = Path(sys.argv[1]).resolve()


# Use private FIFO paths and a temporary HOME so test runs cannot overwrite user
# logs.
def start(directory, mode, seconds):
    return subprocess.Popen(
        [
            binary,
            "--mode",
            mode,
            "--duration",
            str(seconds),
            "--imu",
            "imu",
            "--actuator",
            "actuator",
        ],
        cwd=directory,
        env=dict(os.environ, HOME=str(directory)),
        stdout=subprocess.PIPE,
        text=True,
    )


# Bound the wait and check the reported step count independently of the binary
# log.
def finish(process, steps):
    output, _ = process.communicate(timeout=5)
    print(output)
    assert process.returncode == 0
    assert f"Steps {steps}," in output
    return output


# Fail promptly on a missing sample and decode the native 32-byte IMU packet.
def read_imu(fd):
    assert select.select([fd], [], [], 2)[0], "No IMU response"
    return struct.unpack("=8f", fd.read(32))


# Walk variable-length records in order to detect missing or misaligned
# snapshots.
def check_log(data, ticks):
    offset = 0
    for tick in range(ticks):
        names = set()
        # All 25 fields of a model snapshot must share the same simulated
        # microsecond timestamp.
        for _ in range(25):
            timestamp, length = struct.unpack_from("=QB", data, offset)
            assert timestamp == 1000 * tick
            # Skip the nine-byte header, then the name and eight-byte
            # measurement.
            offset += 9
            names.add(data[offset : offset + length])
            offset += length + 8
        # A repeated name would hide a missing field even with the right record
        # count.
        assert len(names) == 25
    # Reject extra ticks and trailing partial records.
    assert offset == len(data)


# Use the unpaced run as a reference for the same physics under delayed
# scheduling.
def test_pacing(directory):
    log = directory / "log.bin"
    with start(directory, "free", 0.3) as process:
        finish(process, 300)
    reference = log.read_bytes()
    check_log(reference, 300)
    # Force the paced run to recover from a delay longer than one catch-up
    # batch.
    with start(directory, "realtime", 0.3) as process:
        try:
            # Wait for the first batch before suspending the simulator.
            deadline = time.monotonic() + 2
            # Ignore both the previous file and the empty file immediately after
            # truncation.
            while log.stat().st_size in (0, len(reference)):
                assert time.monotonic() < deadline
                time.sleep(0.002)
            # Stop the entire process so multiple timer expirations accumulate
            # before dispatch.
            process.send_signal(signal.SIGSTOP)
            time.sleep(0.04)
            process.send_signal(signal.SIGCONT)
            # Verify both recovery of every tick and detection of the delay.
            stats = finish(process, 300)
            assert int(re.search(r"missed deadlines (\d+)", stats)[1]) > 0
        # Clean up the child even if an assertion fails while it is suspended.
        finally:
            if process.poll() is None:
                process.kill()
    # Identical bytes verify that wall time never enters the model timestamps.
    assert log.read_bytes() == reference


# Exercise three IMU intervals with two replies from a simulated controller.
def test_lockstep(directory):
    with start(directory, "lockstep", 0.015) as process:
        try:
            # Open both FIFO ends locally to avoid blocking on startup ordering.
            # Unbuffered I/O makes each partial write visible immediately.
            with (
                open(directory / "imu", "r+b", buffering=0) as imu,
                open(directory / "actuator", "r+b", buffering=0) as actuator,
            ):
                # The first five ticks run with a zero wrench before the
                # controller responds.
                first = read_imu(imu)
                assert abs(first[0] - 0.005) < 1e-8
                # Split a command inside a float. Neither fragment alone is a
                # valid wrench.
                packet = struct.pack("=6f", 0, 0, 2, 0, 0, 0)
                actuator.write(packet[:7])
                assert not select.select([imu], [], [], 0.03)[0]
                # Completing the packet releases five more ticks with the new Z
                # force.
                actuator.write(packet[7:])
                second = read_imu(imu)
                assert abs(second[0] - 0.010) < 1e-8 and second[3] == 2
                # A complete zero wrench must count as a reply and clear the
                # held force.
                actuator.write(bytes(24))
                last = read_imu(imu)
                assert abs(last[0] - 0.015) < 1e-8 and last[3] == 0
            # The final sample reaches the stop tick without a third controller
            # reply.
            finish(process, 15)
        # Avoid leaving a child waiting for input after a failed protocol
        # assertion.
        finally:
            if process.poll() is None:
                process.kill()
    # Check that controller waits added no simulation ticks or telemetry
    # records.
    check_log((directory / "log.bin").read_bytes(), 15)


# Share one isolated directory so lockstep can reuse the FIFOs from the pacing
# test.
with tempfile.TemporaryDirectory() as tmp:
    test_pacing(Path(tmp))
    test_lockstep(Path(tmp))
