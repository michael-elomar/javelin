#!/usr/bin/env python3
"""Send one body-frame wrench to the running Javelin simulation."""

import os
import stat
import struct


def send_wrench(path="/tmp/actuator0"):
    # Fx, Fy, Fz, Tx, Ty, Tz in native byte order.
    packet = struct.pack("=6f", 0, 0, 1, 0, 0, 0)
    fd = os.open(path, os.O_WRONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
    try:
        if not stat.S_ISFIFO(os.fstat(fd).st_mode):
            raise OSError(f"{path} is not a FIFO")
        os.write(fd, packet)
    finally:
        os.close(fd)


if __name__ == "__main__":
    try:
        while True:
            send_wrench()
    except OSError as error:
        raise SystemExit(
            f"Could not send wrench. Check that Javelin is running. {error}"
        )
