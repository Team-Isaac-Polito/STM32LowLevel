# NOTE: vibecoded stuff

#!/usr/bin/env python3
import sys
import threading
from pathlib import Path

import serial

BAUDRATE = 115200
CHUNK_SIZE = 2048


def receive_debug(serial_port, stop_event):
    while not stop_event.is_set():
        try:
            line = serial_port.readline()
            if line:
                print(line.decode("utf-8", errors="replace").rstrip(), flush=True)
        except serial.SerialException as exc:
            if not stop_event.is_set():
                print(f"[serial RX] {exc}", file=sys.stderr, flush=True)
            break


def send_firmware(filepath, port):
    stop_event = threading.Event()

    with serial.Serial(
        port,
        baudrate=BAUDRATE,
        timeout=0.2,
        write_timeout=5,
    ) as serial_port:
        receiver = threading.Thread(
            target=receive_debug,
            args=(serial_port, stop_event),
            daemon=True,
        )
        receiver.start()

        sent = 0
        try:
            print(f"Sending {filepath} to {port} in {CHUNK_SIZE}-byte chunks...", flush=True)

            with Path(filepath).open("rb") as firmware:
                while chunk := firmware.read(CHUNK_SIZE):
                    serial_port.write(chunk)
                    sent += len(chunk)

            serial_port.flush()
            print(f"EOF reached. Sent {sent} bytes. Listening for debug output (Ctrl+C to quit).", flush=True)
            
            # HACK: should clean-up everything before exiting. Thanks Windows for doing everything for me
            exit(0)
            while receiver.is_alive():
                receiver.join(timeout=0.2)
        except KeyboardInterrupt:
            pass
        finally:
            stop_event.set()
            receiver.join(timeout=1)


if __name__ == "__main__":
    if len(sys.argv) !=3:
        print(f"Usage: {Path(sys.argv[0]).name} <firmware.bin> [serial-port]", file=sys.stderr)
        raise SystemExit(1)
    try:
        send_firmware(sys.argv[1], sys.argv[2])
    except (OSError, serial.SerialException) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        raise SystemExit(1)
