"""Interactive B1 console. Store timestamped evidence outside the checkout."""
import argparse
import json
import threading
import time
from pathlib import Path


def main():
    import serial
    parser = argparse.ArgumentParser()
    parser.add_argument("port")
    parser.add_argument("log", type=Path)
    args = parser.parse_args()
    if Path(__file__).resolve().parents[2] in args.log.resolve().parents:
        parser.error("Choose a log outside the repository")
    with args.log.open("x", encoding="utf8", buffering=1) as out, serial.Serial(
        args.port, 115200, timeout=0.5, write_timeout=0.5
    ) as port:
        lock = threading.Lock()
        done = threading.Event()
        ready = threading.Event()

        def log(kind, data):
            with lock:
                print(json.dumps([time.monotonic_ns(), kind, data]), file=out)

        def receive():
            while not done.is_set():
                data = port.read_until(b"\n", 256)
                if data:
                    row = data.decode("ascii", errors="replace").rstrip("\r\n")
                    log("rx" if data.endswith(b"\n") else "partial", row)
                    print(row, flush=True)
                    if row.startswith("B1,") and data.endswith(b"\n"):
                        ready.set()

        log("start", [time.time_ns(), args.port])
        reader = threading.Thread(target=receive, daemon=True)
        reader.start()
        try:
            for _ in range(8):
                if ready.wait(0.6):
                    break
                port.write(b"RAW\n")
            if not ready.wait(0.6):
                raise RuntimeError("No B1 heartbeat. Check port and reset the bench.")
            print("ENC, IMU, TOF, STATUS, STOP, RESET, #note or QUIT. Use #start and #end to mark a trial.")
            while reader.is_alive():
                cmd = input().strip()
                if cmd == "QUIT":
                    break
                if cmd.startswith("#"):
                    log("note", cmd[1:])
                elif cmd:
                    log("tx", cmd)
                    port.write((cmd+"\n").encode("ascii"))
        except (KeyboardInterrupt, EOFError):
            pass
        finally:
            done.set()
            reader.join(1)
            port.write(b"STOP\n")


if __name__ == "__main__":
    main()
