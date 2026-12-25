"""Pi side of the rover link: live sensor readings in, motor commands out, over USB serial.

    python pi_link.py PORT                    watch the readings
    python pi_link.py PORT --drive 20 20 2    left 20 %, right 20 %, for 2 s (wheels off the ground first)

From Python:
    with RoverLink("/dev/serial/by-id/...") as rover:
        rover.enable()
        while driving:
            rover.drive(30, 30)      # percent, - is backward; repeat at least every 0.2 s
            data = rover.latest()    # counts, rpm, mm, imu, pwm, fault ...

The rover stops by itself 0.4 s after the last drive() call, so a crashed program cannot leave it running.
"""
import argparse
import json
import random
import threading
import time


class RoverError(RuntimeError):
    pass


class RoverLink:
    def __init__(self, port):
        import serial
        self.serial = serial.Serial()
        self.serial.port, self.serial.baudrate = port, 115200
        self.serial.timeout, self.serial.write_timeout = 0.05, 0.2
        self.serial.dtr = self.serial.rts = False
        self.serial.open()
        self.client = self.seq = 0
        self.data, self.at = None, 0.0
        self.new = threading.Condition()
        self.running = True
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def _read(self):
        buffer = b""
        while self.running:
            try:
                buffer += self.serial.read(self.serial.in_waiting or 1)
            except Exception:  # unplugged: latest() reports it as stale
                return
            *lines, buffer = buffer.split(b"\n")
            buffer = buffer[-2000:]
            for line in lines:
                try:
                    row = json.loads(line)
                    if row["v"] != 1:
                        continue
                except (ValueError, KeyError, TypeError):
                    continue  # boot text or a damaged line
                with self.new:
                    self.data, self.at = row, time.monotonic()
                    self.new.notify_all()

    def _send(self, *words):
        self.serial.write((" ".join(map(str, words)) + "\n").encode("ascii"))

    def latest(self):
        """Newest readings. mm or imu is None when that sensor has no valid value."""
        with self.new:
            if self.data is None or time.monotonic() - self.at > 0.3:
                raise RoverError("No live data from the rover")
            return self.data

    def _wait(self, test, seconds):
        end = time.monotonic() + seconds
        with self.new:
            while True:
                if self.data and time.monotonic() - self.at < 0.3 and test(self.data):
                    return self.data
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self.new.wait(left)

    def enable(self):
        """Clear any old fault and take control. Fails while the phone is driving."""
        now = self._wait(lambda d: True, 5)
        if not now:
            raise RoverError("No live data from the rover")
        if now["owner"]:
            raise RoverError("The phone has control" if now["owner"] == 1 else "Already enabled")
        if now["fault"]:
            self._send("RESET", now["epoch"], now["ms"])
            now = self._wait(lambda d: not d["fault"], 1)
            if not now:
                raise RoverError(f"Fault will not clear: {self.latest()['fault']}")
        self.client, self.seq = random.randrange(1, 2**32), 0
        self._send("ARM", now["epoch"], now["ms"], self.client)
        if not self._wait(self._mine, 1):
            raise RoverError("Rover refused to enable")

    def _mine(self, d):
        return d["owner"] == 2 and d["client"] == self.client

    def holds_speed(self):
        """True when the program on the ESP32 can hold a wheel's speed by itself."""
        return "damaged" in (self._wait(lambda d: True, 5) or {})

    def speed(self, left, right):
        """Wheel speeds in encoder counts per second. The ESP32 holds them."""
        self._order("SPEED", round(left), round(right), 2000)

    def gains(self, wheel, friction, speed, place, trim):
        """How the ESP32 holds the speed of wheel 0 or 1, in percent. Only while nobody drives."""
        d = self.latest()
        self._send("GAINS", d["epoch"], d["ms"], wheel, *(round(10 * g) for g in (friction, speed, place, trim)))

    def drive(self, left, right):
        """Motor power in whole percent, -100 to 100."""
        self._order("DRIVE", int(left), int(right), 100)

    def _order(self, kind, left, right, limit):
        if max(abs(left), abs(right)) > limit:
            raise ValueError(f"Use -{limit} to {limit}")
        d = self.latest()
        if not self._mine(d):
            raise RoverError(d["fault"] or "Drive is not enabled")
        self.seq += 1
        self._send(kind, d["epoch"], d["ms"], self.client, self.seq, left, right)

    def stop(self):
        self._send("STOP")

    def close(self):
        try:
            self.stop()
        except Exception:
            pass
        self.running = False
        self.reader.join(1)
        self.serial.close()


def show(d):
    imu = d["imu"]
    print(f"rpm {d['rpm'][0]:7.1f} {d['rpm'][1]:7.1f}  counts {d['counts'][0]:8d} {d['counts'][1]:8d}  "
          f"pwm {d['pwm'][0]:4d} {d['pwm'][1]:4d}  front {d['mm'] if d['mm'] is not None else '--':>5} mm  "
          f"imu {[round(v, 2) for v in imu] if imu else 'unavailable'}  {d['fault']}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port")
    parser.add_argument("--drive", nargs=3, type=float, metavar=("LEFT", "RIGHT", "SECONDS"))
    args = parser.parse_args()
    with RoverLink(args.port) as rover:
        try:
            if args.drive:
                left, right, seconds = args.drive
                rover.enable()
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    rover.drive(left, right)
                    show(rover.latest())
                    time.sleep(0.1)
            else:
                rover._wait(lambda d: True, 5)
                while True:
                    show(rover.latest())
                    time.sleep(0.2)
        except KeyboardInterrupt:
            pass
        except RoverError as error:
            raise SystemExit(str(error))


if __name__ == "__main__":
    main()
