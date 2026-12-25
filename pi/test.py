#!/usr/bin/env python3
"""The buttons of the test page, from a terminal. ./start_car.sh tests:=true must be running.

    python3 pi/test.py distance 50        forward 50 cm (-50 is back)
    python3 pi/test.py spin_left 90       also spin_right forward_left forward_right back_left back_right
    python3 pi/test.py calibrate          also: correct 100, follow 200, two_lanes_test 300, stop

Ctrl+C stops the car.
"""
import json
import sys
import time
import urllib.request

PAGE = 'http://localhost:8080'


def order(name, amount=None):
    body = json.dumps(dict(name=name, amount=amount)).encode()
    urllib.request.urlopen(urllib.request.Request(PAGE + '/do', body, {'X-Car': '1'}), timeout=3)


def state():
    return json.load(urllib.request.urlopen(PAGE + '/state', timeout=3))


if len(sys.argv) < 2:
    raise SystemExit(__doc__)
try:
    old = state()['lines']
    order(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else None)
    time.sleep(.3)
    while True:
        now = state()
        new = [line for line in now['lines'] if line not in old]
        old += new
        for line in new:
            print(line, flush=True)
        if not now['busy']:
            raise SystemExit(0 if now['results'].get(sys.argv[1]) is not False else 1)
        time.sleep(.2)
except KeyboardInterrupt:
    order('stop')
except urllib.error.HTTPError:
    raise SystemExit(__doc__)
except OSError:
    raise SystemExit('No answer. Start ./start_car.sh tests:=true first')
