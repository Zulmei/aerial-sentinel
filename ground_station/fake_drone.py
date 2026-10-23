"""Send fake person detections to the minimap over UDP for demoing the live link.

Usage:
  python ground_station/fake_drone.py                 # 5 contacts, one per second, then exit
  python ground_station/fake_drone.py --loop          # keep the 5 people walking around
"""

import argparse
import json
import math
import random
import socket
import time

# (x, y) world offsets from the user, in meters; 12 o'clock = +X, 3 o'clock = -Y
PEOPLE = [(3.0, 0.5), (-1.5, -2.8), (-4.0, 3.0), (1.0, 6.5), (5.5, -5.0)]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=5005)
    p.add_argument("--interval", type=float, default=1.0, help="seconds between messages")
    p.add_argument("--loop", action="store_true", help="keep sending, with people drifting")
    args = p.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    people = [list(xy) for xy in PEOPLE]
    try:
        while True:
            for i, person in enumerate(people):
                if args.loop:
                    heading = random.uniform(0, 2 * math.pi)
                    person[0] += 0.4 * math.cos(heading)
                    person[1] += 0.4 * math.sin(heading)
                msg = {"x": round(person[0], 2), "y": round(person[1], 2),
                       "timestamp": time.time(), "confidence": round(random.uniform(0.6, 0.98), 2)}
                sock.sendto(json.dumps(msg).encode(), (args.host, args.port))
                print(f"sent contact {i + 1}: {msg}")
                time.sleep(args.interval)
            if not args.loop:
                break
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()


if __name__ == "__main__":
    main()
