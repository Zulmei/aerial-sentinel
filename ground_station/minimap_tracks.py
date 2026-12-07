"""Minimap for tracked people: one contact per person (P1, P2, ...), moved when that person is seen again.

minimap.py adds a new contact for every message. This variant takes the messages of tracks_bridge.py, where every
contact has an "id", and keeps only the newest position per id. Drawing and axes are minimap.py's.

Usage:
  python ground_station/minimap_tracks.py [--udp 5005] [-o minimap_tracks.png]
"""

import argparse
import json
import socket
import time

import matplotlib
import matplotlib.pyplot as plt

from minimap import BG, INK, normalize, render, to_screen


class TrackContacts:
    """The newest contact of every id, in map coordinates, so they stay right while the user walks."""

    def __init__(self):
        self.user, self.unique_count, self.by_id = {"x": 0.0, "y": 0.0}, 0, {}

    def update(self, msg):
        new = {int(c["id"]): {"x": float(c["x"]), "y": float(c["y"]), "timestamp": float(c["timestamp"])}
               for c in msg["contacts"]}
        user, count = {"x": float(msg["user"]["x"]), "y": float(msg["user"]["y"])}, int(msg["unique_count"])
        if count < self.unique_count:       # new map: numbers and coordinates start over
            self.by_id.clear()
        self.user, self.unique_count = user, count
        self.by_id.update(new)

    def current(self, now, max_age):
        """[(id, contact as minimap.render wants it)]; forgets contacts that have fully faded out."""
        self.by_id = {i: c for i, c in self.by_id.items() if now - c["timestamp"] <= max_age * 2}
        contacts = normalize({"user": self.user, "contacts": list(self.by_id.values())})
        return list(zip(self.by_id, contacts))


def draw(fig, tracks, now, max_age=60.0):
    people = tracks.current(now, max_age)
    ax = render(fig, [c for _, c in people], now=now, max_age=max_age)
    for dots in ax.collections:
        dots.set_zorder(7)                  # above render's label boxes, which would hide people standing close together
    for i, c in people:
        ax.annotate(f"P{i}", to_screen(c["dx"], c["dy"]), xytext=(-8, 6), textcoords="offset points",
                    ha="right", fontsize=11, fontweight="bold", color=INK, zorder=8)
    ax.set_title(f"{ax.get_title()}  ·  {tracks.unique_count} unique", color=INK, fontsize=13, pad=14)
    return ax


def run_udp(args):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((args.host, args.udp))
    sock.setblocking(False)
    interactive = matplotlib.get_backend().lower() != "agg"
    print(f"listening on udp://{args.host}:{args.udp} "
          f"({'live window' if interactive else 'headless'}, writing {args.output}); Ctrl+C to stop", flush=True)

    if interactive:
        plt.ion()
    fig = plt.figure(figsize=(8, 8.4))
    tracks = TrackContacts()
    dirty = True
    last_draw = 0.0
    try:
        while True:
            while True:
                try:
                    data, addr = sock.recvfrom(65536)
                except BlockingIOError:
                    break
                try:
                    tracks.update(json.loads(data.decode()))
                except (ValueError, KeyError, TypeError) as e:
                    print(f"bad message from {addr[0]}: {type(e).__name__} {e}")
                    continue
                dirty = True

            now = time.time()
            if dirty or now - last_draw >= 1.0:
                draw(fig, tracks, now, args.max_age)
                fig.savefig(args.output, dpi=args.dpi, facecolor=BG)
                last_draw, dirty = now, False
            if interactive:
                if not plt.fignum_exists(fig.number):
                    break
                plt.pause(0.1)
            else:
                time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("-o", "--output", default="minimap_tracks.png", help="PNG output path")
    p.add_argument("--udp", type=int, metavar="PORT", default=5005, help="UDP port tracks_bridge.py sends to")
    p.add_argument("--host", default="127.0.0.1", help="UDP bind address")
    p.add_argument("--max-age", type=float, default=60.0, help="seconds until a contact is fully faded")
    p.add_argument("--dpi", type=int, default=120)
    run_udp(p.parse_args())


if __name__ == "__main__":
    main()
