"""User-centered clock-position minimap for the Aerial Sentinel ground station.

Frame convention (Isaac Sim world frame, viewed from above):
  12 o'clock = +X, positions go clockwise, so 3 o'clock = -Y and 9 o'clock = +Y.
On screen, +X points up and -Y points right.

Input JSON is either a list of contacts or an object:
  [{"x": 1.0, "y": -2.0, "timestamp": 1761170000.0, "confidence": 0.9}, ...]
  {"user": {"x": 0, "y": 0}, "contacts": [...]}
Contact x/y are world coordinates; they are made relative to "user" (default origin).
Timestamps are Unix seconds or ISO-8601 strings.

Usage:
  python ground_station/minimap.py data/sample_contacts.json -o minimap.png [--show]
  python ground_station/minimap.py --udp 5005 [-o live.png]
"""

import argparse
import json
import math
import os
import socket
import sys
import time
from datetime import datetime, timezone

import matplotlib

if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY") or sys.platform in ("win32", "darwin")):
    matplotlib.use("Agg")  # headless: PNG output only

import matplotlib.pyplot as plt
from matplotlib.colors import to_rgba
from matplotlib.patches import Polygon

RING_RADII = (2, 4, 6, 8)
BG = "#0f1419"
GRID = "#3a4652"
INK = "#d8dee5"
MUTED = "#8a96a3"
CONTACT = "#ff6b4a"  # single hue; age is carried by opacity
USER = "#4fc3f7"


# --- geometry -----------------------------------------------------------------

def clock_position(dx, dy):
    """Return (hour 1-12, range m) for an offset in the world frame."""
    bearing_cw = math.degrees(math.atan2(-dy, dx)) % 360  # clockwise from +X
    hour = round(bearing_cw / 30) % 12
    return (12 if hour == 0 else hour), math.hypot(dx, dy)


def to_screen(dx, dy):
    """World offset -> plot coords (+X up, -Y right)."""
    return -dy, dx


def parse_timestamp(ts):
    if isinstance(ts, (int, float)):
        return float(ts)
    dt = datetime.fromisoformat(str(ts).replace("Z", "+00:00"))
    if dt.tzinfo is None:
        dt = dt.replace(tzinfo=timezone.utc)
    return dt.timestamp()


def normalize(payload):
    """Accept a list, a single contact, or {"user":..., "contacts":[...]}."""
    user = {"x": 0.0, "y": 0.0}
    if isinstance(payload, dict) and "contacts" in payload:
        user = payload.get("user") or user
        contacts = payload["contacts"]
    elif isinstance(payload, dict):
        contacts = [payload]
    else:
        contacts = payload
    ux, uy = float(user.get("x", 0)), float(user.get("y", 0))
    out = []
    for c in contacts:
        out.append({
            "dx": float(c["x"]) - ux,
            "dy": float(c["y"]) - uy,
            "t": parse_timestamp(c.get("timestamp", time.time())),
            "confidence": float(c.get("confidence", 1.0)),
        })
    return out


# --- drawing ------------------------------------------------------------------

def setup_axes(fig):
    fig.clf()
    fig.patch.set_facecolor(BG)
    ax = fig.add_subplot(111)
    ax.set_facecolor(BG)
    ax.set_aspect("equal")
    ax.axis("off")
    return ax


def draw_frame(ax, extent):
    # range rings
    for r in RING_RADII:
        ax.add_patch(plt.Circle((0, 0), r, fill=False, color=GRID, lw=1, zorder=1))
        a = math.radians(45)  # between 1 and 2 o'clock
        ax.text(r * math.sin(a) + 0.08, r * math.cos(a) + 0.08,
                f"{r} m", color=MUTED, fontsize=8, va="bottom", zorder=2)
    # clock sector lines + labels
    for hour in range(1, 13):
        a = math.radians(hour * 30)  # clockwise from screen-up
        sx, sy = math.sin(a), math.cos(a)
        ax.plot([0.6 * sx, extent * sx], [0.6 * sy, extent * sy],
                color=GRID, lw=0.8, ls=(0, (2, 3)), zorder=1)
        ax.text((extent + 0.6) * sx, (extent + 0.6) * sy, str(hour),
                color=INK, fontsize=12, fontweight="bold" if hour == 12 else "normal",
                ha="center", va="center", zorder=2)
    # user chevron pointing at 12 o'clock
    ax.add_patch(Polygon([(0, 0.55), (0.4, -0.35), (0, -0.1), (-0.4, -0.35)],
                         closed=True, color=USER, zorder=5))
    lim = extent + 1.3
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)


def render(fig, contacts, now=None, max_age=60.0):
    """Draw the minimap. Ages are measured from `now` (default: newest timestamp)."""
    ax = setup_axes(fig)
    last_scan = max((c["t"] for c in contacts), default=None)
    if now is None:
        now = last_scan if last_scan is not None else time.time()

    ranges = [math.hypot(c["dx"], c["dy"]) for c in contacts]
    extent = max(RING_RADII[-1] + 0.5, max(ranges, default=0) + 0.5)
    draw_frame(ax, extent)

    # oldest first so fresh contacts paint on top
    for c in sorted(contacts, key=lambda c: c["t"]):
        age = max(0.0, now - c["t"])
        alpha = max(0.25, 1.0 - age / max_age)
        hour, rng = clock_position(c["dx"], c["dy"])
        px, py = to_screen(c["dx"], c["dy"])
        size = 40 + 80 * max(0.0, min(1.0, c["confidence"]))
        ax.scatter(px, py, s=size, color=to_rgba(CONTACT, alpha),
                   edgecolors=to_rgba(BG, 1), linewidths=1.5, zorder=4)
        ax.annotate(f"{hour} o'clock · {rng:.1f} m", (px, py), xytext=(8, 6),
                    textcoords="offset points", fontsize=9,
                    color=to_rgba(INK, max(0.35, alpha)), zorder=6,
                    bbox=dict(boxstyle="round,pad=0.15", fc=BG, ec="none", alpha=0.85))

    if last_scan is None:
        title = "No contacts yet"
    else:
        stamp = datetime.fromtimestamp(last_scan).astimezone().strftime("%Y-%m-%d %H:%M:%S %Z")
        title = f"Last scan {stamp}  ·  {len(contacts)} contact{'s' * (len(contacts) != 1)}"
    ax.set_title(title, color=INK, fontsize=13, pad=14)
    fig.text(0.5, 0.02, f"12 o'clock = +X (world) · brighter = newer, faded after {max_age:.0f} s · "
             "dot size = confidence", color=MUTED, fontsize=8, ha="center")
    return ax


# --- modes --------------------------------------------------------------------

def run_file(args):
    with open(args.json_file) as f:
        contacts = normalize(json.load(f))
    fig = plt.figure(figsize=(8, 8.4))
    render(fig, contacts, max_age=args.max_age)
    fig.savefig(args.output, dpi=args.dpi, facecolor=BG)
    print(f"wrote {args.output} ({len(contacts)} contacts)")
    if args.show and matplotlib.get_backend().lower() != "agg":
        plt.show()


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
    contacts = []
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
                    new = normalize(json.loads(data.decode()))
                except (ValueError, KeyError, TypeError) as e:
                    print(f"bad message from {addr[0]}: {e}")
                    continue
                contacts.extend(new)
                dirty = True

            now = time.time()
            # drop contacts that have fully faded out
            kept = [c for c in contacts if now - c["t"] <= args.max_age * 2]
            if len(kept) != len(contacts):
                contacts, dirty = kept, True

            # redraw on new data, and once a second so fading stays current
            if dirty or now - last_draw >= 1.0:
                render(fig, contacts, now=now, max_age=args.max_age)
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
    p.add_argument("json_file", nargs="?", help="contacts JSON file")
    p.add_argument("-o", "--output", default="minimap.png", help="PNG output path")
    p.add_argument("--show", action="store_true", help="also open a window (file mode)")
    p.add_argument("--udp", type=int, metavar="PORT", help="listen for JSON contacts on this UDP port")
    p.add_argument("--host", default="0.0.0.0", help="UDP bind address")
    p.add_argument("--max-age", type=float, default=60.0, help="seconds until a contact is fully faded")
    p.add_argument("--dpi", type=int, default=120)
    args = p.parse_args()

    if args.udp:
        run_udp(args)
    elif args.json_file:
        run_file(args)
    else:
        p.error("give a JSON file or --udp PORT")


if __name__ == "__main__":
    main()
