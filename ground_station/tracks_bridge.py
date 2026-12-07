"""Send the people tracks of the Kinect room map to the ground-station minimap.

Reads the map node's event stream (kinect_map_tracks.py, /events) and sends one JSON message per new snapshot over
UDP to this machine only (127.0.0.1), for minimap_tracks.py:
  {"user": {"x": 0, "y": 0}, "unique_count": 2, "contacts": [{"id": 1, "x": 1.0, "y": -2.0, "timestamp": 1761170000.0}]}
"user" is the camera's position on the map; "timestamp" is when that person was last seen, on this machine's clock.

Usage:
  python ground_station/tracks_bridge.py [--url http://127.0.0.1:8233/events] [--port 5005]
"""

import argparse
import http.client
import json
import socket
import time
import urllib.request


def read_events(stream):
    """The JSON snapshots in a server-sent event stream."""
    for line in stream:
        if line.startswith(b"data: "):
            yield json.loads(line[6:])


def to_message(snap, now):
    return {"user": {"x": snap["cam"]["x"], "y": snap["cam"]["y"]},
            "unique_count": snap["unique_count"],
            "contacts": [{"id": p["id"], "x": p["x"], "y": p["y"], "timestamp": now - p["unseen_s"]}
                         for p in snap["tracks"]]}


def forward(snapshots, send, clock=time.time):
    """Send a message for every snapshot that differs from the one before. When the camera link stops, the map node
    repeats its last snapshot; sending that with the current time would show people as just seen who are long gone."""
    last = None
    for snap in snapshots:
        if "tracks" not in snap:
            raise SystemExit("this map node sends no tracks: start kinect_map_tracks.py instead of kinect_map_node.py")
        new = (snap["frames"], snap["tracks"])
        if last is not None and new != last:
            send(to_message(snap, clock()))
        last = new


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--url", default="http://127.0.0.1:8233/events", help="event stream of the map node")
    p.add_argument("--port", type=int, default=5005, help="UDP port of the minimap on this machine")
    args = p.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(msg):
        sock.sendto(json.dumps(msg).encode(), ("127.0.0.1", args.port))

    print(f"{args.url} -> udp://127.0.0.1:{args.port}; Ctrl+C to stop", flush=True)
    try:
        while True:
            try:
                with urllib.request.urlopen(args.url, timeout=5) as stream:
                    print("connected", flush=True)
                    forward(read_events(stream), send)
                print("map node closed the stream", flush=True)
            except (OSError, ValueError, http.client.HTTPException) as e:
                print(f"no map node: {e}", flush=True)
            time.sleep(2)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()


if __name__ == "__main__":
    main()
