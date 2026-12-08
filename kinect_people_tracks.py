# kinect_people_tracks.py -- turns per-frame people sightings (floor x, y in the map frame) into a few tracked people
# for the map page's simple view: one point per person, an arrow for the direction they walk, a short trail.
# Plain Python (no numpy), unit-tested on the Mac (tests/test_kinect_people_tracks.py), used by kinect_map_state.py.
# Matching: greedy nearest pairs within MATCH_M (a person moves < 0.8 m between sightings at walking speed, and the
# Kinect distance noise is ~5 cm). Direction: displacement of the smoothed position over the last ~VEL_WINDOW_S.
import math

MATCH_M = 0.8          # a sighting further than this from every known person is a new person
LIVE_S = 2.0           # not seen for longer -> "last seen" (faded on the map)
KEEP_S = 30.0          # not seen for longer -> dropped
SMOOTH = 0.4           # weight of a new sighting in the smoothed position
VEL_WINDOW_S = 1.0     # direction / speed from the movement over about this long
MOVE_ON, MOVE_OFF = 0.25, 0.12   # m/s: start / stop showing an arrow (hysteresis against jitter)
TRAIL_STEP_M, TRAIL_LEN = 0.15, 25
S = 1e9


class PeopleTracks:
    def __init__(self):
        self.reset()

    def reset(self):
        self.tracks, self.next_id = [], 1

    def update(self, t_ns, pts):
        self.tracks = [k for k in self.tracks if (t_ns - k["last_t"]) / S <= KEEP_S]
        pairs = sorted((math.hypot(px - k["x"], py - k["y"]), i, j)
                       for i, (px, py) in enumerate(pts) for j, k in enumerate(self.tracks))
        used_p, used_k = set(), set()
        for d, i, j in pairs:
            if d > MATCH_M:
                break
            if i in used_p or j in used_k:
                continue
            used_p.add(i); used_k.add(j)
            self._see(self.tracks[j], t_ns, pts[i])
        for i, p in enumerate(pts):
            if i not in used_p:
                k = {"id": self.next_id, "x": float(p[0]), "y": float(p[1]), "last_t": t_ns, "hist": [],
                     "trail": [], "moving": False, "heading": 0.0, "speed": 0.0}
                self.next_id += 1
                self._see(k, t_ns, p, first=True)
                self.tracks.append(k)

    def _see(self, k, t, p, first=False):
        if (t - k["last_t"]) / S > LIVE_S:   # back in view after a gap: start fresh, no stale direction
            k["hist"], k["moving"], first = [], False, True
        a = 1.0 if first else SMOOTH
        k["x"] += a * (float(p[0]) - k["x"])
        k["y"] += a * (float(p[1]) - k["y"])
        k["last_t"] = t
        k["hist"] = [h for h in k["hist"] if (t - h[0]) / S <= VEL_WINDOW_S * 1.5] + [(t, k["x"], k["y"])]
        t0, x0, y0 = k["hist"][0]
        dt = (t - t0) / S
        if dt >= VEL_WINDOW_S * 0.5:
            vx, vy = (k["x"] - x0) / dt, (k["y"] - y0) / dt
            k["speed"] = math.hypot(vx, vy)
            k["moving"] = k["speed"] > (MOVE_OFF if k["moving"] else MOVE_ON)
            if k["moving"]:
                k["heading"] = math.atan2(vy, vx)
        tr = k["trail"]
        if not tr or math.hypot(k["x"] - tr[-1][0], k["y"] - tr[-1][1]) >= TRAIL_STEP_M:
            tr.append([round(k["x"], 3), round(k["y"], 3)])
            del tr[:-TRAIL_LEN]

    def snapshot(self, now_ns):
        out = []
        for k in self.tracks:
            age = (now_ns - k["last_t"]) / S
            if age > KEEP_S:
                continue
            live = age <= LIVE_S
            out.append({"id": k["id"], "x": round(k["x"], 3), "y": round(k["y"], 3), "live": live,
                        "age_s": round(age, 1), "moving": bool(live and k["moving"]),
                        "heading": round(k["heading"], 3), "speed": round(k["speed"], 2), "trail": list(k["trail"])})
        return out
