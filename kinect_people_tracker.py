# kinect_people_tracker.py -- people with stable IDs on the Kinect room map (numpy only, like kinect_map_state.py).
# PeopleTracker: one constant-velocity Kalman filter per person on floor x/y, detections matched by the Hungarian method.
# TrackedMapState: MapState plus "tracks" and "unique_count" in the snapshot.
from collections import deque

import numpy as np

from kinect_map_state import MapState

MEAS_STD_M = 0.10     # detection noise on the floor (distance +-5 cm, plus pose jitter)
ACCEL_STD = 1.5       # m/s^2, how hard people speed up / turn
INIT_SPEED_STD = 1.0  # m/s
COAST_S = 0.5         # an unseen person keeps walking this long, then the track waits in place: someone who turns
                      # around out of view comes back near where they left, not metres further on
H = np.eye(2, 4)


def hungarian(cost):
    """Row/column pairs with the smallest total cost; min(rows, cols) pairs (scipy is not installed everywhere)."""
    cost = np.asarray(cost, float)
    if cost.size == 0:
        return []
    if cost.shape[0] > cost.shape[1]:
        return [(r, c) for c, r in hungarian(cost.T)]
    n, m = cost.shape
    # shortest augmenting paths with potentials u, v; index 0 is a dummy row / column
    u, v = np.zeros(n + 1), np.zeros(m + 1)
    row_of, way = np.zeros(m + 1, int), np.zeros(m + 1, int)
    for i in range(1, n + 1):
        row_of[0], j0 = i, 0
        best, used = np.full(m + 1, np.inf), np.zeros(m + 1, bool)
        while row_of[j0] != 0:
            used[j0] = True
            i0 = row_of[j0]
            free = np.nonzero(~used)[0]
            reduced = cost[i0 - 1, free - 1] - u[i0] - v[free]
            closer = reduced < best[free]
            best[free[closer]], way[free[closer]] = reduced[closer], j0
            j1 = free[best[free].argmin()]
            delta = best[j1]
            u[row_of[used]] += delta
            v[used] -= delta
            best[free] -= delta
            j0 = j1
        while j0:
            row_of[j0] = row_of[way[j0]]
            j0 = way[j0]
    return [(int(row_of[j]) - 1, j - 1) for j in range(1, m + 1) if row_of[j]]


class Track:
    def __init__(self, t, xy, window):
        self.id = None                    # given when confirmed, so false detections use up no numbers
        self.recent = deque([], maxlen=window)
        self.hits = 0
        self.start(xy)
        self.mark_seen(t)

    def start(self, xy):
        self.x = np.array([xy[0], xy[1], 0.0, 0.0])
        self.P = np.diag([MEAS_STD_M ** 2] * 2 + [INIT_SPEED_STD ** 2] * 2)

    def mark_seen(self, t):
        self.last_seen = t
        self.hits += 1
        self.recent.append(1)

    def predict(self, t_prev, t):
        dt = (t - t_prev) / 1e9
        coast_end = self.last_seen + int(COAST_S * 1e9)
        self.x[:2] += self.x[2:] * max(0.0, (min(t, coast_end) - t_prev) / 1e9)
        if t > coast_end:
            self.x[2:] = 0.0
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.vstack([np.eye(2) * dt * dt / 2, np.eye(2) * dt])
        self.P = F @ self.P @ F.T + G @ G.T * ACCEL_STD ** 2

    def correct(self, xy):
        S = H @ self.P @ H.T + np.eye(2) * MEAS_STD_M ** 2
        gain = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + gain @ (np.asarray(xy, float) - self.x[:2])
        self.P = (np.eye(4) - gain @ H) @ self.P


class PeopleTracker:
    def __init__(self, gate_m=0.7, birth_hits=3, birth_window=5, lost_s=2.0, reattach_s=30.0):
        self.gate_m, self.birth_hits, self.birth_window = gate_m, birth_hits, birth_window
        self.lost_ns, self.reattach_ns = int(lost_s * 1e9), int(reattach_s * 1e9)
        self.tracks, self.unique_count, self.last_t = [], 0, None

    def is_lost(self, trk, t):
        return t - trk.last_seen > self.lost_ns

    def _keep(self, trk, t):
        if trk.id is not None:
            return t - trk.last_seen <= self.reattach_ns
        return any(trk.recent) and not self.is_lost(trk, t)

    def _match(self, tracks, points, free):
        """Pairs (track, point index) within the gate; matched indices are removed from free."""
        if not tracks or not free:
            return []
        pos = np.array([trk.x[:2] for trk in tracks])
        d2 = ((pos[:, None] - points[free][None]) ** 2).sum(2)
        # squared distance: with plain distance, people in a line can swap IDs at the same total cost
        cost = np.where(d2 <= self.gate_m ** 2, d2, 1e6)
        pairs = [(tracks[r], free[c]) for r, c in hungarian(cost) if cost[r, c] < 1e6]
        for _, i in pairs:
            free.remove(i)
        return pairs

    def update(self, t, points):
        """One camera frame: t in ns (increasing), points = the floor (x, y) of every person seen in it."""
        points = np.asarray(points, float).reshape(-1, 2)
        self.tracks = [trk for trk in self.tracks if self._keep(trk, t)]
        for trk in self.tracks:
            trk.predict(self.last_t, t)
        self.last_t = t

        # people in view choose first, then lost ones, then unconfirmed tracks, so a false detection can't take an ID
        confirmed = [trk for trk in self.tracks if trk.id is not None]
        lost = [trk for trk in confirmed if self.is_lost(trk, t)]
        active = [trk for trk in confirmed if not self.is_lost(trk, t)]
        tentative = [trk for trk in self.tracks if trk.id is None]
        free, seen = list(range(len(points))), set()
        for group in (active, lost, tentative):
            for trk, i in self._match(group, points, free):
                if group is lost:
                    trk.start(points[i])
                else:
                    trk.correct(points[i])
                trk.mark_seen(t)
                seen.add(trk)
        for trk in self.tracks:
            if trk not in seen:
                trk.recent.append(0)
        self.tracks += [Track(t, points[i], self.birth_window) for i in free]
        for trk in self.tracks:
            if trk.id is None and sum(trk.recent) >= self.birth_hits:
                self.unique_count += 1
                trk.id = self.unique_count

    def snapshot(self, t):
        return [{"id": trk.id, "x": float(trk.x[0]), "y": float(trk.x[1]), "vx": float(trk.x[2]),
                 "vy": float(trk.x[3]), "state": "lost" if self.is_lost(trk, t) else "active", "hits": trk.hits,
                 "unseen_s": round((t - trk.last_seen) / 1e9, 1)}
                for trk in self.tracks if trk.id is not None and self._keep(trk, t)]


class TrackedMapState(MapState):
    def __init__(self, tracker_factory, **people_args):
        self.people_args = people_args     # before super().__init__, which calls reset()
        super().__init__(tracker_factory)

    def reset(self):
        super().reset()
        self.people = PeopleTracker(**self.people_args)

    def on_frame(self, header, rgb, depth):
        before = self.last_t
        super().on_frame(header, rgb, depth)
        # A skipped frame leaves last_t alone, but its timestamp can match dots that were already used. Without a
        # camera pose nobody can be placed, which says nothing about who is there, so that is not a miss either.
        if self.last_t == before or self.st["state"] != "tracking":
            return
        points = []
        for dot in reversed(self.dots):
            if dot[0] != self.last_t:
                break
            points.append(dot[1:3])
        self.people.update(self.last_t, points)

    def snapshot(self):
        s = super().snapshot()
        s["tracks"] = self.people.snapshot(self.last_t) if self.last_t is not None else []
        s["unique_count"] = self.people.unique_count
        return s
