# main.py
import numpy as np
import pygame
import config as cfg


# ---------- coordinate helpers ----------
def m_to_px(metres):
    """Convert a distance in metres to pixels."""
    return int(round(metres * cfg.PIXELS_PER_METRE))


def get_train_rect():
    """Screen rectangle of the train, centred below the banner strip."""
    train_w = m_to_px(cfg.TRAIN_LENGTH_M)
    train_h = m_to_px(cfg.TRAIN_WIDTH_M)
    area_h = cfg.WINDOW_HEIGHT_PX - cfg.BANNER_HEIGHT_PX
    x = (cfg.WINDOW_WIDTH_PX - train_w) // 2
    y = cfg.BANNER_HEIGHT_PX + (area_h - train_h) // 2
    return pygame.Rect(x, y, train_w, train_h)


def world_to_screen(x_m, y_m, train_rect):
    """World metres (origin = train top-left) -> screen pixels."""
    return (train_rect.left + m_to_px(x_m), train_rect.top + m_to_px(y_m))


def segment_centres_m():
    """Along-train position (m) of each segment centre, i.e. each LiDAR unit."""
    seg_len = cfg.TRAIN_LENGTH_M / cfg.NUM_SEGMENTS
    return [seg_len * (i + 0.5) for i in range(cfg.NUM_SEGMENTS)]


# ---------- LiDAR units and scenario objects ----------
def build_units():
    """Six units: three per side. 'sign' is the outward direction along y."""
    units = []
    for side, y_m, sign in (("Top", 0.0, -1), ("Bottom", cfg.TRAIN_WIDTH_M, +1)):
        for i, x_m in enumerate(segment_centres_m()):
            units.append({"side": side, "sign": sign, "index": i,
                          "label": f"{side[0]}{i + 1}",          # T1-T3, B1-B3
                          "slot": len(units),                    # 0-5, used for sweep phase
                          "origin": np.array([x_m, y_m]), "blocked": False})
    return units


def world_object(spec):
    """Turn a side-relative scenario object into world coordinates (metres)."""
    if spec["side"] == "Bottom":
        side_y, sign = cfg.TRAIN_WIDTH_M, +1
    else:
        side_y, sign = 0.0, -1
    obj = {"shape": spec["shape"], "side": spec["side"],
           "centre": np.array([spec["along_m"], side_y + sign * spec["dist_m"]])}
    if spec["shape"] == "circle":
        obj["radius"] = spec["radius_m"]
    elif spec["shape"] == "rect":
        half = np.array([spec["along_size_m"], spec["out_size_m"]]) / 2.0
        obj["lo"] = obj["centre"] - half
        obj["hi"] = obj["centre"] + half
    return obj


# ---------- bodies (the editable foreign objects) ----------
def body_from_object(o, bid):
    """Convert a scenario preset (world_object result) into an editable body."""
    b = {"id": bid, "shape": o["shape"], "centre": o["centre"].copy()}
    if o["shape"] == "circle":
        b.update(kind="Person", radius=o["radius"])
    elif o["shape"] == "rect":
        b.update(kind="Bag", half=(o["hi"] - o["lo"]) / 2.0)
    else:
        b.update(kind="Noise")
    return b


def make_body(key, centre, bid):
    """New body from a P/B/O/N key."""
    t = cfg.BODY_TYPES[key]
    b = {"id": bid, "kind": t["kind"], "shape": t["shape"], "centre": np.array(centre, dtype=float)}
    if t["shape"] == "circle":
        b["radius"] = t["radius_m"]
    elif t["shape"] == "rect":
        b["half"] = np.array([t["along_size_m"], t["out_size_m"]]) / 2.0
    return b


def body_half_extent(b):
    """Half size (x, y) in metres, used to keep a body off the train and inside the window."""
    if b["shape"] == "circle":
        return np.array([b["radius"], b["radius"]])
    if b["shape"] == "rect":
        return b["half"]
    return np.zeros(2)


def as_object(b):
    """Body -> the object dict that build_geometry expects. The side follows the body's position."""
    side = "Top" if b["centre"][1] < cfg.TRAIN_WIDTH_M / 2.0 else "Bottom"
    o = {"shape": b["shape"], "side": side, "centre": b["centre"]}
    if b["shape"] == "circle":
        o["radius"] = b["radius"]
    elif b["shape"] == "rect":
        o["lo"], o["hi"] = b["centre"] - b["half"], b["centre"] + b["half"]
    return o


def screen_to_world(pos, train_rect):
    """Screen pixels -> world metres (inverse of world_to_screen)."""
    return np.array([(pos[0] - train_rect.left) / cfg.PIXELS_PER_METRE,
                     (pos[1] - train_rect.top) / cfg.PIXELS_PER_METRE])


def clamp_centre(centre, half, train_rect):
    """Keep a body inside the window, below the banner, and never on top of the train."""
    ppm = cfg.PIXELS_PER_METRE
    x = np.clip(centre[0], (0 - train_rect.left) / ppm + half[0],
                (cfg.WINDOW_WIDTH_PX - train_rect.left) / ppm - half[0])
    y = np.clip(centre[1], (cfg.BANNER_HEIGHT_PX - train_rect.top) / ppm + half[1],
                (cfg.WINDOW_HEIGHT_PX - train_rect.top) / ppm - half[1])
    if y < cfg.TRAIN_WIDTH_M / 2.0:
        y = min(y, -half[1])                       # top side: near edge at or beyond the train side
    else:
        y = max(y, cfg.TRAIN_WIDTH_M + half[1])    # bottom side
    return np.array([x, y])


def body_hit_test(b, pos, train_rect):
    """True if the pixel 'pos' is on the body's drawn shape plus GRAB_PADDING_PX on every side."""
    pad = cfg.GRAB_PADDING_PX
    cx, cy = world_to_screen(b["centre"][0], b["centre"][1], train_rect)
    if b["shape"] == "circle":
        return np.hypot(pos[0] - cx, pos[1] - cy) <= m_to_px(b["radius"]) + pad
    if b["shape"] == "rect":
        r = pygame.Rect(0, 0, m_to_px(2 * b["half"][0]), m_to_px(2 * b["half"][1]))
        r.center = (cx, cy)
        return r.inflate(2 * pad, 2 * pad).collidepoint(pos)
    return np.hypot(pos[0] - cx, pos[1] - cy) <= cfg.NOISE_MARKER_RADIUS_PX + pad


def body_at(bodies, pos, train_rect):
    """Topmost body under the pixel (later bodies are drawn on top, so check them first)."""
    for b in reversed(bodies):
        if body_hit_test(b, pos, train_rect):
            return b
    return None


# ---------- ray intersection (each returns hit distance per ray, inf = miss) ----------
def scan_circle(origin, dirs, centre, radius):
    f = origin - centre
    b = dirs @ f
    c = f @ f - radius ** 2
    disc = b * b - c

    t = np.full(len(dirs), np.inf)
    can_hit = disc >= 0
    t[can_hit] = -b[can_hit] - np.sqrt(disc[can_hit])
    t[t < 0] = np.inf                       # circle behind the sensor
    return t


def scan_rect(origin, dirs, lo, hi):
    """Slab method for an axis-aligned rectangle with corners lo and hi."""
    parallel = np.abs(dirs) < 1e-12                       # (N, 2): ray never moves along this axis
    safe = np.where(parallel, 1.0, dirs)                  # avoid dividing by zero
    t1 = (lo - origin) / safe
    t2 = (hi - origin) / safe
    t_near = np.minimum(t1, t2)
    t_far = np.maximum(t1, t2)

    # A parallel ray is either inside the slab forever or never in it.
    inside = (origin >= lo) & (origin <= hi)              # (2,)
    t_near = np.where(parallel, np.where(inside, -np.inf, np.inf), t_near)
    t_far = np.where(parallel, np.where(inside, np.inf, -np.inf), t_far)

    t_enter = t_near.max(axis=1)                          # inside both slabs from here...
    t_exit = t_far.min(axis=1)                            # ...until here
    hit = (t_enter <= t_exit) & (t_enter >= 0)
    return np.where(hit, t_enter, np.inf)


# ---------- zone classification ----------
def zone_edges_m():
    """Outer edge of each zone, measured from the train side: e.g. [1.0, 2.0, 3.5]."""
    return np.cumsum([width for _, width, _ in cfg.ZONES])


def classify_hits(points, side_y_m):
    """
    points: (N, 2) hit positions in metres.
    Returns (zone_idx, distance, counted).
      distance = horizontal distance from the train side (NOT the ray length)
      counted  = alongside the train AND inside one of the zones
    """
    dist = np.abs(points[:, 1] - side_y_m)
    alongside = (points[:, 0] >= 0.0) & (points[:, 0] <= cfg.TRAIN_LENGTH_M)
    zone_idx = np.searchsorted(zone_edges_m(), dist, side="right")
    counted = alongside & (zone_idx < len(cfg.ZONES))
    return zone_idx, dist, counted


# ---------- geometry: the part of a scan that does not change between scans ----------
def build_geometry(units, angles_deg, objects, blocked_spec):
    """
    Ideal (noise-free) ray results for every unit that is not blocked.
    Run once per scenario; each scan then only adds noise to these ranges.
    Returns (ray_sets, faults).
    """
    a = np.radians(angles_deg)
    solids = [o for o in objects if o["shape"] != "noise"]

    # Each noise point is reported by the nearest unit on its side.
    noise_for = {}
    for o in objects:
        if o["shape"] == "noise":
            cands = [i for i, u in enumerate(units) if u["side"] == o["side"]]
            i = min(cands, key=lambda k: abs(units[k]["origin"][0] - o["centre"][0]))
            noise_for.setdefault(i, []).append(o["centre"])

    ray_sets, faults = [], []
    for i, u in enumerate(units):
        u["blocked"] = (blocked_spec == (u["side"], u["index"] + 1))
        if u["blocked"]:
            faults.append(u)
            continue

        origin = u["origin"]
        dirs = np.stack((np.sin(a), u["sign"] * np.cos(a)), axis=1)

        t_all = np.full(len(a), np.inf)                   # nearest object along each ray
        for o in solids:
            if o["shape"] == "circle":
                t = scan_circle(origin, dirs, o["centre"], o["radius"])
            else:
                t = scan_rect(origin, dirs, o["lo"], o["hi"])
            t_all = np.minimum(t_all, t)

        hit_mask = t_all <= cfg.LIDAR_MAX_RANGE_M
        ranges = np.where(hit_mask, t_all, cfg.LIDAR_MAX_RANGE_M)
        ends = origin + dirs * ranges[:, None]
        ray_sets.append({"unit": u, "origin": origin, "dirs": dirs, "ranges": ranges,
                         "ends": ends, "hit_mask": hit_mask,
                         "noise_pts": noise_for.get(i, [])})
    return ray_sets, faults


# ---------- one scan: noise -> points ----------
def take_scan(ray_sets, rng):
    """
    One scan of all scanning units, with Gaussian range noise on every return.
    Returns a list of raw points: dicts with x, y, side (metres).
    """
    sigma = cfg.RANGE_NOISE_SIGMA_M
    points = []
    for rs in ray_sets:
        origin, side = rs["origin"], rs["unit"]["side"]
        mask = rs["hit_mask"]
        r = rs["ranges"][mask] + rng.normal(0.0, sigma, mask.sum())
        for p in origin + rs["dirs"][mask] * r[:, None]:
            points.append({"x": float(p[0]), "y": float(p[1]), "side": side})
        for np_pt in rs["noise_pts"]:                      # injected spurious return, same range noise
            v = np_pt - origin
            r0 = float(np.linalg.norm(v))
            p = origin + v / r0 * (r0 + rng.normal(0.0, sigma))
            points.append({"x": float(p[0]), "y": float(p[1]), "side": side})
    return points


# ---------- filter 1: classify and cluster ----------
def cluster_labels(pts, radius):
    """
    Single-linkage clustering: points closer than 'radius' end up with the same label.
    Each point repeatedly takes the smallest label among its neighbours until nothing changes.
    """
    n = len(pts)
    if n == 0:
        return np.zeros(0, dtype=int)
    d2 = ((pts[:, None, :] - pts[None, :, :]) ** 2).sum(axis=2)
    near = d2 <= radius ** 2                               # (N, N) who is a neighbour of whom
    labels = np.arange(n)
    while True:
        new = np.where(near, labels[None, :], n).min(axis=1)
        if np.array_equal(new, labels):
            return labels
        labels = new


def build_clusters(points):
    """
    Classify every point, then cluster per side.
    Each cluster: side, size (all its points), centroid, and its zone, which is the zone of
    the point closest to the train. Also tags every point with its cluster size.
    """
    clusters = []
    for side, side_y in (("Top", 0.0), ("Bottom", cfg.TRAIN_WIDTH_M)):
        idx = [i for i, p in enumerate(points) if p["side"] == side]
        if not idx:
            continue
        pts = np.array([[points[i]["x"], points[i]["y"]] for i in idx])
        zone_idx, dist, counted = classify_hits(pts, side_y)
        labels = cluster_labels(pts, cfg.CLUSTER_RADIUS_M)

        for lab in np.unique(labels):
            m = labels == lab
            members = [idx[k] for k in np.flatnonzero(m)]
            ok = m & counted                               # only points alongside the train can set the zone
            zi, d = None, None
            if ok.any():
                nearest = np.flatnonzero(ok)[np.argmin(dist[ok])]
                zi, d = int(zone_idx[nearest]), float(dist[nearest])
            c = {"side": side, "size": int(m.sum()), "members": members,
                 "centroid": pts[m].mean(axis=0), "zone_idx": zi, "dist": d,
                 "age": 0, "confirmed": False}
            c["radius"] = float(np.linalg.norm(pts[m] - c["centroid"], axis=1).max())
            clusters.append(c)
            for k in members:
                points[k]["cluster_size"] = c["size"]
                points[k]["zone_idx"] = zi if (zi is not None and counted[idx.index(k)]) else None
                points[k]["dist"] = float(dist[idx.index(k)])
    return clusters


# ---------- filter 2: persistence ----------
class Tracker:
    """Remembers last scan's clusters so we can count how many scans in a row each one has appeared."""

    def __init__(self):
        self.tracks = []

    def update(self, clusters):
        used, new_tracks = set(), []
        for c in clusters:
            if c["size"] < cfg.MIN_CLUSTER_POINTS:
                continue                                   # filter 1 already rejected it
            best, best_d = None, cfg.TRACK_MATCH_RADIUS_M
            for j, t in enumerate(self.tracks):
                if j in used or t["side"] != c["side"]:
                    continue
                d = float(np.linalg.norm(t["centroid"] - c["centroid"]))
                if d <= best_d:
                    best, best_d = j, d
            if best is None:
                c["age"] = 1                               # new cluster
            else:
                used.add(best)
                c["age"] = self.tracks[best]["age"] + 1
            c["confirmed"] = c["age"] >= cfg.PERSISTENCE_SCANS
            new_tracks.append({"side": c["side"], "centroid": c["centroid"], "age": c["age"]})
        self.tracks = new_tracks                           # anything not seen this scan is forgotten


# ---------- banner logic (with the STOP NOW hold) ----------
class BannerLogic:
    def __init__(self):
        self.stop_active = False
        self.clear_count = 0

    def decide(self, clusters, faults):
        """Returns (text, colour, reason)."""
        if faults:                                         # a blind spot is treated as the highest warning
            text, color = cfg.BANNER_FAULT
            seg_len = cfg.TRAIN_LENGTH_M / cfg.NUM_SEGMENTS
            parts = [f"{u['side']} unit {u['index'] + 1} blocked: "
                     f"{seg_len * u['index']:g}-{seg_len * (u['index'] + 1):g} m of the train is not monitored"
                     for u in faults]
            self.stop_active, self.clear_count = False, 0
            return text, color, "; ".join(parts)

        worst, foreign_present = None, False
        for c in clusters:
            if not c["confirmed"] or c["zone_idx"] is None:
                continue
            name = cfg.ZONES[c["zone_idx"]][0]
            if name not in cfg.BANNER_WARNINGS:
                continue
            if name == cfg.STOP_ZONE_NAME:
                foreign_present = True
            key = (c["zone_idx"], c["dist"])               # lower zone index = more severe; then nearer
            if worst is None or key < worst[0]:
                worst = (key, name, c)

        # STOP NOW hold: set instantly, cleared only after N scans in a row without a Foreign cluster.
        if foreign_present:
            self.stop_active, self.clear_count = True, 0
        elif self.stop_active:
            self.clear_count += 1
            if self.clear_count >= cfg.CLEAR_AFTER_SCANS:
                self.stop_active, self.clear_count = False, 0

        if self.stop_active and not foreign_present:
            text, color = cfg.BANNER_WARNINGS[cfg.STOP_ZONE_NAME]
            return text, color, f"Clearing… {self.clear_count}/{cfg.CLEAR_AFTER_SCANS} scans clear"

        if worst is None:
            text, color = cfg.BANNER_CLEAR
            return text, color, "No confirmed object in a Foreign or Caution Zone"

        (_, dist), name, c = worst
        text, color = cfg.BANNER_WARNINGS[name]
        return text, color, (f"{c['side']} side, {name} Zone, {dist:.2f} m from the train side "
                             f"({c['size']} points)")


# ---------- scenario state ----------
def rebuild_geometry(state, ctx):
    """Re-cast every ray from the current bodies. Cheap (about 2000 rays), so it runs on every edit."""
    objs = [as_object(b) for b in state["bodies"]]
    ray_sets, faults = build_geometry(ctx["units"], ctx["angles_deg"], objs, state["blocked_spec"])
    state["ray_sets"], state["faults"] = ray_sets, faults
    state["ray_count"] = sum(len(rs["ends"]) for rs in ray_sets)
    state["n_units"], state["n_rays"] = len(ray_sets), len(ctx["angles_deg"])
    state["rays_layer"] = None            # drawn lazily, only for the view that is on screen
    state["beams_layer"] = None
    state["dirty"] = False


def load_scenario(key, ctx):
    """Load a preset: fresh bodies, fresh filters. Stores the new state in ctx['state']."""
    sc = cfg.SCENARIOS[key]
    bodies = [body_from_object(world_object(spec), i + 1) for i, spec in enumerate(sc["objects"])]
    state = {"key": key, "bodies": bodies, "next_id": len(bodies) + 1,
             "selected": None, "drag": None, "tool": None,
             "dirty": False, "edited": False, "blocked_spec": sc["blocked_unit"],
             "tracker": Tracker(), "logic": BannerLogic(),
             "scan_count": 0, "points": [], "clusters": [],
             "banner": cfg.BANNER_CLEAR + ("Waiting for first scans…",), "last_text": None}
    ctx["state"] = state
    rebuild_geometry(state, ctx)
    ctx["paused"] = False
    ctx["next_scan_ms"] = ctx["sim_ms"]        # scan straight away

    print(f"\n=== Scenario {key}: {sc['name']} (expect {sc['expect']}) ===")
    for rs in state["ray_sets"]:
        u = rs["unit"]
        print(f"{u['label']}: {int(rs['hit_mask'].sum()):3d} ideal hits, {len(rs['noise_pts'])} injected noise")
    for u in state["faults"]:
        print(f"{u['label']}: BLOCKED, not scanning")
    print(f"Rays cast per scan: {state['ray_count']} ({state['n_units']} scanning units x {state['n_rays']})")
    return state


def run_scan(state, rng):
    """One full pipeline pass: noisy scan -> classify/cluster -> persistence -> banner."""
    points = take_scan(state["ray_sets"], rng)
    clusters = build_clusters(points)
    state["tracker"].update(clusters)
    text, color, reason = state["logic"].decide(clusters, state["faults"])

    state["scan_count"] += 1
    state["points"], state["clusters"] = points, clusters
    state["banner"] = (text, color, reason)

    n = state["scan_count"]
    if n == 1:
        sizes = sorted((c["size"] for c in clusters), reverse=True)
        print(f"Scan 1: {len(points)} points, cluster sizes {sizes}, "
              f"{sum(1 for s in sizes if s >= cfg.MIN_CLUSTER_POINTS)} pass the size filter")
    if text != state["last_text"]:
        print(f"Scan {n:3d}: {text} - {reason}")
        state["last_text"] = text
    if n == cfg.SETTLE_SCANS and not state["edited"]:      # the preset's expectation only applies until you edit
        expect = cfg.SCENARIOS[state["key"]]["expect"]
        verdict = "matches" if text == expect else "DOES NOT MATCH"
        print(f"Settled after {n} scans: {text} (expected {expect}) -> {verdict}")


# ---------- editor: mouse and keyboard ----------
def mark_edited(state):
    state["dirty"] = True
    state["edited"] = True


def find_body(state, bid):
    return next((b for b in state["bodies"] if b["id"] == bid), None)


def fmt_pos(b):
    return f"({b['centre'][0]:.2f}, {b['centre'][1]:.2f}) m"


def over_ui(pos, ctx):
    return pos[1] < cfg.BANNER_HEIGHT_PX or any(r.collidepoint(pos) for r in ctx["ui_rects"])


def drop_drag(state, why=""):
    d = state["drag"]
    if d is not None:
        b = find_body(state, d["id"])
        if b is not None:
            print(f"[mouse] DROP  {b['kind']} at {fmt_pos(b)}{why}")
        state["drag"] = None


def remove_body(state, bid):
    b = find_body(state, bid)
    if b is None:
        return
    state["bodies"].remove(b)
    if state["selected"] == bid:
        state["selected"] = None
    if state["drag"] and state["drag"]["id"] == bid:
        state["drag"] = None
    mark_edited(state)
    print(f"[edit] REMOVE {b['kind']} (id {bid}); {len(state['bodies'])} bodies left")


def on_mouse_down(ev, ctx):
    state, tr = ctx["state"], ctx["train_rect"]
    pos = ev.pos
    if over_ui(pos, ctx):
        print(f"[mouse] press at pixel {tuple(pos)}: on the banner or a panel, ignored")
        return
    mw = screen_to_world(pos, tr)
    hit = body_at(state["bodies"], pos, tr)

    if ev.button == 3:                                    # right-click removes
        if hit:
            remove_body(state, hit["id"])
        else:
            print(f"[mouse] right-click at pixel {tuple(pos)}: no body there")
        return
    if ev.button != 1:
        return

    if hit:                                               # grab, remembering where on the body we clicked
        state["selected"] = hit["id"]
        state["drag"] = {"id": hit["id"], "offset": hit["centre"] - mw}
        ctx["last_drag_print_ms"] = -1e9
        print(f"[mouse] GRAB  {hit['kind']} at {fmt_pos(hit)} (cursor {mw[0]:.2f}, {mw[1]:.2f} m)")
    elif state["tool"]:                                   # place the armed body and keep dragging it
        key = state["tool"]
        b = make_body(key, clamp_centre(mw, np.zeros(2), tr), state["next_id"])
        b["centre"] = clamp_centre(mw, body_half_extent(b), tr)
        state["next_id"] += 1
        state["bodies"].append(b)
        state["selected"] = b["id"]
        state["drag"] = {"id": b["id"], "offset": np.zeros(2)}
        state["tool"] = None
        ctx["last_drag_print_ms"] = -1e9
        mark_edited(state)
        print(f"[edit] PLACE  {b['kind']} at {fmt_pos(b)}; {len(state['bodies'])} bodies")
    else:
        state["selected"] = None
        print(f"[mouse] press at pixel {tuple(pos)} = ({mw[0]:.2f}, {mw[1]:.2f}) m: no body there "
              f"(arm one with P/B/O/N to place it)")


def on_mouse_motion(ev, ctx):
    state, tr = ctx["state"], ctx["train_rect"]
    d = state["drag"]
    if d is None:
        return
    if not ev.buttons[0]:                                 # button was released somewhere we did not see
        drop_drag(state, " (button no longer held)")
        return
    b = find_body(state, d["id"])
    if b is None:
        state["drag"] = None
        return
    new_c = clamp_centre(screen_to_world(ev.pos, tr) + d["offset"], body_half_extent(b), tr)
    if not np.allclose(new_c, b["centre"]):
        b["centre"] = new_c
        mark_edited(state)
        now = pygame.time.get_ticks()
        if now - ctx["last_drag_print_ms"] >= cfg.DRAG_PRINT_INTERVAL_MS:
            print(f"[mouse] DRAG  {b['kind']} -> {fmt_pos(b)}")
            ctx["last_drag_print_ms"] = now


def on_key_down(ev, ctx):
    state = ctx["state"]
    ch = ev.unicode.upper() if ev.unicode else ""
    if ev.key == pygame.K_SPACE:
        ctx["paused"] = not ctx["paused"]
        print("[sim] PAUSED" if ctx["paused"] else "[sim] RESUMED")
    elif ev.key in (pygame.K_DELETE, pygame.K_BACKSPACE):
        if state["selected"] is not None:
            remove_body(state, state["selected"])
        else:
            print("[edit] Delete pressed but nothing is selected")
    elif ev.key == pygame.K_ESCAPE:
        state["tool"], state["selected"] = None, None
        drop_drag(state)
    elif ev.key == pygame.K_v:
        ctx["view_mode"] = (ctx["view_mode"] + 1) % len(cfg.VIEW_MODES)
        print(f"View mode: {cfg.VIEW_MODES[ctx['view_mode']]}")
    elif ch == "X":
        n = len(state["bodies"])
        state["bodies"].clear()
        state["selected"], state["drag"] = None, None
        mark_edited(state)
        print(f"[edit] REMOVE ALL ({n} bodies)")
    elif ch in cfg.BODY_TYPES:
        state["tool"] = None if state["tool"] == ch else ch
        kind = cfg.BODY_TYPES[ch]["kind"]
        print(f"[edit] armed: {kind} - click an empty spot to place it" if state["tool"]
              else f"[edit] {kind} disarmed")
    elif ch.isdigit() and int(ch) in cfg.SCENARIOS:
        load_scenario(int(ch), ctx)                        # pressing the current number again resets it


def handle_event(ev, ctx):
    if ev.type == pygame.QUIT:
        ctx["running"] = False
    elif ev.type == pygame.KEYDOWN:
        on_key_down(ev, ctx)
    elif ev.type == pygame.MOUSEBUTTONDOWN:
        on_mouse_down(ev, ctx)
    elif ev.type == pygame.MOUSEMOTION:
        on_mouse_motion(ev, ctx)
    elif ev.type == pygame.MOUSEBUTTONUP and ev.button == 1:
        drop_drag(ctx["state"])


def advance(ctx, dt_ms, rng):
    """One frame of simulation: re-cast rays if bodies moved, then run any scans that are due."""
    state = ctx["state"]
    if state["dirty"]:
        rebuild_geometry(state, ctx)
    if ctx["paused"]:
        return
    ctx["sim_ms"] += min(dt_ms, cfg.MAX_FRAME_MS)
    period = 1000.0 / cfg.DETECTION_SCAN_HZ
    while ctx["sim_ms"] >= ctx["next_scan_ms"]:
        run_scan(state, rng)
        ctx["next_scan_ms"] += period


# ---------- drawing ----------
def draw_scene(screen, font, train_rect):
    screen.fill(cfg.BACKGROUND_COLOR)

    offset_px = 0
    for name, width_m, color in cfg.ZONES:
        w_px = m_to_px(width_m)
        top_rect = pygame.Rect(train_rect.left, train_rect.top - offset_px - w_px, train_rect.width, w_px)
        bottom_rect = pygame.Rect(train_rect.left, train_rect.bottom + offset_px, train_rect.width, w_px)

        for rect in (top_rect, bottom_rect):
            pygame.draw.rect(screen, color, rect)
            pygame.draw.rect(screen, cfg.BACKGROUND_COLOR, rect, 1)

        label = font.render(f"{name} ({width_m} m)", True, cfg.TEXT_COLOR)
        screen.blit(label, (top_rect.left + 8, top_rect.centery - label.get_height() // 2))
        screen.blit(label, (bottom_rect.left + 8, bottom_rect.centery - label.get_height() // 2))
        offset_px += w_px

    pygame.draw.rect(screen, cfg.TRAIN_COLOR, train_rect, border_radius=8)

    seg_len = cfg.TRAIN_LENGTH_M / cfg.NUM_SEGMENTS
    for i in range(1, cfg.NUM_SEGMENTS):
        x = train_rect.left + m_to_px(seg_len * i)
        pygame.draw.line(screen, cfg.SEGMENT_LINE_COLOR, (x, train_rect.top + 4), (x, train_rect.bottom - 4), 2)

    label = font.render("TRAIN (top view)", True, (30, 30, 30))
    screen.blit(label, label.get_rect(center=train_rect.center))


def side_tint(unit):
    return cfg.BEAM_TOP_RGB if unit["side"] == "Top" else cfg.BEAM_BOTTOM_RGB


def build_rays_layer(size, ray_sets, train_rect):
    """Clean view: very faint fans, drawn once per scenario."""
    layer = pygame.Surface(size, pygame.SRCALPHA)
    for rs in ray_sets:
        start = world_to_screen(rs["origin"][0], rs["origin"][1], train_rect)
        for end in rs["ends"]:
            pygame.draw.line(layer, cfg.RAY_COLOR, start, world_to_screen(end[0], end[1], train_rect))
    return layer


def build_beams_layer(size, ray_sets, train_rect):
    """Beams view: every ray to its first hit or max range, tinted by side, with endpoint dots."""
    layer = pygame.Surface(size, pygame.SRCALPHA)
    for rs in ray_sets:
        tint = side_tint(rs["unit"])
        start = world_to_screen(rs["origin"][0], rs["origin"][1], train_rect)
        for end, is_hit in zip(rs["ends"], rs["hit_mask"]):
            end_px = world_to_screen(end[0], end[1], train_rect)
            if is_hit:
                line_alpha, dot_alpha, dot_r = cfg.BEAM_HIT_ALPHA, cfg.BEAM_END_HIT_ALPHA, cfg.BEAM_END_HIT_RADIUS_PX
            else:
                line_alpha, dot_alpha, dot_r = cfg.BEAM_MISS_ALPHA, cfg.BEAM_END_MISS_ALPHA, cfg.BEAM_END_MISS_RADIUS_PX
            pygame.draw.line(layer, (*tint, line_alpha), start, end_px)
            pygame.draw.circle(layer, (*tint, dot_alpha), end_px, dot_r)
    return layer


def draw_sweep(screen, overlay, ray_sets, train_rect, now_s):
    """Sweep view: one bright beam per unit with a fading trail, phase-offset per unit."""
    overlay.fill((0, 0, 0, 0))
    trail_rays = int(round(cfg.SWEEP_TRAIL_DEG / cfg.LIDAR_ANGLE_STEP_DEG))
    for rs in ray_sets:
        u = rs["unit"]
        ends = rs["ends"]
        n = len(ends)
        phase = (now_s * cfg.SCAN_RATE_HZ + u["slot"] * cfg.SWEEP_PHASE_OFFSET) % 1.0
        head = min(int(phase * n), n - 1)
        tint = side_tint(u)
        start = world_to_screen(rs["origin"][0], rs["origin"][1], train_rect)

        for j in range(trail_rays, -1, -1):               # oldest first so the head lands on top
            idx = head - j
            if idx < 0:
                continue                                  # sweep restarts at -80 degrees, no wrap
            end_px = world_to_screen(ends[idx][0], ends[idx][1], train_rect)
            if j == 0:
                pygame.draw.line(overlay, (*tint, cfg.SWEEP_HEAD_ALPHA), start, end_px, cfg.SWEEP_HEAD_WIDTH_PX)
                pygame.draw.circle(overlay, cfg.SWEEP_TIP_COLOR, end_px, cfg.SWEEP_TIP_RADIUS_PX)
            else:
                alpha = int(cfg.SWEEP_TRAIL_START_ALPHA * (1.0 - j / (trail_rays + 1)))
                pygame.draw.line(overlay, (*tint, alpha), start, end_px)
    screen.blit(overlay, (0, 0))


BODY_COLORS = {"Person": cfg.PASSENGER_COLOR, "Bag": cfg.BAG_COLOR, "Box": cfg.BOX_COLOR}


def body_screen_rect(b, train_rect):
    """Drawn rectangle of a rect body, in pixels."""
    r = pygame.Rect(0, 0, m_to_px(2 * b["half"][0]), m_to_px(2 * b["half"][1]))
    r.center = world_to_screen(b["centre"][0], b["centre"][1], train_rect)
    return r


def draw_body(screen, b, train_rect):
    cx, cy = world_to_screen(b["centre"][0], b["centre"][1], train_rect)
    if b["shape"] == "circle":
        pygame.draw.circle(screen, BODY_COLORS[b["kind"]], (cx, cy), m_to_px(b["radius"]))
    elif b["shape"] == "rect":
        pygame.draw.rect(screen, BODY_COLORS[b["kind"]], body_screen_rect(b, train_rect))
    else:                                                  # noise: a small diamond, so it can be seen and grabbed
        r = cfg.NOISE_MARKER_RADIUS_PX
        pygame.draw.polygon(screen, cfg.NOISE_MARKER_COLOR, [(cx, cy - r), (cx + r, cy), (cx, cy + r), (cx - r, cy)])


def draw_outline(screen, b, train_rect, color, width, margin):
    """Outline 'margin' pixels outside the body's drawn shape."""
    cx, cy = world_to_screen(b["centre"][0], b["centre"][1], train_rect)
    if b["shape"] == "circle":
        pygame.draw.circle(screen, color, (cx, cy), m_to_px(b["radius"]) + margin, width)
    elif b["shape"] == "rect":
        pygame.draw.rect(screen, color, body_screen_rect(b, train_rect).inflate(2 * margin, 2 * margin), width)
    else:
        pygame.draw.circle(screen, color, (cx, cy), cfg.NOISE_MARKER_RADIUS_PX + margin, width)


def draw_bodies(screen, state, train_rect):
    for b in state["bodies"]:
        draw_body(screen, b, train_rect)


def draw_highlights(screen, state, train_rect, hover):
    """Hover and selection outlines. Drawn last so hit dots and rings cannot hide them."""
    if hover is not None and state["drag"] is None:        # thin outline at the full grab area
        draw_outline(screen, hover, train_rect, cfg.HOVER_OUTLINE_COLOR, 1, cfg.GRAB_PADDING_PX)
    sel = find_body(state, state["selected"]) if state["selected"] is not None else None
    if sel is not None:
        dragging = state["drag"] is not None
        color = cfg.DRAG_OUTLINE_COLOR if dragging else cfg.SELECT_OUTLINE_COLOR
        draw_outline(screen, sel, train_rect, color, cfg.SELECT_OUTLINE_PX + (1 if dragging else 0),
                     cfg.SELECT_OUTLINE_MARGIN_PX)


def draw_ghost(screen, tool_key, mouse_pos, train_rect):
    """Preview of the armed body under the cursor, where it would land."""
    b = make_body(tool_key, (0, 0), 0)
    b["centre"] = clamp_centre(screen_to_world(mouse_pos, train_rect), body_half_extent(b), train_rect)
    draw_outline(screen, b, train_rect, cfg.GHOST_OUTLINE_COLOR, 1, 0)


def draw_lidar_markers(screen, units, train_rect):
    size = cfg.LIDAR_MARKER_SIZE_PX
    for u in units:
        rect = pygame.Rect(0, 0, size, size)
        rect.center = world_to_screen(u["origin"][0], u["origin"][1], train_rect)
        pygame.draw.rect(screen, cfg.FAULT_LIDAR_COLOR if u["blocked"] else cfg.LIDAR_COLOR, rect)
        pygame.draw.rect(screen, cfg.BACKGROUND_COLOR, rect, 1)
        if u["blocked"]:
            pygame.draw.line(screen, cfg.FAULT_X_COLOR, rect.topleft, rect.bottomright, 2)
            pygame.draw.line(screen, cfg.FAULT_X_COLOR, rect.topright, rect.bottomleft, 2)


def draw_unit_labels(screen, units, train_rect, font):
    """T1-T3 / B1-B3, drawn on the train body just inside each marker."""
    half = cfg.LIDAR_MARKER_SIZE_PX // 2
    for u in units:
        cx, cy = world_to_screen(u["origin"][0], u["origin"][1], train_rect)
        text = font.render(u["label"], True, cfg.BEAM_LABEL_COLOR)
        if u["side"] == "Top":
            screen.blit(text, text.get_rect(midtop=(cx, cy + half + cfg.BEAM_LABEL_GAP_PX)))
        else:
            screen.blit(text, text.get_rect(midbottom=(cx, cy - half - cfg.BEAM_LABEL_GAP_PX)))


def draw_hits(screen, points, train_rect):
    """Zone colour for points that passed the size filter; grey for rejected ones."""
    for p in points:
        pos = world_to_screen(p["x"], p["y"], train_rect)
        zi = p.get("zone_idx")
        rejected = p.get("cluster_size", 0) < cfg.MIN_CLUSTER_POINTS or zi is None
        color = cfg.IGNORED_HIT_COLOR if rejected else cfg.HIT_COLORS[cfg.ZONES[zi][0]]
        pygame.draw.circle(screen, cfg.HIT_OUTLINE_COLOR, pos, cfg.HIT_RADIUS_PX + cfg.HIT_OUTLINE_PX)
        pygame.draw.circle(screen, color, pos, cfg.HIT_RADIUS_PX)


def draw_cluster_rings(screen, clusters, train_rect):
    """Ring around every cluster that passed the size filter: white = confirmed, grey = still pending."""
    for c in clusters:
        if c["size"] < cfg.MIN_CLUSTER_POINTS:
            continue
        color = cfg.CLUSTER_CONFIRMED_RING_COLOR if c["confirmed"] else cfg.CLUSTER_PENDING_RING_COLOR
        centre = world_to_screen(c["centroid"][0], c["centroid"][1], train_rect)
        radius = m_to_px(c["radius"]) + cfg.CLUSTER_RING_MARGIN_PX
        pygame.draw.circle(screen, color, centre, radius, cfg.CLUSTER_RING_WIDTH_PX)


def draw_legend(screen, font, active_key, edited=False):
    keys = list(cfg.SCENARIOS)
    title = f"Scenarios (press {min(keys)}-{max(keys)})"
    rows = [f"{k}  {cfg.SCENARIOS[k]['name']}" for k in keys]
    footer = "Expected: (edited, no preset)" if edited else f"Expected: {cfg.SCENARIOS[active_key]['expect']}"

    pad, gap = cfg.LEGEND_PADDING_PX, cfg.LEGEND_LINE_GAP_PX
    line_h = font.get_linesize() + gap
    lines = [title] + rows + [footer]
    width = max(font.size(t)[0] for t in lines) + 2 * pad
    height = line_h * len(lines) + 2 * pad

    panel = pygame.Surface((width, height), pygame.SRCALPHA)
    panel.fill(cfg.LEGEND_BG_COLOR)
    active_row = keys.index(active_key) + 1                # +1 because row 0 is the title
    pygame.draw.rect(panel, cfg.LEGEND_ACTIVE_COLOR, (0, pad + active_row * line_h - gap // 2, width, line_h))
    for i, text in enumerate(lines):
        panel.blit(font.render(text, True, cfg.TEXT_COLOR), (pad, pad + i * line_h))
    pos = (cfg.LEGEND_X_PX, cfg.BANNER_HEIGHT_PX + cfg.LEGEND_GAP_BELOW_BANNER_PX)
    screen.blit(panel, pos)
    return pygame.Rect(pos, panel.get_size())


def draw_info(screen, font, mode_name, state, paused=False):
    """Top-right corner: view mode, rays per scan, and what the filters are doing."""
    big = [c for c in state["clusters"] if c["size"] >= cfg.MIN_CLUSTER_POINTS]
    n_conf = sum(1 for c in big if c["confirmed"])
    lines = [f"View: {mode_name}  (V to change)",
             f"Rays cast: {state['ray_count']}",
             f"({state['n_units']} units x {state['n_rays']} rays, {cfg.LIDAR_ANGLE_STEP_DEG:g} deg step)",
             f"Scan {state['scan_count']} at {cfg.DETECTION_SCAN_HZ:g} Hz, noise σ {cfg.RANGE_NOISE_SIGMA_M:g} m",
             f"Clusters: {n_conf} confirmed, {len(big) - n_conf} pending, "
             f"{len(state['clusters']) - len(big)} rejected"]
    if paused:
        lines.append("PAUSED (Space to resume)")
    pad = cfg.INFO_PADDING_PX
    line_h = font.get_linesize() + 2
    width = max(font.size(t)[0] for t in lines) + 2 * pad
    height = line_h * len(lines) + 2 * pad
    panel = pygame.Surface((width, height), pygame.SRCALPHA)
    panel.fill(cfg.INFO_BG_COLOR)
    for i, text in enumerate(lines):
        panel.blit(font.render(text, True, cfg.TEXT_COLOR), (pad, pad + i * line_h))
    x = cfg.WINDOW_WIDTH_PX - cfg.INFO_MARGIN_PX - width
    y = cfg.BANNER_HEIGHT_PX + cfg.INFO_MARGIN_PX
    screen.blit(panel, (x, y))
    return pygame.Rect(x, y, width, height)


def draw_controls(screen, font, state):
    """Bottom-left: the exact controls, plus body count, armed tool and selection."""
    tool = cfg.BODY_TYPES[state['tool']]['kind'] if state['tool'] else 'none'
    sel = find_body(state, state['selected']) if state['selected'] is not None else None
    lines = ['CONTROLS',
             'P/B/O/N: arm Person/Bag/Box/Noise',
             'Click empty spot: place armed body',
             'Left-drag a body: move it',
             'Right-click / Del: remove body',
             'X: remove all    Space: pause',
             'V: view    1-7: load scenario',
             'Esc: disarm / deselect',
             f"Bodies: {len(state['bodies'])}   Armed: {tool}",
             f"Selected: {sel['kind'] if sel else 'none'}"]
    pad = cfg.LEGEND_PADDING_PX
    line_h = font.get_linesize() + cfg.LEGEND_LINE_GAP_PX
    width = max(font.size(t)[0] for t in lines) + 2 * pad
    height = line_h * len(lines) + 2 * pad
    panel = pygame.Surface((width, height), pygame.SRCALPHA)
    panel.fill(cfg.LEGEND_BG_COLOR)
    for i, text in enumerate(lines):
        panel.blit(font.render(text, True, cfg.TEXT_COLOR), (pad, pad + i * line_h))
    pos = (cfg.CONTROLS_X_PX, cfg.WINDOW_HEIGHT_PX - cfg.CONTROLS_BOTTOM_MARGIN_PX - height)
    screen.blit(panel, pos)
    return pygame.Rect(pos, (width, height))


def get_layer(state, name, ctx):
    """Faint-fan and beam layers are drawn the first time they are needed after a change."""
    if state[name] is None:
        build = build_rays_layer if name == "rays_layer" else build_beams_layer
        state[name] = build(ctx["screen"].get_size(), state["ray_sets"], ctx["train_rect"])
    return state[name]


def draw_banner(screen, title_font, detail_font, text, color, reason):
    pygame.draw.rect(screen, color, (0, 0, cfg.WINDOW_WIDTH_PX, cfg.BANNER_HEIGHT_PX))
    title = title_font.render(text, True, cfg.BANNER_TEXT_COLOR)
    detail = detail_font.render(reason, True, cfg.BANNER_TEXT_COLOR)
    gap = 2  # pixels
    y = (cfg.BANNER_HEIGHT_PX - (title.get_height() + gap + detail.get_height())) // 2
    cx = cfg.WINDOW_WIDTH_PX // 2
    screen.blit(title, title.get_rect(midtop=(cx, y)))
    screen.blit(detail, detail.get_rect(midtop=(cx, y + title.get_height() + gap)))


def make_context(screen):
    """Everything the event handlers and the simulation clock share."""
    half = cfg.LIDAR_FAN_HALF_ANGLE_DEG
    n_rays = int(round(2 * half / cfg.LIDAR_ANGLE_STEP_DEG)) + 1
    return {"screen": screen, "train_rect": get_train_rect(), "units": build_units(),
            "angles_deg": np.linspace(-half, half, n_rays),
            "view_mode": cfg.DEFAULT_VIEW_MODE, "paused": False, "running": True,
            "sim_ms": 0.0, "next_scan_ms": 0.0, "last_drag_print_ms": -1e9,
            "ui_rects": [], "state": None}


def main():
    pygame.init()
    screen = pygame.display.set_mode((cfg.WINDOW_WIDTH_PX, cfg.WINDOW_HEIGHT_PX))
    pygame.display.set_caption("LiDAR Clearance System Simulator")
    font = pygame.font.SysFont("arial", 18)
    legend_font = pygame.font.SysFont("arial", cfg.LEGEND_FONT_PX)
    info_font = pygame.font.SysFont("arial", cfg.INFO_FONT_PX)
    label_font = pygame.font.SysFont("arial", cfg.BEAM_LABEL_FONT_PX, bold=True)
    title_font = pygame.font.SysFont("arial", cfg.BANNER_TITLE_FONT_PX, bold=True)
    detail_font = pygame.font.SysFont("arial", cfg.BANNER_DETAIL_FONT_PX)
    clock = pygame.time.Clock()
    sweep_overlay = pygame.Surface(screen.get_size(), pygame.SRCALPHA)
    rng = np.random.default_rng(cfg.NOISE_SEED)

    ctx = make_context(screen)
    train_rect, units = ctx["train_rect"], ctx["units"]
    print(f"Rays per unit: {len(ctx['angles_deg'])}")
    load_scenario(cfg.START_SCENARIO, ctx)

    while ctx["running"]:
        dt_ms = clock.tick(cfg.FPS)
        for event in pygame.event.get():
            handle_event(event, ctx)
        advance(ctx, dt_ms, rng)

        state = ctx["state"]
        mode_name = cfg.VIEW_MODES[ctx["view_mode"]]
        mouse = pygame.mouse.get_pos()
        hover = None if over_ui(mouse, ctx) else body_at(state["bodies"], mouse, train_rect)

        draw_scene(screen, font, train_rect)
        if mode_name == "Clean":
            screen.blit(get_layer(state, "rays_layer", ctx), (0, 0))
        elif mode_name == "Beams":
            screen.blit(get_layer(state, "beams_layer", ctx), (0, 0))
        elif mode_name == "Sweep":
            draw_sweep(screen, sweep_overlay, state["ray_sets"], train_rect, ctx["sim_ms"] / 1000.0)

        draw_bodies(screen, state, train_rect)
        draw_hits(screen, state["points"], train_rect)
        draw_cluster_rings(screen, state["clusters"], train_rect)
        draw_highlights(screen, state, train_rect, hover)
        draw_lidar_markers(screen, units, train_rect)
        if mode_name == "Beams":
            draw_unit_labels(screen, units, train_rect, label_font)
        if state["tool"] and not over_ui(mouse, ctx):
            draw_ghost(screen, state["tool"], mouse, train_rect)
        ctx["ui_rects"] = [draw_legend(screen, legend_font, state["key"], state["edited"]),
                           draw_info(screen, info_font, mode_name, state, ctx["paused"]),
                           draw_controls(screen, legend_font, state)]
        draw_banner(screen, title_font, detail_font, *state["banner"])   # last, so it covers the top rays

        pygame.display.flip()

    pygame.quit()


if __name__ == "__main__":
    main()