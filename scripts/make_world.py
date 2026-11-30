#!/usr/bin/env python3
"""Make the Gazebo world (SDF) of a maze from its scenario file, so the two always match.

    config/mazes/<maze>.yaml  (rooms, doors, switches, exit, robot starts)  ->  worlds/<maze>.sdf

What it builds:
  - a floor under all rooms
  - walls (0.2 m thick, 1.2 m high) on every room edge: one wall where two rooms touch (centered
    on the shared edge), an outer wall where a room has no neighbor (just outside its bounds)
  - an opening in the wall for every door, `width_m` wide (default 1.6 m)
  - a lift gate in the opening of every door that needs a switch; scripts/switch_manager.py
    commands it on the Gazebo topic /maze/door/<ID>/position. A door with `requires: []` is an
    open passage with no gate.
  - a colored pad for every switch (a latch pad has a white center), a start marker for every
    robot, and the exit marker
Before writing, it checks the layout: rooms don't overlap, every door is on the wall between its
two rooms, switches/exit/starts are inside one room, clear of the walls and of the doorways.

Usage (from the repository root; use the system python3):
    python3 scripts/make_world.py config/mazes/e1_basic.yaml              # writes scenario.world
    python3 scripts/make_world.py config/mazes/*.yaml                     # every maze
    python3 scripts/make_world.py --check config/mazes/*.yaml             # only check the layouts
    python3 scripts/make_world.py --png docs/mazes config/mazes/*.yaml    # also draw top views
    python3 scripts/make_world.py --selftest                              # no Gazebo needed
Edit the scenario and run this again; don't edit a generated world by hand.
"""
import math
import sys
from pathlib import Path

import yaml

import world_state

WALL_T = 0.2              # wall thickness (m)
WALL_H = 1.2              # wall height (m)
DOOR_GAP = 1.6            # default width of a door opening (m); a door's `width_m` overrides it
PANEL_MARGIN = 0.1        # the gate panel is this much narrower than the opening
PANEL_T = 0.16            # gate panel thickness (m); height = WALL_H
PANEL_MASS = 10.0
PAD_WALL_CLEAR = 0.8      # a switch pad's center is at least this far from its room's walls
EXIT_WALL_CLEAR = 0.9     # robots park on a 0.6 m circle around the exit
START_WALL_CLEAR = 0.5
DOOR_CLEAR = 1.3          # pads, the exit and starts stay this far from every door center ...
GOAL_CLEAR = 0.9          # ... and from the executor's CROSS goals (0.9 m either side of a door)
CROSS_GOAL_M = 0.9        # scripts/executor.py CROSS_BEYOND_M / CROSS_STAGING_M
SPACING = 0.8             # minimum distance between two pads / two starts
HOLD_PAD_BACK = 1.4       # a hold pad is at least this far from the wall of a door it opens
EPS = 1e-6

COLORS = {"red": (0.95, 0.10, 0.10), "blue": (0.10, 0.25, 0.95), "green": (0.10, 0.75, 0.20),
          "yellow": (0.95, 0.85, 0.10)}
WALL_RGB, DIVIDER_RGB, FLOOR_RGB = (0.32, 0.36, 0.40), (0.40, 0.44, 0.48), (0.68, 0.70, 0.72)
GATE_RGB, EXIT_RGB = (0.85, 0.66, 0.20), (0.10, 0.85, 0.22)


# ------------------------------------------------------------------ geometry --

def close(a, b):
    return abs(a - b) < EPS


def gap_of(door):
    """Width of the door's opening in the wall (m)."""
    return float(door.get("width_m", DOOR_GAP))


def door_line(door, rooms_by_id):
    """("x", X) if the door is in a north-south wall at x = X, ("y", Y) for an east-west wall,
    or None if its two rooms share no wall that has room for the door's opening."""
    (ax0, ay0, ax1, ay1), (bx0, by0, bx1, by1) = (rooms_by_id[r]["bounds"] for r in door["connects"])
    x, y = door["pose"][0], door["pose"][1]
    candidates = [
        # (axis, the shared wall line or None, overlap of the two rooms along the wall, door position across, along)
        ("x", ax1 if close(ax1, bx0) else ax0 if close(ax0, bx1) else None,
         (max(ay0, by0), min(ay1, by1)), x, y),
        ("y", ay1 if close(ay1, by0) else ay0 if close(ay0, by1) else None,
         (max(ax0, bx0), min(ax1, bx1)), y, x),
    ]
    for axis, line, (lo, hi), across, along in candidates:
        if line is not None and close(across, line) \
                and lo - EPS <= along - gap_of(door) / 2 and along + gap_of(door) / 2 <= hi + EPS:
            return axis, line
    return None


def wall_pieces(sc):
    """Wall boxes: [(cx, cy, size_x, size_y, kind)], kind "outer" or "divider", door openings cut out."""
    rooms = [r["bounds"] for r in sc["rooms"]]
    rooms_by_id = {r["id"]: r for r in sc["rooms"]}
    boxes = []
    for axis in ("x", "y"):
        lo, hi, s0, s1 = (0, 2, 1, 3) if axis == "x" else (1, 3, 0, 2)
        gaps_on = {}
        for d in sc["doors"]:
            where = door_line(d, rooms_by_id)
            if where and where[0] == axis:
                gaps_on.setdefault(round(where[1], 6), []).append((d["pose"][1 if axis == "x" else 0], gap_of(d)))
        for line in sorted({b[lo] for b in rooms} | {b[hi] for b in rooms}):
            below = [b for b in rooms if close(b[hi], line)]    # rooms west/south of the line
            above = [b for b in rooms if close(b[lo], line)]    # rooms east/north of the line
            cuts = sorted({b[s0] for b in below + above} | {b[s1] for b in below + above})
            runs = []                                           # [start, end, offset]
            for a, c in zip(cuts, cuts[1:]):
                mid = (a + c) / 2
                low = any(b[s0] <= mid <= b[s1] for b in below)
                high = any(b[s0] <= mid <= b[s1] for b in above)
                if not (low or high):
                    continue
                offset = 0.0 if low and high else (WALL_T / 2 if low else -WALL_T / 2)
                if runs and close(runs[-1][1], a) and runs[-1][2] == offset:
                    runs[-1][1] = c
                else:
                    runs.append([a, c, offset])
            for a, c, offset in runs:
                if offset:                                      # outer wall: also close the corners
                    a, c = a - WALL_T, c + WALL_T
                spans = [(a, c)]
                for g, width in gaps_on.get(round(line, 6), []):
                    spans = [piece for s, e in spans
                             for piece in ((s, min(e, g - width / 2)), (max(s, g + width / 2), e))
                             if piece[1] - piece[0] > EPS]
                for s, e in spans:
                    pos, mid, length = line + offset, (s + e) / 2, e - s
                    kind = "divider" if offset == 0.0 else "outer"
                    boxes.append((pos, mid, WALL_T, length, kind) if axis == "x"
                                 else (mid, pos, length, WALL_T, kind))
    return boxes


def cross_goals(sc):
    """The executor's CROSS waiting/goal points: CROSS_GOAL_M either side of every door center."""
    rooms_by_id = {r["id"]: r for r in sc["rooms"]}
    points = []
    for d in sc["doors"]:
        where = door_line(d, rooms_by_id)
        if where:
            nx, ny = (1.0, 0.0) if where[0] == "x" else (0.0, 1.0)
            x, y = d["pose"][0], d["pose"][1]
            points += [(d["id"], (x + nx * CROSS_GOAL_M, y + ny * CROSS_GOAL_M)),
                       (d["id"], (x - nx * CROSS_GOAL_M, y - ny * CROSS_GOAL_M))]
    return points


def check_layout(sc):
    """Problems that would make the maze unusable in Gazebo or confuse the world state; [] = fine."""
    problems = list(world_state.check_scenario(sc))
    rooms = sc.get("rooms") or []
    rooms_by_id = {r["id"]: r for r in rooms}
    for i, a in enumerate(rooms):
        ax0, ay0, ax1, ay1 = a["bounds"]
        if ax1 - ax0 < 2.5 or ay1 - ay0 < 2.5:
            problems.append(f"room {a['id']} is smaller than 2.5 m x 2.5 m")
        for b in rooms[i + 1:]:
            bx0, by0, bx1, by1 = b["bounds"]
            if min(ax1, bx1) - max(ax0, bx0) > EPS and min(ay1, by1) - max(ay0, by0) > EPS:
                problems.append(f"rooms {a['id']} and {b['id']} overlap")
    if problems:
        return problems                      # the checks below need valid rooms and doors

    for d in sc["doors"]:
        if door_line(d, rooms_by_id) is None:
            problems.append(f"door {d['id']} at {d['pose'][:2]} is not on the wall between {d['connects']}, "
                            f"or its {gap_of(d)} m opening does not fit in that wall")
        missing = [s for s in d.get("requires", []) if s not in {sw["id"] for sw in sc["switches"]}]
        if missing:
            problems.append(f"door {d['id']} requires unknown switches {missing}")
    if problems:
        return problems

    def wall_clearance(xy):
        room = rooms_by_id[world_state.room_of(xy, rooms)]
        x0, y0, x1, y1 = room["bounds"]
        return room["id"], min(xy[0] - x0, x1 - xy[0], xy[1] - y0, y1 - xy[1])

    things = ([(f"switch {s['id']}", s["pose"][:2], PAD_WALL_CLEAR) for s in sc["switches"]]
              + [("the exit", sc["exit"]["pose"][:2], EXIT_WALL_CLEAR)]
              + [(f"start of {r['id']}", r["start_pose"][:2], START_WALL_CLEAR) for r in sc["robots"]])
    goals = cross_goals(sc)
    for name, xy, wall_clear in things:
        if world_state.room_of(xy, rooms) is None:
            problems.append(f"{name} at {xy} is in no room")
            continue
        room_id, clearance = wall_clearance(xy)
        if clearance < wall_clear - EPS:
            problems.append(f"{name} is {clearance:.2f} m from a wall of room {room_id} (min {wall_clear} m)")
        for d in sc["doors"]:
            gap = math.dist(xy, d["pose"][:2])
            if gap < DOOR_CLEAR - EPS:
                problems.append(f"{name} is {gap:.2f} m from door {d['id']} (min {DOOR_CLEAR} m)")
        for door_id, g in goals:
            gap = math.dist(xy, g)
            if gap < GOAL_CLEAR - EPS:
                problems.append(f"{name} is {gap:.2f} m from a CROSS:{door_id} goal at "
                                f"({g[0]:.2f}, {g[1]:.2f}) (min {GOAL_CLEAR} m)")
    # A robot that leaves a hold pad usually crosses the door next. Too close to the door's wall, it
    # meets the opening at a steep angle, Nav2 cuts the corner, and the robot clips the door frame
    # (its odometry is then off for the rest of the run).
    switches_by_id = {s["id"]: s for s in sc["switches"]}
    for d in sc["doors"]:
        axis, line = door_line(d, rooms_by_id)
        for sid in d.get("requires", []):
            sw = switches_by_id[sid]
            across = abs(sw["pose"][0 if axis == "x" else 1] - line)
            if sw["mode"] == "hold" and across < HOLD_PAD_BACK - EPS:
                problems.append(f"hold switch {sid} is {across:.2f} m from door {d['id']}'s wall "
                                f"(min {HOLD_PAD_BACK} m, so the holder can cross straight on)")
    for group in ([(s["id"], s["pose"]) for s in sc["switches"]],
                  [(r["id"], r["start_pose"]) for r in sc["robots"]]):
        for i, (a, pa) in enumerate(group):
            for b, pb in group[i + 1:]:
                if math.dist(pa[:2], pb[:2]) < SPACING - EPS:
                    problems.append(f"{a} and {b} are closer than {SPACING} m")
    colors = {c for r in sc["robots"] for c in r["colors"]}
    for s in sc["switches"]:
        if s["color"] not in colors:
            problems.append(f"no robot can press switch {s['id']} ({s['color']})")
        if s["color"] not in COLORS:
            problems.append(f"switch {s['id']}: color {s['color']} has no pad color (add it to COLORS)")
    ids = [x["id"] for key in ("rooms", "robots", "switches", "doors") for x in sc[key]]
    if len(ids) != len(set(ids)):
        problems.append("ids must be unique across rooms, robots, switches and doors")
    return problems


# ---------------------------------------------------------------------- SDF --

def rgb(c):
    return " ".join(f"{v:.2f}" for v in c)


def material(c):
    return f"<material><ambient>{rgb(c)} 1</ambient><diffuse>{rgb(c)} 1</diffuse></material>"


def box_model(name, x, y, sx, sy, color):
    size = f"{sx:.3f} {sy:.3f} {WALL_H}"
    return f"""    <model name="{name}">
      <static>true</static><pose>{x:.3f} {y:.3f} {WALL_H / 2} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>{size}</size></box></geometry>{material(color)}</visual>
      </link>
    </model>"""


def disc_model(name, x, y, radius, color, z=0.02, length=0.04, center=None):
    visuals = (f'<visual name="visual"><geometry><cylinder><radius>{radius}</radius><length>{length}</length>'
               f'</cylinder></geometry>{material(color)}</visual>')
    if center:                                   # latch pad: white center
        visuals += (f'<visual name="center"><pose>0 0 0.002 0 0 0</pose><geometry><cylinder><radius>{radius * 0.4:.3f}'
                    f'</radius><length>{length}</length></cylinder></geometry>{material(center)}</visual>')
    return f"""    <model name="{name}">
      <static>true</static><pose>{x:.3f} {y:.3f} {z} 0 0 0</pose>
      <link name="link">{visuals}</link>
    </model>"""


def gate_model(door, axis):
    """A lift gate (prismatic joint, position-controlled) in the door's opening."""
    panel_w = gap_of(door) - PANEL_MARGIN
    sx, sy = (PANEL_T, panel_w) if axis == "x" else (panel_w, PANEL_T)
    sz, m = WALL_H, PANEL_MASS
    ixx, iyy, izz = m / 12 * (sy ** 2 + sz ** 2), m / 12 * (sx ** 2 + sz ** 2), m / 12 * (sx ** 2 + sy ** 2)
    size = f"{sx} {sy} {sz}"
    did, lo, up = door["id"], door["closed_joint_position_m"], door["open_joint_position_m"]
    return f"""    <model name="door_{did}">
      <pose>{door['pose'][0]:.3f} {door['pose'][1]:.3f} 0 0 0 0</pose>
      <link name="panel">
        <gravity>false</gravity>  <!-- so the position controller reaches the commanded height -->
        <pose>0 0 {sz / 2} 0 0 0</pose>
        <inertial>
          <mass>{m}</mass>
          <inertia><ixx>{ixx:.4f}</ixx><iyy>{iyy:.4f}</iyy><izz>{izz:.4f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name="panel_collision"><geometry><box><size>{size}</size></box></geometry></collision>
        <visual name="panel_visual"><geometry><box><size>{size}</size></box></geometry>{material(GATE_RGB)}</visual>
      </link>
      <joint name="{did}_lift" type="prismatic">
        <parent>world</parent>
        <child>panel</child>
        <axis>
          <xyz>0 0 1</xyz>
          <limit><lower>{min(lo, up)}</lower><upper>{max(lo, up)}</upper><effort>200</effort><velocity>1.0</velocity></limit>
          <dynamics><damping>20</damping></dynamics>
        </axis>
      </joint>
      <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
        <joint_name>{did}_lift</joint_name>
        <topic>/maze/door/{did}/position</topic>
        <p_gain>100</p_gain>
        <i_gain>0</i_gain>
        <d_gain>10</d_gain>
        <cmd_min>-200</cmd_min>
        <cmd_max>200</cmd_max>
      </plugin>
    </model>"""


def robot_rgb(colors):
    known = [COLORS[c] for c in colors if c in COLORS] or [(0.5, 0.5, 0.5)]
    return tuple(sum(c[i] for c in known) / len(known) for i in range(3))


def make_sdf(sc, source=""):
    rooms_by_id = {r["id"]: r for r in sc["rooms"]}
    x0 = min(r["bounds"][0] for r in sc["rooms"]) - WALL_T
    y0 = min(r["bounds"][1] for r in sc["rooms"]) - WALL_T
    x1 = max(r["bounds"][2] for r in sc["rooms"]) + WALL_T
    y1 = max(r["bounds"][3] for r in sc["rooms"]) + WALL_T
    radius = sc["scenario"].get("on_pad_radius_m", 0.30)
    parts = [f"""    <!-- Floor -->
    <model name="maze_floor">
      <static>true</static>
      <pose>{(x0 + x1) / 2:.3f} {(y0 + y1) / 2:.3f} -0.06 0 0 0</pose>
      <link name="floor_link">
        <collision name="floor_collision"><geometry><box><size>{x1 - x0:.3f} {y1 - y0:.3f} 0.12</size></box></geometry></collision>
        <visual name="floor_visual"><geometry><box><size>{x1 - x0:.3f} {y1 - y0:.3f} 0.12</size></box></geometry>{material(FLOOR_RGB)}</visual>
      </link>
    </model>""", f"    <!-- Walls: {WALL_T} m thick, {WALL_H} m high; an opening of width_m (default {DOOR_GAP} m) per door -->"]
    for i, (x, y, sx, sy, kind) in enumerate(wall_pieces(sc), 1):
        parts.append(box_model(f"wall_{i}", x, y, sx, sy, WALL_RGB if kind == "outer" else DIVIDER_RGB))
    parts.append("    <!-- Lift gates: joint position closed_joint_position_m = closed, open_joint_position_m = open -->")
    for d in sorted(sc["doors"], key=lambda d: world_state.id_key(d["id"])):
        if d.get("requires"):
            parts.append(gate_model(d, door_line(d, rooms_by_id)[0]))
        else:
            parts.append(f"    <!-- {d['id']}: open passage (no switch), no gate -->")
    parts.append("    <!-- Visual-only markers (no collision). Switch occupancy is detected by scripts/switch_manager.py. -->")
    for r in sc["robots"]:
        parts.append(disc_model(f"start_{r['id']}", r["start_pose"][0], r["start_pose"][1], 0.32,
                                robot_rgb(r["colors"]), z=0.01, length=0.02))
    for s in sc["switches"]:
        parts.append(disc_model(f"switch_{s['id']}", s["pose"][0], s["pose"][1], radius, COLORS[s["color"]],
                                center=(0.95, 0.95, 0.95) if s["mode"] == "latch" else None))
    parts.append(disc_model("exit_marker", sc["exit"]["pose"][0], sc["exit"]["pose"][1], 0.45, EXIT_RGB))

    gates = ", ".join(f"{d['id']} on /maze/door/{d['id']}/position" for d in sc["doors"] if d.get("requires"))
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <!-- GENERATED by scripts/make_world.py from {source or 'a scenario file'}: edit the scenario and
       run the script again instead of editing this file.
       {sc['scenario'].get('id')}: {sc['scenario'].get('description', '')}
       Gates: {gates or 'none'} (closed/open joint positions from the scenario). -->
  <world name="{sc['scenario']['gz_world_name']}">
    <gravity>0 0 -9.8</gravity>
    <physics name="default_physics" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <!-- Sensors and IMU systems, so spawned robots publish LiDAR and IMU data. -->
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 8 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -1</direction>
    </light>

{chr(10).join(parts)}
  </world>
</sdf>
"""


# ------------------------------------------------------------------ top view --

def draw_png(sc, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle

    rooms_by_id = {r["id"]: r for r in sc["rooms"]}
    fig, ax = plt.subplots(figsize=(7, 6))
    for r in sc["rooms"]:
        x0, y0, x1, y1 = r["bounds"]
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="#eef0f2", zorder=0))
        ax.text(x0 + 0.15, y1 - 0.15, f"room {r['id']}", va="top", fontsize=9, color="#555")
    for x, y, sx, sy, kind in wall_pieces(sc):
        ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, color="#4a525a", zorder=2))
    for d in sc["doors"]:
        axis, _ = door_line(d, rooms_by_id)
        x, y = d["pose"][0], d["pose"][1]
        if d.get("requires"):
            panel_w = gap_of(d) - PANEL_MARGIN
            sx, sy = (PANEL_T, panel_w) if axis == "x" else (panel_w, PANEL_T)
            ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, color="#d9a933", zorder=3))
            rule = f"{d['logic']} {', '.join(d['requires'])}"
        else:
            rule = "passage"
        if axis == "x":                          # north-south wall: label east of the opening's top end
            ax.text(x + 0.15, y + 0.95, f"{d['id']}\n{rule}", fontsize=8, color="#7a5a00", zorder=5)
        else:                                    # east-west wall: label just south of the opening
            ax.text(x, y - 0.2, f"{d['id']}\n{rule}", ha="center", va="top", fontsize=8, color="#7a5a00",
                    zorder=5)
    for s in sc["switches"]:
        x, y = s["pose"][0], s["pose"][1]
        ax.add_patch(Circle((x, y), 0.3, color=COLORS[s["color"]], zorder=4))
        if s["mode"] == "latch":
            ax.add_patch(Circle((x, y), 0.12, color="white", zorder=5))
        ax.text(x, y - 0.45, f"{s['id']} {s['mode']}", ha="center", va="top", fontsize=8, zorder=5)
    ex, ey = sc["exit"]["pose"][0], sc["exit"]["pose"][1]
    ax.add_patch(Circle((ex, ey), 0.45, color="#1ab83a", zorder=4))
    ax.text(ex, ey, "EXIT", ha="center", va="center", fontsize=8, color="white", weight="bold", zorder=5)
    for r in sc["robots"]:
        x, y = r["start_pose"][0], r["start_pose"][1]
        ax.add_patch(Circle((x, y), 0.25, color=robot_rgb(r["colors"]), zorder=4))
        ax.text(x, y - 0.3, f"{r['id']} ({'+'.join(r['colors'])})", ha="center", va="top", fontsize=7,
                zorder=5)
    xs = [v for r in sc["rooms"] for v in (r["bounds"][0], r["bounds"][2])]
    ys = [v for r in sc["rooms"] for v in (r["bounds"][1], r["bounds"][3])]
    ax.set_xlim(min(xs) - 0.5, max(xs) + 0.5)
    ax.set_ylim(min(ys) - 0.5, max(ys) + 0.5)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m), east")
    ax.set_ylabel("y (m), north")
    ax.set_title(f"{sc['scenario']['id']}: {sc['scenario'].get('description', '')}", fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


# ------------------------------------------------------- self-test (no Gazebo) --

def selftest():
    dev = {
        "scenario": {"id": "dev", "gz_world_name": "escape_maze", "on_pad_radius_m": 0.30},
        "rooms": world_state.TEST_SCENARIO["rooms"],
        "robots": [{"id": "robot1", "colors": ["red"], "start_pose": [-4.8, -0.65, 0.0]},
                   {"id": "robot2", "colors": ["blue"], "start_pose": [-4.8, 0.65, 0.0]}],
        "switches": world_state.TEST_SCENARIO["switches"],
        "doors": [{**world_state.TEST_SCENARIO["doors"][0], "closed_joint_position_m": 0.0,
                   "open_joint_position_m": 1.3}],
        "exit": world_state.TEST_SCENARIO["exit"],
    }
    bad = 0

    def check(name, got, want):
        nonlocal bad
        ok = got == want
        bad += not ok
        print(f"  {'PASS' if ok else 'FAIL'}  {name}" + ("" if ok else f"\n        got {got}\n        want {want}"))

    walls = sorted((round(x, 3), round(y, 3), round(sx, 3), round(sy, 3), k) for x, y, sx, sy, k in wall_pieces(dev))
    # The hand-made worlds/escape_maze.sdf: the divider pieces at x = 0 are 1.7 m long, centered at y = -/+1.65.
    check("development maze: divider with a 1.6 m opening at D1, as in worlds/escape_maze.sdf",
          [w for w in walls if w[4] == "divider"],
          [(0.0, -1.65, 0.2, 1.7, "divider"), (0.0, 1.65, 0.2, 1.7, "divider")])
    check("development maze: 4 outer walls just outside the room bounds",
          sorted(w[:2] for w in walls if w[4] == "outer"), [(-6.1, 0.0), (0.0, -2.6), (0.0, 2.6), (6.1, 0.0)])
    check("development maze: layout is fine (S1 sits 1.1 m from the divider, so relax the pad rule)",
          [p for p in check_layout(dev) if "from a wall" not in p and "from door" not in p], [])
    moved = {**dev, "doors": [{**dev["doors"][0], "pose": [0.5, 0.0, 0.0]}]}
    check("a door off the shared wall is reported",
          any("not on the wall" in p for p in check_layout(moved)), True)
    tight = {**dev, "doors": [{**dev["doors"][0], "pose": [0.0, 2.0, 0.0]}]}
    check("a door whose opening doesn't fit in the wall is reported",
          any("not on the wall" in p for p in check_layout(tight)), True)
    l_shape = {**dev, "rooms": [{"id": "1,1", "bounds": [-5, 0, 0, 4]}, {"id": "1,2", "bounds": [0, 0, 5, 4]},
                                {"id": "2,2", "bounds": [0, -4, 5, 0]}],
               "doors": [{**dev["doors"][0], "pose": [0.0, 2.0, 0.0]},
                         {**dev["doors"][0], "id": "D2", "pose": [2.5, 0.0, 0.0], "connects": ["1,2", "2,2"]}]}
    lw = wall_pieces(l_shape)
    check("L-shaped maze: the outer wall west of room 2,2 is outside it (x = -0.1)",
          any(close(x, -0.1) and k == "outer" and sy > 3.9 for x, y, sx, sy, k in lw), True)
    check("L-shaped maze: D2 is an opening in the east-west divider at y = 0",
          sorted((round(x, 2), round(sx, 2)) for x, y, sx, sy, k in lw if k == "divider" and close(y, 0.0)),
          [(0.85, 1.7), (4.15, 1.7)])
    for f in sorted((Path(__file__).resolve().parent.parent / "config" / "mazes").glob("*.yaml")):
        check(f"config/mazes/{f.name}: layout is fine", check_layout(yaml.safe_load(f.read_text())), [])
    print("ALL PASS" if bad == 0 else f"{bad} FAILED")
    return bad == 0


def main(argv):
    if argv == ["--selftest"]:
        return 0 if selftest() else 1
    check_only, png_dir, files = False, None, []
    args = iter(argv)
    for a in args:
        if a == "--check":
            check_only = True
        elif a == "--png":
            png_dir = Path(next(args, ""))
        elif a.startswith("-"):
            print(__doc__)
            return 2
        else:
            files.append(Path(a))
    if not files:
        print(__doc__)
        return 2
    failed = 0
    for f in files:
        sc = yaml.safe_load(f.read_text())
        problems = check_layout(sc)
        if problems:
            failed += 1
            print(f"{f}: {len(problems)} problem(s), no world written:")
            for p in problems:
                print(f"  - {p}")
            continue
        if check_only:
            print(f"{f}: layout OK")
            continue
        out = (f.parent / sc["scenario"]["world"]).resolve()
        out.write_text(make_sdf(sc, source=str(f)))
        print(f"{f}: wrote {out}")
        if png_dir:
            png_dir.mkdir(parents=True, exist_ok=True)
            draw_png(sc, png_dir / f"{sc['scenario']['id']}.png")
            print(f"{f}: drew {png_dir / (sc['scenario']['id'] + '.png')}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
