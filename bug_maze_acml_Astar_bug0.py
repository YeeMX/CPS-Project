#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
DASE-7139 final project - Maze task (ROS Kinetic, python2 and python3)

Task (slide "Maze"): start zone -> avoid the known obstacles and the 2 unknown obstacles -> take a
photo of the 2-fold board in the photo zone (JPG, picture in the centre, both sides visible) ->
go back to the start/end zone.

Idea (Bug0): head for the goal, go around whatever is in the way, head for the goal again.
The known maze walls are stored in the program (KNOWN_SEGS); the 2 unknown obstacles must be found by a sensor.
Two versions, chosen with USE_LIDAR:

  USE_LIDAR = True   (default in Gazebo: the simulated robot has a lidar on /scan)
      Every lidar point is entered into a small grid map (5 cm cells) next to the known walls. A* finds the
      shortest way that keeps PLAN_R = 0.18 m to every wall / obstacle and the robot steers along it. The
      way is planned again as soon as a new obstacle blocks it. So the robot always "heads for the goal and
      goes around what is in the way", but the way around is found on the map: it neither turns in circles nor
      gets caught in the pocket of the V-shaped wall.
      Simulation (2D model of the maze, 60 random layouts, 4 kinds of pose error): 240 / 240 runs finished,
      no contact, 33 s on average. Real robot speeds: 65 s.

  USE_LIDAR = False  (slide: "ultrasound: avoid obstacle" - only the front sonar is used)
      Bug0 with way-points (the robot first leaves the start zone to the south).
      GO       head toward the next way-point (turn on the spot first if it is not straight ahead)
      SCAN     an obstacle is closer than OBSTACLE_DIST -> stop, turn once around and record the free
               distance in every direction (the sonar only looks straight ahead)
      TURN_TO  turn to the free direction that points closest to the way-point (places that were already
               scanned are avoided, the side chosen before is kept)
      DRIVE    drive a short way in that direction, then GO again
      RECOVER  the robot is commanded to move but does not (touches a corner): back up, scan again
      If a way-point is not reached for WP_TIMEOUT seconds, the other route is taken.
      Simulation: 27 - 29 of 30 layouts finished, 110 - 120 s, a few light contacts (the narrow sonar beam
      cannot see everything). It is the weaker version - use it only if the real robot has no lidar.

  PHOTO (both versions): stop in the photo zone, turn toward the crease of the 2-fold board (the picture
  is then in the centre of the image and both sides are visible; with the lidar the crease is measured
  directly), stand still, save one JPG, go back.

amcl publishes a pose only now and then, so the pose is moved on with the commanded velocity in between.

Maze frame: origin = bottom-left inner corner of the maze, x to the right (3.15 m), y up (1.8 m).
  FRAME_MODE = 'map_is_maze'   (default) the map used by amcl already is in the maze frame (maze_map.yaml made by
                               gen_maze_world.py is)
  FRAME_MODE = 'from_start'    any other map: the robot is put at START_XY (centre of the start zone), looking along
                               START_YAW (= toward the right side of the maze); the first /amcl_pose defines
                               the maze frame

Command line (no need to edit the file):
  python bug_maze.py                      Gazebo
  python bug_maze.py real                 real robot (sonar topic, slower speeds)
  python bug_maze.py real start           real robot, map of unknown origin ('from_start')
  python bug_maze.py real odom            pose from the wheel odometry instead of amcl (works anywhere, also in an open
                                          space: amcl needs real walls that match the map; the robot must stand at
                                          START_XY looking along +x when the program starts)
  python bug_maze.py real image=/usb_cam/image_raw     camera topic of the real robot (".../compressed" is detected)
  other options: scan=/scan  sonar=/szar_ultrasonic/range
"""
from __future__ import print_function, division
import heapq
import math
import os
import sys
import time

# ------------------------------------------------------------------ switches
_ARGS = sys.argv[1:]
REAL_ROBOT = 'real' in _ARGS   # False: Gazebo, True: real robot   (python bug_maze.py real)
POSE_SOURCE = 'odom' if 'odom' in _ARGS else 'amcl'      # python bug_maze.py real odom : pose from the wheel odometry (tf), no amcl
FRAME_MODE = 'from_start' if ('start' in _ARGS or POSE_SOURCE == 'odom') else 'map_is_maze'      # see above
ODOM_FRAME, BASE_FRAME = 'odom', 'base_footprint'          # tf frames used when POSE_SOURCE == 'odom'

if REAL_ROBOT:
    SONAR_TOPIC = '/szar_ultrasonic/range'
    IMAGE_TOPIC = '/camera/image_raw'      # CHANGE: find the real one with  rostopic list | grep image
    IMAGE_COMPRESSED = False               # True if the topic ends with "/compressed"
    LIN_SPEED = 0.20                       # [m/s] forward speed
    ANG_SPEED = 0.75                       # [rad/s] in-place turning speed (avoidance)
    SCAN_SPEED = 0.80                      # [rad/s] turning speed while looking around (sonar beam is +-0.25 rad)
    MAX_ANG = 0.75                         # [rad/s] angular velocity limit
    MIN_LIN = 0.06                         # [m/s] slowest speed when approaching a final way-point
    WP_TIMEOUT = 90.0                      # [s] no way-point reached for this long -> switch route
    ACC_LIN = 0.40                         # [m/s^2] the speed may change this fast (soft start / stop: no wheel slip)
    ACC_ANG = 1.10                         # [rad/s^2] same for the turning speed
else:
    SONAR_TOPIC = '/sonar_1'
    IMAGE_TOPIC = '/kinect/rgb/image_raw'
    IMAGE_COMPRESSED = False
    LIN_SPEED = 0.30
    ANG_SPEED = 1.00
    SCAN_SPEED = 1.60                      # 10 Hz loop: one sonar reading every 0.16 rad, beam is +-0.25 rad
    MAX_ANG = 1.20
    MIN_LIN = 0.08
    WP_TIMEOUT = 45.0
    ACC_LIN = ACC_ANG = None               # no limit in the simulation
LIDAR_YAW = 0.0                # [rad] direction of the lidar's 0 angle relative to the robot's front (3.14 if mounted backwards)
LID_MASK = []                   # [(from, to), ...] [rad] sectors (robot frame) that are ignored, e.g. posts of the robot itself
USE_LIDAR = True                # True: lidar (/scan) + grid map + A* (falls back to the sonar if no scan arrives); False: front sonar only
LIDAR_TOPIC = '/scan'
for _a in _ARGS:                                   # topic names from the command line
    if _a.startswith('image='):
        IMAGE_TOPIC = _a[6:]
    elif _a.startswith('scan='):
        LIDAR_TOPIC = _a[5:]
    elif _a.startswith('sonar='):
        SONAR_TOPIC = _a[6:]
IMAGE_COMPRESSED = IMAGE_TOPIC.endswith('/compressed')       # CompressedImage topic?
PHOTO_PATH = os.path.expanduser('~/maze_photo.jpg')    # where the photo is saved (JPG)
RANGE_CAP = 2.0                # [m] sonar readings are limited to this (also replaces inf)

# ------------------------------------------------------------------ maze geometry [m]
W, H = 3.15, 1.8                               # 7 x 450 mm, 4 x 450 mm (Final Project maze)
ARM = 0.35 / math.sqrt(2.0)                    # 350 mm arm of a V at 45 deg
START_XY = (0.475, 1.53)                       # centre of the start/end zone
START_YAW = 0.0                                # heading of the robot at the start (only 'from_start')
PHOTO_DIST = 0.27                              # [m] distance from the crease of the board to the photo spot (0.25 .. 0.44)
PHOTO_XY = (W - 0.45, ARM + PHOTO_DIST)        # where the photo is taken: in front of the crease, inside the photo zone
PHOTO_TARGET = (W - 0.45, ARM)                     # crease of the 2-fold board = centre of the picture
WALL_T = 0.05                                  # wall thickness [m]
KNOWN_SEGS = [                                 # the KNOWN walls (centre lines), maze frame
    ((0.0, 0.0), (W, 0.0)), ((W, 0.0), (W, H)), ((W, H), (0.0, H)), ((0.0, H), (0.0, 0.0)),   # outer wall
    ((0.90, H), (0.90 + ARM, H - ARM)), ((0.90 + ARM, H - ARM), (0.90, H - 2 * ARM)),         # V next to the start zone
    ((W - 0.90, 0.0), (W - 0.90, 0.70)),                                                      # wall left of the photo zone
    ((W - 0.45 - ARM, 0.0), (W - 0.45, ARM)), ((W - 0.45, ARM), (W - 0.45 + ARM, 0.0)),       # 2-fold photo board
]

# ------------------------------------------------------------------ way-points (maze frame)
TOL_MID = 0.20                  # [m] intermediate way-point reached
TOL_PHOTO = 0.06                # [m] photo spot reached
TOL_HOME = 0.10                 # [m] start/end zone reached
ROUTES = {                      # sonar only: leave the start zone to the south, then 'lower' (direct) or 'upper' (around)
    'lidar': [],                                # lidar: the grid planner finds the way, only the final way-point is needed
    'lower': [(0.55, 0.95), (1.50, 0.95), (W - 0.45, 0.95)],
    'upper': [(0.55, 0.95), (1.40, 1.40), (2.20, 1.35), (W - 0.45, 0.95)],
}

# ------------------------------------------------------------------ Bug0 parameters
OBSTACLE_DIST = 0.35            # [m] closer than this -> obstacle ahead (slide: 0.3; the sonar cone is narrow)
TOO_CLOSE = 0.15                # [m] closer than this -> back up a little while turning
BACK_SPEED = 0.05               # [m/s] reverse speed when too close to a wall / recovering
K_ANG = 1.5                     # P gain of the in-place aiming
K_FWD = 0.8                     # P gain of the heading correction while driving forward
MAX_FWD_ANG = 0.5               # [rad/s] limit of the correction while driving forward
K_DIST = 0.8                    # speed near a final way-point = K_DIST * distance
MIN_ANG = 0.25                  # [rad/s] slowest in-place rotation
HEADING_TOL = 0.15              # [rad] rotate in place first if the heading error is larger than this
AVOID_HEADING = 0.5             # [rad] sonar counts as "obstacle on the way" only if the way-point is roughly ahead
SCAN_BINS = 60                  # [-] directions of one sweep (6 deg each)
SONAR_CONE = 0.20               # [rad] half opening angle of the sonar beam that is trusted (a bit less than real)
REACH_BINS = 120                # [-] directions (3 deg) of the map of proven free space
GRID = 0.05                     # [m] resolution of the corridor test
R_CLEAR = 0.20                  # [m] half width of the corridor the robot body needs (radius 0.13 + margin)
D_FREE = 0.80                   # [m] a direction is free if the corridor is clear at least this far ...
D_FREE_MIN = 0.55               # [m] ... or this far when nothing better exists (tight places)
SCAN_TIMEOUT = 25.0             # [s] a sweep must be finished within this time
DRIVE_CLEAR = 0.45              # [m] drive toward the free direction until this far from what is ahead ...
DRIVE_MIN, DRIVE_MAX = 0.25, 0.70   # [m] ... but at least / at most this far
TURN_TOL = 0.08                 # [rad] heading accuracy when turning to the chosen direction
VISIT_RADIUS = 0.30             # [m] a sweep was made within this distance -> the place counts as visited
VISIT_WEIGHT = 1.5              # [rad] extra cost of a direction that leads to a visited place
SIDE_PENALTY = 0.6              # [rad] extra cost of passing an obstacle on the other side than before
EDGE_DIST = 0.80                # [m] an obstacle that was closer than this ...
EDGE_JUMP = 0.40                # [m] ... and suddenly disappears (reading jumps by this much) is beside the robot
FREE_RUN = 0.80                 # [m] driven freely toward the way-point -> forget the side chosen before
NEAR_FINAL = 0.40               # [m] closer than this to the photo spot / start zone: ignore the sonar
SKIP_DIST = 0.45                # [m] way-point this close behind an obstacle -> skip it
STUCK_TIME, STUCK_DIST = 2.0, 0.03      # commanded forward for 2 s but moved < 3 cm -> stuck
RECOVER_TIME = 1.5              # [s] back straight up after being stuck
LID_RANGE = 3.0                 # [m] lidar points farther than this are ignored
LID_MIN = 0.06 if not REAL_ROBOT else 0.12   # [m] lidar points closer than this are ignored (robot body, noise)
PLAN_RES = 0.05                 # [m] cell size of the planning grid
PLAN_R = 0.18                   # [m] the robot centre keeps this distance to every wall / obstacle (radius 0.13 + 0.05)
PLAN_SOFT = 0.12                # [m] beyond PLAN_R the path is still pushed away from obstacles over this width
PLAN_SOFT_COST = 3.0            # [-] extra cost per metre right at PLAN_R (0 at PLAN_R + PLAN_SOFT)
PLAN_FREE = 0.20                # [m] cells this close to the robot are free for the planner (robot may stand in the margin)
PLAN_LOOK = 0.50                # [m] the robot steers to the farthest path point this close that it sees in a straight line
PLAN_TURN_ON = 0.70             # [rad] heading error above which the robot turns on the spot ...
PLAN_TURN_OFF = 0.20            # [rad] ... until the error is below this
PLAN_K = 1.5                    # P gain of the steering while driving
REPLAN_T = 2.0                  # [s] plan again at least this often
MAP_RANGE = 1.2                 # [m] lidar points farther than this are not entered into the map (pose error * distance)
MAP_MAX_W = 0.5                 # [rad/s] lidar points are not entered into the map while turning faster than this
MAP_HITS = 2                    # [-] a cell is an obstacle after this many lidar hits
KNOWN_IGNORE = 0.08             # [m] lidar points this close to a KNOWN wall belong to that wall, not to a new obstacle ...
KNOWN_IGNORE_K = 0.06           # [-] ... plus this much per metre of lidar range (a yaw error is worth more at a distance)
LID_TIMEOUT = 120.0 if not REAL_ROBOT else 240.0   # [s] no progress for this long: forget the unknown obstacles, plan again
MAX_SWITCHES = 8                # [-] the route may be switched at most this often
MAX_RETRY = 5                   # [-] directions of one sweep that may be tried (and found blocked) before sweeping again
BAD_DIR_WIDTH = 0.35            # [rad] a direction that turned out to be blocked excludes this much around it
TRAP_RADIUS = 0.35              # [m] sweeps made this close to each other happened "at the same place" ...
TRAP_SCANS = 3                  # [-] ... after this many the robot is caught in a trap: take the other route
KNOWN_HALF = 0.17               # [m] half width of the corridor the robot body needs (radius 0.13 + margin)
KNOWN_START = 0.12              # [m] walls closer than this beside the robot are not "ahead"
KNOWN_STOP = 0.25               # [m] a KNOWN wall this close ahead (body clearance) counts like a sonar hit

# ------------------------------------------------------------------ photo parameters
PHOTO_YAW_TOL = 0.04            # [rad] heading error allowed before taking the photo
PHOTO_YAW_OFFSET = 0.0          # [rad] add a constant if the saved pictures are always off to one side (+ = turn left)
PHOTO_SETTLE = 1.0              # [s] stand still before the shot
PHOTO_TIMEOUT = 10.0            # [s] give up waiting for the image and continue
PHOTO_LOST = 0.25               # [m] pushed this far away from the photo spot while aligning -> go back

GO, SCAN, TURN_TO, DRIVE, RECOVER = 'GO', 'SCAN', 'TURN_TO', 'DRIVE', 'RECOVER'
TO_PHOTO, PHOTO, RETURN, DONE = 'TO_PHOTO', 'PHOTO', 'RETURN', 'DONE'


def norm_angle(a):
    """wrap angle to [-pi, pi]"""
    return math.atan2(math.sin(a), math.cos(a))


def clip(v, lo, hi):
    return max(lo, min(hi, v))


def seg_dist(px, py, a, b):
    """distance from the point (px, py) to the segment a-b"""
    ex, ey = b[0] - a[0], b[1] - a[1]
    l2 = ex * ex + ey * ey
    t = 0.0 if l2 == 0.0 else clip(((px - a[0]) * ex + (py - a[1]) * ey) / l2, 0.0, 1.0)
    return math.hypot(px - (a[0] + t * ex), py - (a[1] + t * ey))


def known_ahead(x, y, yaw, limit=RANGE_CAP):
    """How far the robot BODY (corridor of half width KNOWN_HALF) can drive along yaw before it touches a
    KNOWN wall. The sonar beam is narrower than the robot, so it does not see a corner that is beside the
    beam but still touches the body; the map of the known walls closes this blind zone."""
    c, s = math.cos(yaw), math.sin(yaw)
    d = KNOWN_START
    while d <= limit:
        px, py = x + d * c, y + d * s
        for a, b in KNOWN_SEGS:
            if seg_dist(px, py, a, b) < KNOWN_HALF + WALL_T / 2.0:
                return d
        d += 0.05
    return limit


def lidar_points(scan):
    """[(angle, range), ...] (robot frame, angle 0 = ahead, + = left) -> [(x, y), ...] obstacle points.
    Readings that are NaN / inf (nothing there), too close or too far are dropped."""
    pts = []
    for a, r in scan:
        if LID_MIN < r < LID_RANGE:                      # False for NaN and inf as well
            if LID_MASK and any(lo <= a <= hi for lo, hi in LID_MASK):
                continue
            pts.append((r * math.cos(a), r * math.sin(a)))
    return pts


_STATIC = []


def static_grid():
    """planning grid of the KNOWN walls (computed once): blocked cells and a soft cost around them"""
    if not _STATIC:
        nx, ny = int(round(W / PLAN_RES)), int(round(H / PLAN_RES))
        blocked, soft = [False] * (nx * ny), [0.0] * (nx * ny)
        for i in range(nx):
            for j in range(ny):
                cx, cy = (i + 0.5) * PLAN_RES, (j + 0.5) * PLAN_RES
                d = min(seg_dist(cx, cy, a, b) for a, b in KNOWN_SEGS) - WALL_T / 2.0     # distance to the wall surface
                if d < PLAN_R:
                    blocked[i * ny + j] = True
                elif d < PLAN_R + PLAN_SOFT:
                    soft[i * ny + j] = PLAN_SOFT_COST * (1.0 - (d - PLAN_R) / PLAN_SOFT)
        _STATIC.append((nx, ny, blocked, soft))
    return _STATIC[0]


class Planner(object):
    """Grid map of the maze: the KNOWN walls + the unknown obstacles seen by the lidar.
    plan() = A* search (8 neighbours) from the robot to a goal; cells closer than PLAN_R to a wall / obstacle are blocked,
    cells a bit farther cost more (the path keeps to the middle of a corridor)."""

    NEIGH = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]

    def __init__(self):
        self.nx, self.ny, self.sblocked, self.ssoft = static_grid()
        self.reset_unknown()

    def reset_unknown(self):
        self.hits = {}                     # cell -> number of lidar hits
        self.dblocked = set()              # cells blocked by unknown obstacles (index i * ny + j)
        self.dsoft = {}                    # soft cost around them

    def cell(self, x, y):
        return clip(int(x / PLAN_RES), 0, self.nx - 1), clip(int(y / PLAN_RES), 0, self.ny - 1)

    def is_blocked(self, x, y):
        i, j = self.cell(x, y)
        k = i * self.ny + j
        return self.sblocked[k] or k in self.dblocked

    def _mark(self, ci, cj):
        """a new obstacle cell: block the cells around it (robot radius) and add the soft cost"""
        rr = int((PLAN_R + PLAN_SOFT) / PLAN_RES) + 1
        for i in range(max(0, ci - rr), min(self.nx, ci + rr + 1)):
            for j in range(max(0, cj - rr), min(self.ny, cj + rr + 1)):
                d = math.hypot(i - ci, j - cj) * PLAN_RES
                k = i * self.ny + j
                if d < PLAN_R:
                    self.dblocked.add(k)
                elif d < PLAN_R + PLAN_SOFT:
                    c = PLAN_SOFT_COST * (1.0 - (d - PLAN_R) / PLAN_SOFT)
                    if c > self.dsoft.get(k, 0.0):
                        self.dsoft[k] = c

    def add_scan(self, x, y, yaw, pts):
        """enter the lidar points (robot frame) into the map; returns True if a new obstacle cell appeared"""
        c, s = math.cos(yaw), math.sin(yaw)
        new = False
        for px, py in pts:
            if px * px + py * py > MAP_RANGE * MAP_RANGE:
                continue
            wx, wy = x + c * px - s * py, y + s * px + c * py
            if not (0.0 < wx < W and 0.0 < wy < H):
                continue
            if min(seg_dist(wx, wy, a, b) for a, b in KNOWN_SEGS) < KNOWN_IGNORE + KNOWN_IGNORE_K * math.hypot(px, py):
                continue                   # this is a known wall (seen a bit off because of the pose error)
            cell = (int(wx / PLAN_RES), int(wy / PLAN_RES))
            n = self.hits.get(cell, 0) + 1
            self.hits[cell] = n
            if n == MAP_HITS:
                self._mark(cell[0], cell[1])
                new = True
        return new

    def line_free(self, p, q):
        """True if the straight line p -> q does not run through a blocked cell (the first 0.15 m are not checked)"""
        d = math.hypot(q[0] - p[0], q[1] - p[1])
        n = int(d / 0.025)
        for k in range(1, n + 1):
            t = k * 0.025
            if t < 0.15:
                continue
            if self.is_blocked(p[0] + (q[0] - p[0]) * t / d, p[1] + (q[1] - p[1]) * t / d):
                return False
        return True

    def path_blocked(self, path, i0):
        return any(self.is_blocked(px, py) for px, py in path[i0:])

    def plan(self, start, goal, use_unknown=True):
        """list of (x, y) from start to goal, or None"""
        nx, ny = self.nx, self.ny
        si, sj = self.cell(*start)
        gi, gj = self.cell(*goal)

        def blocked(i, j):
            if math.hypot(i - si, j - sj) * PLAN_RES <= PLAN_FREE:
                return False               # around the robot itself: free
            k = i * ny + j
            return self.sblocked[k] or (use_unknown and k in self.dblocked)
        if blocked(gi, gj):                # goal inside the margin of a wall: take the nearest free cell
            best = None
            for i in range(max(0, gi - 8), min(nx, gi + 9)):
                for j in range(max(0, gj - 8), min(ny, gj + 9)):
                    d = math.hypot(i - gi, j - gj)
                    if not blocked(i, j) and (best is None or d < best[0]):
                        best = (d, i, j)
            if best is None:
                return None
            gi, gj = best[1], best[2]
        goal_cell = (gi, gj)

        def heur(i, j):
            dx, dy = abs(i - gi), abs(j - gj)
            return PLAN_RES * (dx + dy - 0.5858 * min(dx, dy))
        g = {(si, sj): 0.0}
        prev = {}
        heap = [(heur(si, sj), 0.0, (si, sj))]
        closed = set()
        found = False
        while heap:
            _, gc, cur = heapq.heappop(heap)
            if cur in closed:
                continue
            if cur == goal_cell:
                found = True
                break
            closed.add(cur)
            for di, dj, step in self.NEIGH:
                ni, nj = cur[0] + di, cur[1] + dj
                if not (0 <= ni < nx and 0 <= nj < ny) or (ni, nj) in closed or blocked(ni, nj):
                    continue
                if di and dj and (blocked(cur[0] + di, cur[1]) or blocked(cur[0], cur[1] + dj)):
                    continue               # no corner cutting
                k = ni * ny + nj
                cost = gc + step * PLAN_RES * (1.0 + self.ssoft[k] + (self.dsoft.get(k, 0.0) if use_unknown else 0.0))
                if cost < g.get((ni, nj), 1e18):
                    g[(ni, nj)] = cost
                    prev[(ni, nj)] = cur
                    heapq.heappush(heap, (cost + heur(ni, nj), cost, (ni, nj)))
        if not found:
            return None
        cells = [goal_cell]
        while cells[-1] in prev:
            cells.append(prev[cells[-1]])
        cells.reverse()
        path = [start] + [((i + 0.5) * PLAN_RES, (j + 0.5) * PLAN_RES) for i, j in cells[1:]]
        path.append(goal)
        return path


def build_route(name, forward):
    """list of (x, y, tolerance, kind); kind: None / 'photo' / 'home'"""
    pts = ROUTES[name]
    if forward:
        return [(px, py, TOL_MID, None) for px, py in pts] + [(PHOTO_XY[0], PHOTO_XY[1], TOL_PHOTO, 'photo')]
    return [(px, py, TOL_MID, None) for px, py in reversed(pts)] + [(START_XY[0], START_XY[1], TOL_HOME, 'home')]


class MazeBug(object):
    """Pure decision logic (no ROS inside) so that it can be tested offline. All poses are in the maze frame."""

    def __init__(self, route_name=None):
        self.phase = TO_PHOTO              # TO_PHOTO -> PHOTO -> RETURN -> DONE
        route_name = route_name or ('lidar' if USE_LIDAR else 'upper')
        self.route_name = route_name
        self.route = build_route(route_name, True)
        self.idx = 0                       # index of the current way-point
        self.mode = GO                     # GO / SCAN / TURN_TO / DRIVE / RECOVER
        self.wp_t0 = None                  # time the current way-point became the target
        self.switches = 0                  # how many times the route was switched
        self.scan = []                     # (yaw, range) samples of the current sweep
        self.scan_turned = 0.0             # angle turned in the current sweep (counter-clockwise, signed)
        self.scan_t0 = 0.0
        self.scan_pts = []                 # places where a sweep was made (memory of visited places)
        self.old_pts = []                  # visited places of earlier traps (still avoided, no longer counted)
        self.planner = Planner() if USE_LIDAR else None     # lidar mode: grid map + A*
        self.path = None                   # lidar mode: current path [(x, y), ...]
        self.path_i = 0                    # ... index of the path point nearest to the robot
        self.path_goal = None
        self.plan_t = -1e9                 # ... time of the last planning
        self.turning = False               # lidar mode: turning on the spot toward the path
        self.bad_dirs = []                 # directions of the current sweep that turned out to be blocked
        self.retries = 0                   # how many directions of the current sweep were tried in vain
        self.last_yaw = 0.0
        self.target_yaw = 0.0              # direction chosen after a sweep
        self.drive_len = 0.0               # how far to drive in that direction
        self.drive_start = None
        self.side = 0.0                    # +1: obstacle passed on its left, -1: right, 0: no obstacle yet
        self.free_run = 0.0                # distance driven in GO since the last avoidance
        self.last_xy = None
        self.fwd_hist = []                 # sonar readings of the last 0.8 s of straight driving (edge guard)
        self.last_v = 0.0
        self.raw_prev = None               # pose given to step() the last time (to see whether amcl sent a new one)
        self.t_prev = 0.0
        self.pose = None                   # pose in use (amcl pose moved on with the commanded velocity)
        self.cmd = (0.0, 0.0)              # last commanded (v, w)
        self.recover_end = 0.0
        self.stuck_count = 0
        self.ref = None                    # reference for the stuck detection
        self.sub = 'ALIGN'                 # photo sub-state: ALIGN / WAIT
        self.wait_t0 = 0.0
        self.want_photo = False            # set True when the robot wants the image saved now
        self.photo_taken = False
        self.photo_pose = None             # (x, y, yaw) when the photo was requested

    # ------------------------------------------------------------ helpers
    def photo_done(self):
        """call this after the image was saved (or the attempt failed)"""
        self.photo_taken = True
        self.want_photo = False

    def _stuck(self, v, x, y, now):
        """True if forward motion is commanded but the robot does not move"""
        if v <= 0.0:
            self.ref = None
            return False
        if self.ref is None:
            self.ref = (now, x, y)
            return False
        t0, x0, y0 = self.ref
        if now - t0 < STUCK_TIME:
            return False
        if math.hypot(x - x0, y - y0) < STUCK_DIST:
            self.ref = None
            return True
        self.ref = (now, x, y)             # moved enough: start a new observation window
        return False

    def _edge_passed(self, rng):
        """Blind-zone guard. The sonar beam is narrower than the robot: when the robot drives past the corner of an
        obstacle, the corner leaves the beam long before the body has passed it. The reading then suddenly jumps to
        a larger value. Report this, so that the robot stops and looks around instead of scraping the corner."""
        if self.last_v <= 0.05:
            self.fwd_hist = []                         # not driving forward: no valid history
            return False
        hist = self.fwd_hist
        jumped = bool(hist) and min(hist) < EDGE_DIST and rng - min(hist) > EDGE_JUMP
        hist.append(rng)
        del hist[:-8]
        if jumped:
            self.fwd_hist = []
        return jumped

    def _new_target(self, now):
        self.wp_t0 = now
        self.mode = GO
        self.side = 0.0

    def _switch_route(self, x, y, now):
        """no progress for a long time / caught in a trap: take the other route"""
        if self.route_name == 'lidar':                     # one route only: forget the map of the unknown obstacles
            self.planner.reset_unknown()                   # (a wrong entry could block the way) and plan again
            self.path = None
            self._new_target(now)
            return
        self.route_name = 'lower' if self.route_name == 'upper' else 'upper'
        self.route = build_route(self.route_name, self.phase != RETURN)
        self.idx = min(range(len(self.route)), key=lambda i: math.hypot(self.route[i][0] - x, self.route[i][1] - y))
        self.switches += 1
        self._new_target(now)

    def _reached(self, kind, now):
        """current way-point reached; returns True if the phase changed"""
        if kind == 'photo':
            self.phase, self.sub = PHOTO, 'ALIGN'
            self.mode = GO
            self.scan_pts, self.old_pts, self.bad_dirs = [], [], []
            return True
        if kind == 'home':
            self.phase = DONE
            return True
        self.idx += 1
        self.scan_pts, self.old_pts = [], []       # progress was made: forget the visited places
        self._new_target(now)
        return False

    def _start_scan(self, x, y, yaw, now):
        """stop and turn once around on the spot, recording the free distance in every direction"""
        if self.scan_pts and math.hypot(x - self.scan_pts[-1][0], y - self.scan_pts[-1][1]) > 0.25:
            self.bad_dirs, self.retries = [], 0    # new place: earlier findings about directions are void
        here = sum(1 for sx, sy in self.scan_pts if math.hypot(x - sx, y - sy) < TRAP_RADIUS)
        if here >= TRAP_SCANS and self.switches < MAX_SWITCHES:
            # looked around here several times and still no way on: this corridor is blocked -> other route
            self.old_pts += self.scan_pts          # keep avoiding this place, but do not count it again
            self.scan_pts = []
            self._switch_route(x, y, now)
            return
        self.mode = SCAN
        self.scan = []
        self.scan_turned = 0.0
        self.last_yaw = yaw
        self.scan_t0 = now
        self.scan_pts.append((x, y))

    def _free_reach(self):
        """Map of proven free space around the robot after a sweep.
        A reading r says: inside the beam (+-SONAR_CONE around the heading) nothing is closer than r.
        reach[k] = how far direction k is proven to be free = the best reading of all beams covering it."""
        bw = 2.0 * math.pi / REACH_BINS
        reach = [0.0] * REACH_BINS
        for yw, r in self.scan:
            for k in range(REACH_BINS):
                if abs(norm_angle((k + 0.5) * bw - yw)) <= SONAR_CONE and r > reach[k]:
                    reach[k] = r
        return reach

    def _corridor(self, th, reach):
        """length of the straight corridor (half width R_CLEAR, the robot body is wider than the sonar
        beam) in direction th that lies completely inside the proven free space"""
        bw = 2.0 * math.pi / REACH_BINS
        n_lat = int(R_CLEAR / GRID)
        s = GRID
        while s <= RANGE_CAP:
            for i in range(-n_lat, n_lat + 1):
                t = i * GRID
                rho = math.hypot(s, t)
                k = int((((th + math.atan2(t, s)) % (2.0 * math.pi)) / bw)) % REACH_BINS
                if rho > reach[k]:
                    return s - GRID                               # this point is not proven free
            s += GRID
        return RANGE_CAP

    def _choose_direction(self, x, y, bearing):
        """evaluate the sweep: pick the free direction that points closest to the way-point"""
        width = 2.0 * math.pi / SCAN_BINS
        ths = [norm_angle((k + 0.5) * width) for k in range(SCAN_BINS)]   # centre direction of each bin
        reach = self._free_reach()
        # free room = proven free by the sonar sweep AND the body does not touch a known wall
        room = [min(self._corridor(th, reach), known_ahead(x, y, th)) for th in ths]

        def allowed(k):                                           # not a direction that was already found blocked
            return all(abs(norm_angle(ths[k] - b)) > BAD_DIR_WIDTH for b in self.bad_dirs)
        cand = []
        for thr in (D_FREE, D_FREE_MIN):                          # tight place: accept less free room
            cand = [k for k in range(SCAN_BINS) if room[k] >= thr and allowed(k)]
            if cand:
                break
        if not cand:
            pool = [k for k in range(SCAN_BINS) if allowed(k)] or list(range(SCAN_BINS))
            cand = [max(pool, key=lambda k: room[k])]             # nothing free at all: best of the bad
        best = None
        for k in cand:
            th = ths[k]
            dev = norm_angle(th - bearing)                        # + : direction lies left of the way-point
            cost = abs(dev)
            px, py = x + 0.5 * math.cos(th), y + 0.5 * math.sin(th)
            visits = sum(1 for sx, sy in self.scan_pts[:-1] + self.old_pts
                         if math.hypot(px - sx, py - sy) < VISIT_RADIUS)
            cost += VISIT_WEIGHT * visits                         # do not go where we already looked around
            if self.side and abs(dev) > 0.2 and math.copysign(1.0, dev) != self.side:
                cost += SIDE_PENALTY                              # keep passing the obstacle on the same side
            if best is None or cost < best[0]:
                best = (cost, th, room[k], dev)
        _, self.target_yaw, free, dev = best
        self.drive_len = clip(free - DRIVE_CLEAR, DRIVE_MIN, DRIVE_MAX)
        self.side = math.copysign(1.0, dev) if abs(dev) > 0.2 else self.side
        self.mode = TURN_TO

    # ------------------------------------------------------------ lidar: grid map + A*
    def _plan_step(self, x, y, yaw, pts, now, goal, dist, final):
        """Drive to the way-point along an A* path through the known walls + the obstacles the lidar has seen.
        The path is planned again whenever a new obstacle blocks it. Returns (v, w)."""
        pl = self.planner
        new = pl.add_scan(x, y, yaw, pts) if abs(self.cmd[1]) <= MAP_MAX_W else False    # no mapping while turning fast
        if (self.path is None or self.path_goal != goal or now - self.plan_t > REPLAN_T
                or (new and pl.path_blocked(self.path, self.path_i))):
            self.path = pl.plan((x, y), goal)
            if self.path is None:                          # no way found: maybe a wrong map entry, try without
                self.path = pl.plan((x, y), goal, use_unknown=False)
            self.path_goal, self.plan_t, self.path_i = goal, now, 0
            if self.path is None:
                return 0.0, 0.0
        path, i = self.path, self.path_i
        while i + 1 < len(path) and math.hypot(path[i + 1][0] - x, path[i + 1][1] - y) <= math.hypot(path[i][0] - x, path[i][1] - y):
            i += 1                                         # progress along the path
        self.path_i = i
        j = i                                              # steer to the farthest path point that is seen in a straight line
        for k in range(i, len(path)):
            if math.hypot(path[k][0] - x, path[k][1] - y) > PLAN_LOOK:
                break
            if pl.line_free((x, y), path[k]):
                j = k
        if j == i and i + 1 < len(path) and math.hypot(path[i][0] - x, path[i][1] - y) < 0.08:
            j = i + 1
        tx, ty = path[j]
        err = norm_angle(math.atan2(ty - y, tx - x) - yaw)
        if self.turning and abs(err) < PLAN_TURN_OFF:
            self.turning = False
        elif not self.turning and abs(err) > PLAN_TURN_ON:
            self.turning = True
        if self.turning:
            return 0.0, math.copysign(clip(K_ANG * abs(err), MIN_ANG, MAX_ANG), err)
        v = LIN_SPEED * max(0.3, math.cos(err))
        if final:
            v = min(v, max(MIN_LIN, K_DIST * dist))        # slow down at the photo spot / start zone
        return v, clip(PLAN_K * err, -MAX_ANG, MAX_ANG)

    # ------------------------------------------------------------ photo
    def _crease_bearing(self, pts, expected):
        """Bearing (robot frame) of the crease of the 2-fold board as the lidar sees it: the nearest point of the board
        (both arms slope away from the crease), averaged over the points that are almost as near. None if not seen."""
        near = [(math.hypot(px, py), math.atan2(py, px)) for px, py in pts]
        near = [(r, a) for r, a in near if r < 1.0 and abs(norm_angle(a - expected)) < 0.6]
        if len(near) < 3:
            return None
        r0 = min(r for r, _ in near)
        close = [a for r, a in near if r < r0 + 0.03]
        return sum(close) / len(close)

    def _photo_step(self, x, y, yaw, now, pts=None):
        if self.sub == 'ALIGN' and math.hypot(PHOTO_XY[0] - x, PHOTO_XY[1] - y) > PHOTO_LOST:
            self.phase = TO_PHOTO              # pushed away while turning: drive to the photo spot again
            self.idx = len(self.route) - 1
            self._new_target(now)
            return 0.0, 0.0, False
        # aim at the crease of the board -> the picture is in the centre of the image
        want_yaw = math.atan2(PHOTO_TARGET[1] - y, PHOTO_TARGET[0] - x) + PHOTO_YAW_OFFSET
        err = norm_angle(want_yaw - yaw)
        if pts:                                # the lidar sees the crease directly: better than the pose (amcl error)
            seen = self._crease_bearing(pts, err)
            if seen is not None:
                err = seen
        if self.sub == 'WAIT' and not self.want_photo and not self.photo_taken and self.photo_pose is None \
                and abs(err) > 3.0 * PHOTO_YAW_TOL:
            self.sub = 'ALIGN'                 # drifted while standing: aim again
        if self.sub == 'ALIGN':
            if abs(err) > PHOTO_YAW_TOL:
                return 0.0, math.copysign(clip(K_ANG * abs(err), 0.15, 0.6), err), False
            self.sub, self.wait_t0 = 'WAIT', now
        if now - self.wait_t0 < PHOTO_SETTLE:
            return 0.0, 0.0, False             # stand still
        if not self.photo_taken and not self.want_photo and self.photo_pose is None:
            self.want_photo = True             # ask the ROS part to save the image
            self.photo_pose = (x, y, yaw)
            return 0.0, 0.0, False
        if self.photo_taken or now - self.wait_t0 > PHOTO_TIMEOUT:
            self.phase = RETURN                # photo done: drive back along the same route
            self.route = build_route(self.route_name, False)
            self.idx = 0
            self._new_target(now)
        return 0.0, 0.0, False

    # ------------------------------------------------------------ main step
    def step(self, x, y, yaw, rng, now, scan=None):
        """Return (linear_x, angular_z, finished).  scan = [(angle, range), ...] of the lidar (robot frame) or None.
        amcl publishes a new pose only now and then (0.2 m / 0.2 rad of motion, or on request): while the pose is
        unchanged, it is moved on with the velocity that was commanded (dead reckoning), so that the lidar points
        and the path following always use a pose that is not older than the last amcl update."""
        raw = (x, y, yaw)
        dt = clip(now - self.t_prev, 0.0, 0.5) if self.raw_prev is not None else 0.1
        if self.raw_prev is not None and raw == self.raw_prev:        # same pose as the last time: it is old
            px, py, pyaw = self.pose
            mid = pyaw + 0.5 * self.cmd[1] * dt
            self.pose = (px + self.cmd[0] * math.cos(mid) * dt, py + self.cmd[0] * math.sin(mid) * dt,
                         norm_angle(pyaw + self.cmd[1] * dt))
        else:
            self.pose = raw                                           # a fresh pose
        self.raw_prev, self.t_prev = raw, now
        v, w, finished = self._step(self.pose[0], self.pose[1], self.pose[2], rng, now, scan)
        if ACC_LIN and not finished:                                  # soft start / stop (real robot)
            v = clip(v, self.cmd[0] - ACC_LIN * dt, self.cmd[0] + ACC_LIN * dt)
            w = clip(w, self.cmd[1] - ACC_ANG * dt, self.cmd[1] + ACC_ANG * dt)
        self.cmd = (v, w)
        return v, w, finished

    def _step(self, x, y, yaw, rng, now, scan):
        if self.phase == DONE:
            return 0.0, 0.0, True
        pts = lidar_points(scan) if (USE_LIDAR and scan) else None     # None -> front sonar only
        if self.wp_t0 is None:
            self.wp_t0 = now
        if self.last_xy is not None and self.mode == GO:
            self.free_run += math.hypot(x - self.last_xy[0], y - self.last_xy[1])
            if self.free_run > FREE_RUN:
                self.side = 0.0                # far from the last obstacle: forget on which side it was passed
        self.last_xy = (x, y)

        if self.phase == PHOTO:
            return self._photo_step(x, y, yaw, now, pts)
        if now - self.wp_t0 > (LID_TIMEOUT if self.planner is not None else WP_TIMEOUT):
            self._switch_route(x, y, now)

        # way-point reached? (several may be reached at once)
        for _ in range(len(self.route) + 1):
            wx, wy, tol, kind = self.route[self.idx]
            if math.hypot(wx - x, wy - y) >= tol:
                break
            if self._reached(kind, now):
                return (0.0, 0.0, True) if self.phase == DONE else (0.0, 0.0, False)
        wx, wy, tol, kind = self.route[self.idx]
        dist = math.hypot(wx - x, wy - y)
        bearing = math.atan2(wy - y, wx - x)                          # direction of the way-point
        heading_err = norm_angle(bearing - yaw)                       # way-point direction - robot heading
        final = kind is not None
        v, w = 0.0, 0.0

        if self.mode == GO and self.planner is not None and pts is None:
            pass                                           # lidar mode but no scan yet: stand still
        elif self.mode == GO and pts is not None:
            v, w = self._plan_step(x, y, yaw, pts, now, (wx, wy), dist, final)     # lidar mode: grid map + A*
        elif self.mode == GO:
            ignore_sonar = final and dist < NEAR_FINAL     # photo spot / start zone lie close to known walls
            hit = rng < OBSTACLE_DIST or (not ignore_sonar and known_ahead(x, y, yaw, KNOWN_STOP) < KNOWN_STOP)
            covered = rng < min(OBSTACLE_DIST, dist - 0.10) and dist < SKIP_DIST
            if not final and covered:
                self.idx += 1                              # way-point is hidden behind an obstacle: skip it
                self._new_target(now)
            elif not ignore_sonar and hit and abs(heading_err) < AVOID_HEADING:
                self._start_scan(x, y, yaw, now)           # obstacle on the way -> look around
            elif not ignore_sonar and self._edge_passed(rng):
                self._start_scan(x, y, yaw, now)           # corner just left the beam, body may still touch it
            elif abs(heading_err) > max(HEADING_TOL, math.atan2(0.8 * tol, dist)):
                # not facing the way-point: rotate in place
                w = math.copysign(clip(K_ANG * abs(heading_err), MIN_ANG, MAX_ANG), heading_err)
            else:
                v = clip(K_DIST * dist, MIN_LIN, LIN_SPEED) if final else LIN_SPEED    # drive (slow down at the end)
                w = clip(K_FWD * heading_err, -MAX_FWD_ANG, MAX_FWD_ANG)

        elif self.mode == SCAN:
            self.scan.append((yaw, rng))
            self.scan_turned += norm_angle(yaw - self.last_yaw)    # signed sum: pose noise cancels out
            self.last_yaw = yaw
            if self.scan_turned >= 2.0 * math.pi - 0.1 or now - self.scan_t0 > SCAN_TIMEOUT:
                self._choose_direction(x, y, bearing)
            else:
                w = SCAN_SPEED                             # turn counter-clockwise on the spot
                if rng < TOO_CLOSE:
                    v = -BACK_SPEED                        # very close to a wall: back up slightly

        elif self.mode == TURN_TO:
            err = norm_angle(self.target_yaw - yaw)
            if abs(err) < TURN_TOL:
                if (rng < OBSTACLE_DIST or known_ahead(x, y, yaw, KNOWN_STOP) < KNOWN_STOP) and self.retries < MAX_RETRY:
                    # the sonar is the judge: this direction is NOT free (the sweep was wrong about it)
                    self.bad_dirs.append(self.target_yaw)
                    self.retries += 1
                    self._choose_direction(x, y, bearing)  # next best direction of the same sweep, no new sweep
                else:
                    self.mode, self.drive_start = DRIVE, (x, y)
            else:
                w = math.copysign(clip(K_ANG * abs(err), MIN_ANG, ANG_SPEED), err)

        elif self.mode == DRIVE:
            moved = math.hypot(x - self.drive_start[0], y - self.drive_start[1])
            hit = rng < OBSTACLE_DIST or known_ahead(x, y, yaw, KNOWN_STOP) < KNOWN_STOP
            if self._edge_passed(rng) and moved > 0.10:
                self._start_scan(x, y, yaw, now)           # corner just left the beam: look around
            elif hit:
                if moved < 0.10:
                    if self.retries < MAX_RETRY:           # no progress: this direction is blocked, try the next one
                        self.bad_dirs.append(self.target_yaw)
                        self.retries += 1
                        self._choose_direction(x, y, bearing)
                    else:
                        self._start_scan(x, y, yaw, now)   # nothing works here: sweep again (counts as a trap)
                else:
                    self.mode, self.free_run = GO, 0.0     # blocked after a short way: re-aim at the way-point
            elif moved >= self.drive_len:
                self.mode, self.free_run = GO, 0.0         # driven far enough: head to the way-point again
                self.stuck_count = 0
            else:
                v = LIN_SPEED
                w = clip(K_FWD * norm_angle(self.target_yaw - yaw), -MAX_FWD_ANG, MAX_FWD_ANG)

        elif self.mode == RECOVER:
            if now > self.recover_end:
                if pts is not None:
                    self.mode = GO                         # lidar: the free direction is seen at once, no sweep needed
                else:
                    self._start_scan(x, y, yaw, now)       # after backing up look around again
            else:
                v = -BACK_SPEED                            # back straight off the wall / corner

        # stuck detection: forward command but no displacement (body touches a corner)
        if self.mode != RECOVER and self._stuck(v, x, y, now):
            self.stuck_count += 1
            self.mode = RECOVER
            self.recover_end = now + RECOVER_TIME
            v, w = 0.0, 0.0
        self.last_v = v
        return v, w, False


# ------------------------------------------------------------------ frame handling
class Frame(object):
    """maze frame <-> map frame (identity unless FRAME_MODE == 'from_start')"""

    def __init__(self):
        self.tx = self.ty = self.rot = 0.0

    def calibrate(self, sx, sy, syaw):
        """robot pose (map frame) at the start; it stands at START_XY with heading START_YAW in the maze"""
        self.rot = norm_angle(syaw - START_YAW)
        c, s = math.cos(self.rot), math.sin(self.rot)
        self.tx = sx - (c * START_XY[0] - s * START_XY[1])
        self.ty = sy - (s * START_XY[0] + c * START_XY[1])

    def to_maze(self, x, y, yaw):
        c, s = math.cos(self.rot), math.sin(self.rot)
        dx, dy = x - self.tx, y - self.ty
        return c * dx + s * dy, -s * dx + c * dy, norm_angle(yaw - self.rot)


# ------------------------------------------------------------------ ROS part
range_value = RANGE_CAP    # latest (filtered) ultrasonic range [m]
range_hist = []            # last 3 readings: the median removes single wrong echoes
pose_map = [0.0, 0.0, 0.0]  # x, y, yaw from /amcl_pose (map frame)
got_pose = False


def callback(msg):
    """ultrasonic range callback"""
    global range_value
    r = msg.range
    if r != r:                                  # NaN: no echo, ignore this message
        return
    range_hist.append(min(r, RANGE_CAP))        # inf (nothing in range) becomes RANGE_CAP
    del range_hist[:-3]
    range_value = sorted(range_hist)[len(range_hist) // 2]


scan_data = None           # latest lidar scan: [(angle, range), ...], about every 3 degrees
scan_time = 0.0            # wall-clock time of the latest scan


def scancallback(msg):
    """lidar callback: keep about one reading per 3 degrees (the real rplidar has 810 per turn)"""
    global scan_data, scan_time
    scan_time = time.time()
    step = max(1, int(round(math.radians(3.0) / msg.angle_increment))) if msg.angle_increment > 0 else 1
    scan_data = [(norm_angle(msg.angle_min + k * msg.angle_increment + LIDAR_YAW), msg.ranges[k])
                 for k in range(0, len(msg.ranges), step)]


def posecallback(msg):
    """amcl pose callback: position (x, y) and yaw (from the quaternion)"""
    global got_pose
    q = msg.pose.pose.orientation
    pose_map[0] = msg.pose.pose.position.x
    pose_map[1] = msg.pose.pose.position.y
    pose_map[2] = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    got_pose = True


def save_image(msg, path):
    """convert a sensor_msgs/Image or CompressedImage to a JPG file; returns True on success"""
    import numpy as np
    import cv2
    if hasattr(msg, 'format'):                               # CompressedImage
        img = cv2.imdecode(np.frombuffer(bytes(bytearray(msg.data)), np.uint8), cv2.IMREAD_COLOR)
    else:                                                    # raw Image
        try:
            from cv_bridge import CvBridge
            img = CvBridge().imgmsg_to_cv2(msg, 'bgr8')
        except Exception:                                    # cv_bridge missing: convert by hand
            data = np.frombuffer(bytes(bytearray(msg.data)), np.uint8)
            chans = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(msg.encoding, 3)
            img = data.reshape(msg.height, msg.step)[:, :msg.width * chans].reshape(msg.height, msg.width, chans)
            if msg.encoding in ('rgb8', 'rgba8'):
                img = img[:, :, [2, 1, 0]]                   # RGB -> BGR
            elif chans == 4:
                img = img[:, :, :3]
            elif chans == 1:
                img = cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_GRAY2BGR)
            img = np.ascontiguousarray(img)
    if img is None:
        return False
    return bool(cv2.imwrite(path, img))


def take_photo(rospy):
    """wait for one fresh image and save it as JPG"""
    from sensor_msgs.msg import Image, CompressedImage
    try:
        msg = rospy.wait_for_message(IMAGE_TOPIC, CompressedImage if IMAGE_COMPRESSED else Image, timeout=5.0)
        ok = save_image(msg, PHOTO_PATH)
    except Exception as e:                                   # no image / conversion problem
        rospy.logerr('photo failed: %s', e)
        return False
    if ok:
        rospy.loginfo('photo saved to %s', PHOTO_PATH)
    else:
        rospy.logerr('photo could not be written to %s', PHOTO_PATH)
    return ok


def move():
    import rospy
    from sensor_msgs.msg import Range, LaserScan
    from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
    from std_srvs.srv import Empty

    global USE_LIDAR, got_pose
    rospy.init_node('bug_maze', anonymous=True)
    rospy.Subscriber(SONAR_TOPIC, Range, callback)                           # ultrasonic sensor
    use_odom = POSE_SOURCE == 'odom'
    if use_odom:
        import tf                                                            # pose = odom -> base_footprint
        listener = tf.TransformListener()
    else:
        rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, posecallback)  # localization
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)                  # velocity command
    rate = rospy.Rate(10)                                                    # 10 Hz control loop

    def stop_robot():                                                        # also called on Ctrl+C
        for _ in range(3):
            pub.publish(Twist())
            time.sleep(0.05)
    rospy.on_shutdown(stop_robot)
    if USE_LIDAR:
        rospy.Subscriber(LIDAR_TOPIC, LaserScan, scancallback)               # lidar
        for _ in range(50):                                                  # wait up to 5 s for the first scan
            if scan_data is not None or rospy.is_shutdown():
                break
            rate.sleep()
        if scan_data is None:
            rospy.logwarn('no lidar scan on %s: using the front sonar only (Bug0 with way-points)', LIDAR_TOPIC)
            USE_LIDAR = False
        else:                                                                # lidar sees the robot itself?
            near = [(a, r) for a, r in scan_data if r == r and 0.02 < r < 0.20]
            if near:
                rospy.logwarn('lidar sees something closer than 0.20 m (e.g. %.2f m at %.0f deg): the robot itself? '
                              'If so use LID_MASK / LID_MIN in bug_maze.py', near[0][1], math.degrees(near[0][0]))

    # amcl only publishes a new pose after the robot moved a little; ask it for a fresh pose
    # several times per second (optional, skipped if the service does not exist)
    refresh = None
    if not use_odom:
        try:
            rospy.wait_for_service('/request_nomotion_update', timeout=2.0)
            refresh = rospy.ServiceProxy('/request_nomotion_update', Empty)
        except rospy.ROSException:
            rospy.logwarn('/request_nomotion_update not available: using the plain /amcl_pose')
    last_refresh = 0.0

    frame, bug, msg, calibrated = Frame(), MazeBug(), Twist(), False
    while not rospy.is_shutdown():
        now = rospy.get_time()
        if refresh is not None and now - last_refresh > 0.3:
            last_refresh = now
            try:
                refresh()
            except rospy.ServiceException:
                pass
        if use_odom:                           # pose from the wheel odometry (continuous, no jumps)
            try:
                trans, rot = listener.lookupTransform(ODOM_FRAME, BASE_FRAME, rospy.Time(0))
            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                rate.sleep()
                continue
            qx, qy, qz, qw = rot
            pose_map[0], pose_map[1] = trans[0], trans[1]
            pose_map[2] = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            got_pose = True
        if not got_pose:                       # wait for localization (use "2D Pose Estimate" in rviz)
            rate.sleep()
            continue
        if USE_LIDAR and time.time() - scan_time > 1.0:    # lidar has stopped: do not drive blind
            pub.publish(Twist())
            bug.cmd = (0.0, 0.0)
            rospy.logwarn_throttle(2.0, 'no lidar scan for 1 s: robot stopped')
            rate.sleep()
            continue
        if FRAME_MODE == 'from_start' and not calibrated:
            frame.calibrate(*pose_map)         # the first pose defines where the maze is
            calibrated = True
            rospy.loginfo('maze frame calibrated from the start pose')
        x, y, th = frame.to_maze(*pose_map)    # robot pose in the maze frame
        v, w, done = bug.step(x, y, th, range_value, now, scan_data if USE_LIDAR else None)
        msg.linear.x, msg.angular.z = v, w     # forward velocity, rotation velocity
        pub.publish(msg)
        if bug.want_photo:                     # standing still at the photo spot: take the picture
            pub.publish(Twist())
            take_photo(rospy)
            bug.photo_done()
        if done:                               # back in the start/end zone: stop
            rospy.loginfo('Mission finished at maze (%.2f, %.2f)', x, y)
            break
        rate.sleep()

    stop_robot()                               # make sure the robot is stopped


if __name__ == '__main__':
    try:
        move()
    except Exception as e:                     # rospy.ROSInterruptException etc.
        print(e)
