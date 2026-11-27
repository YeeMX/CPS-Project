#!/usr/bin/env python
# -*- coding: utf-8 -*-
from __future__ import print_function, division
import math

# ------------------------------------------------------------------ parameters
REAL_ROBOT = False        # False: Gazebo simulation, True: real robot

GOAL_X = 1.8              # goal position in the map frame [m]
GOAL_Y = 0.0
GOAL_TOL = 0.05           # stop when distance to goal < 0.05 m
PASS_TOL = 0.10           # came closer than this and then moves away -> goal passed, stop

if REAL_ROBOT:
    SONAR_TOPIC = '/szar_ultrasonic/range'
    LIN_SPEED = 0.12      # [m/s] forward speed
    ANG_SPEED = 0.60      # [rad/s] in-place turning speed while avoiding
    MAX_ANG = 0.80        # [rad/s] angular velocity limit for aiming at the goal
else:
    SONAR_TOPIC = '/sonar_1'
    LIN_SPEED = 0.30
    ANG_SPEED = 1.00
    MAX_ANG = 1.20
MIN_LIN = 0.06 if REAL_ROBOT else 0.08    # [m/s] slowest speed when approaching the goal
MIN_ANG = 0.25            # [rad/s] slowest in-place rotation (avoid crawling)

OBSTACLE_DIST = 0.30      # [m] closer than this -> obstacle ahead
NEAR_GOAL = 0.50          # [m] closer than this to the goal -> use NEAR_OBSTACLE_DIST
NEAR_OBSTACLE_DIST = 0.18  # [m] obstacle distance used near the goal (the goal is close to a wall)
CLEAR_DIST = 0.60         # [m] front is regarded as free when range is larger than this
TOO_CLOSE = 0.15          # [m] closer than this -> back up a little while turning
BACK_SPEED = 0.05         # [m/s] reverse speed when too close to a wall / recovering
K_ANG = 1.5               # P gain of the in-place aiming
K_FWD = 0.8               # P gain of the heading correction while driving forward
MAX_FWD_ANG = 0.5         # [rad/s] limit of the correction while driving forward
K_DIST = 0.8              # speed near the goal = K_DIST * distance (limited by MIN_LIN..LIN_SPEED)
HEADING_TOL = 0.15        # [rad] rotate in place first if heading error is larger than this
AVOID_HEADING = 0.5       # [rad] only treat sonar as "obstacle on the way" if goal is roughly ahead
TURN_MIN = 0.40           # [rad] minimum turning angle when avoiding
TURN_EXTRA = 0.40         # [rad] keep turning this much after the front is free (body clears corner)
EXTRA_STEP = 0.25         # [rad] extra turning added for every consecutive time the robot got stuck
TURN_RELAX = 1.5 * math.pi  # [rad] turned this much without finding free space -> relax threshold
TURN_TIMEOUT = 15.0       # [s] turning too long -> flip turning direction
FOLLOW_DIST = 0.55        # [m] drive this far after turning away
FOLLOW_TIMEOUT = 10.0     # [s] but never longer than this
TURN_DIR = -1.0           # -1: turn right (clockwise), +1: turn left

STUCK_TIME = 2.0          # [s] commanded forward for this long ...
STUCK_DIST = 0.03         # [m] ... but moved less than this -> robot is stuck
RECOVER_TIME = 1.5        # [s] back straight up for this long after being stuck

GO_TO_GOAL, TURN_AWAY, FOLLOW, RECOVER = 'GO_TO_GOAL', 'TURN_AWAY', 'FOLLOW', 'RECOVER'


def norm_angle(a):
    """wrap angle to [-pi, pi]"""
    return math.atan2(math.sin(a), math.cos(a))


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class Bug0(object):
    """Pure decision logic (no ROS inside) so that it can be tested offline."""

    def __init__(self):
        self.state = GO_TO_GOAL
        self.turn_dir = TURN_DIR   # current turning direction (may be flipped when stuck)
        self.turned = 0.0          # accumulated turning angle in TURN_AWAY
        self.free_at = None        # accumulated angle at which the front became free
        self.extra = TURN_EXTRA    # extra angle to turn after the front became free
        self.last_yaw = 0.0        # yaw of previous step (to accumulate the turned angle)
        self.turn_start = 0.0      # time when TURN_AWAY started
        self.follow_start = None   # (time, x, y) when FOLLOW started
        self.recover_end = 0.0     # time at which RECOVER ends
        self.stuck_count = 0       # how many times in a row the robot got stuck
        self.ref = None            # (time, x, y) reference for the stuck detection
        self.best_dist = float('inf')   # smallest distance to the goal seen so far

    def _start_turn(self, yaw, now):
        """switch to TURN_AWAY and reset the turning bookkeeping"""
        self.state = TURN_AWAY
        self.turned = 0.0
        self.free_at = None
        self.extra = TURN_EXTRA
        self.last_yaw = yaw
        self.turn_start = now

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
        self.ref = (now, x, y)           # moved enough: start a new observation window
        return False

    def step(self, x, y, yaw, rng, now):
        """Return (linear_x, angular_z, reached_goal)."""
        dx, dy = GOAL_X - x, GOAL_Y - y
        dist = math.hypot(dx, dy)                      # distance to goal
        if dist < GOAL_TOL:                            # goal reached -> stop
            return 0.0, 0.0, True
        if self.best_dist < PASS_TOL and dist > self.best_dist + 0.03:
            return 0.0, 0.0, True                      # we were (almost) on the goal and move away: stop
        self.best_dist = min(self.best_dist, dist)
        heading_err = norm_angle(math.atan2(dy, dx) - yaw)   # goal direction - robot heading
        obst = NEAR_OBSTACLE_DIST if dist < NEAR_GOAL else OBSTACLE_DIST

        v, w = 0.0, 0.0
        if self.state == GO_TO_GOAL:
            # near the goal a small sideways error is allowed (aim at the goal "disc")
            tol = max(HEADING_TOL, math.atan2(0.8 * GOAL_TOL, dist))
            if rng < obst and abs(heading_err) < AVOID_HEADING:
                # obstacle in front while (almost) facing the goal -> avoid it
                self._start_turn(yaw, now)
            elif abs(heading_err) > tol:
                # not facing the goal: rotate in place towards the goal
                w = math.copysign(clip(K_ANG * abs(heading_err), MIN_ANG, MAX_ANG), heading_err)
            else:
                v = clip(K_DIST * dist, MIN_LIN, LIN_SPEED)    # free way: move forward (slow down near goal)
                w = clip(K_FWD * heading_err, -MAX_FWD_ANG, MAX_FWD_ANG)

        elif self.state == TURN_AWAY:
            self.turned += abs(norm_angle(yaw - self.last_yaw))   # accumulate turned angle
            self.last_yaw = yaw
            # in a tight corner nothing may be farther than CLEAR_DIST: relax the threshold
            need = CLEAR_DIST if self.turned < TURN_RELAX else OBSTACLE_DIST + 0.10
            if self.turned >= TURN_MIN and rng > need:
                if self.free_at is None:
                    self.free_at = self.turned         # the sonar ray just got free
                if self.turned - self.free_at >= self.extra:
                    self.state = FOLLOW                # body clears the corner -> drive forward
                    self.follow_start = (now, x, y)
                else:
                    w = self.turn_dir * ANG_SPEED      # keep turning a bit more
            else:
                self.free_at = None                    # blocked again: wait for free space again
                if now - self.turn_start > TURN_TIMEOUT:
                    self.turn_dir = -self.turn_dir     # turning too long: try the other side
                    self._start_turn(yaw, now)
                else:
                    w = self.turn_dir * ANG_SPEED      # keep turning away from the obstacle
                    if rng < TOO_CLOSE:
                        v = -BACK_SPEED                # too close to the wall: back up slightly

        elif self.state == FOLLOW:
            t0, x0, y0 = self.follow_start
            if rng < obst:
                self._start_turn(yaw, now)             # blocked again: turn again (no goal re-aim)
            elif math.hypot(x - x0, y - y0) >= FOLLOW_DIST or now - t0 > FOLLOW_TIMEOUT:
                self.state = GO_TO_GOAL                # followed far enough: head to goal again
                self.turn_dir = TURN_DIR               # restore default turning direction
                self.stuck_count = 0
            else:
                v = LIN_SPEED

        elif self.state == RECOVER:
            if now > self.recover_end:
                # the body touched a corner at the side: turn further away from it (same
                # direction as before, no full circle) before driving forward again
                self._start_turn(yaw, now)
                self.turned = TURN_MIN                 # the minimum turn was already done
                self.extra = TURN_EXTRA + EXTRA_STEP * self.stuck_count
            else:
                v = -BACK_SPEED                        # back straight off from the wall / corner

        # stuck detection: forward command but no displacement (body touches a corner)
        if self.state != RECOVER and self._stuck(v, x, y, now):
            self.stuck_count += 1
            if self.stuck_count >= 3:
                self.turn_dir = -self.turn_dir         # stuck again and again: try the other turning side
                self.stuck_count = 0
            self.state = RECOVER
            self.recover_end = now + RECOVER_TIME
            v, w = 0.0, 0.0

        return v, w, False


# ------------------------------------------------------------------ ROS part
range_value = 2.0          # latest ultrasonic range [m]
x_value = 0.0              # position from /amcl_pose
y_value = 0.0
yaw = 0.0                  # orientation from /amcl_pose
got_pose = False


def callback(msg):
    """ultrasonic range callback"""
    global range_value
    range_value = msg.range


def posecallback(msg):
    """amcl pose callback: position (x, y) and yaw (from quaternion)"""
    global x_value, y_value, yaw, got_pose
    x_value = msg.pose.pose.position.x
    y_value = msg.pose.pose.position.y
    q = msg.pose.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    got_pose = True


def move():
    import rospy
    from sensor_msgs.msg import Range
    from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
    from std_srvs.srv import Empty

    rospy.init_node('bug0', anonymous=True)
    rospy.Subscriber(SONAR_TOPIC, Range, callback)                           # ultrasonic sensor
    rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, posecallback)  # localization
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)                  # velocity command
    rate = rospy.Rate(10)                                                    # 10 Hz control loop

    # amcl only publishes a new pose after the robot moved a little; ask it for a fresh pose
    # several times per second so that the pose does not lag behind (optional, skipped if missing)
    refresh = None
    try:
        rospy.wait_for_service('/request_nomotion_update', timeout=2.0)
        refresh = rospy.ServiceProxy('/request_nomotion_update', Empty)
    except rospy.ROSException:
        rospy.logwarn('/request_nomotion_update not available: using the plain /amcl_pose')
    last_refresh = 0.0

    bug = Bug0()
    msg = Twist()

    while not rospy.is_shutdown():
        now = rospy.get_time()
        if refresh is not None and now - last_refresh > 0.3:
            last_refresh = now
            try:
                refresh()
            except rospy.ServiceException:
                pass
        if not got_pose:                       # wait for localization (use "2D Pose Estimate" in rviz if needed)
            rate.sleep()
            continue
        v, w, done = bug.step(x_value, y_value, yaw, range_value, now)
        msg.linear.x = v                       # forward velocity
        msg.angular.z = w                      # rotation velocity
        pub.publish(msg)
        if done:                               # goal reached: robot stopped
            rospy.loginfo('Goal reached at (%.2f, %.2f)', x_value, y_value)
            break
        rate.sleep()

    pub.publish(Twist())                       # make sure the robot is stopped


if __name__ == '__main__':
    try:
        move()
    except Exception as e:                     # rospy.ROSInterruptException etc.
        print(e)
