import tkinter as tk
import heapq
import math
from types import SimpleNamespace

WIDTH, HEIGHT = 1000, 700
TICK = 0.02                     # simulated seconds per update
ROBOT_SIZE = 48
BOX_SIZE = 64
MOVE_SPEED = 1.8
PUSH_SPEED = 1.2
ROTATION_SPEED = 0.055
ANGLE_TOLERANCE = math.radians(7)
POSITION_TOLERANCE = 5.0
DELIVERY_TOLERANCE = 12.0
SEGMENT = 16                    # push steps in one planned move
SAFE_GAP = 4.0                  # minimum space kept between bodies
MESSAGE_PERIOD = 0.5            # how often each robot broadcasts its status
SILENT_LIMIT = 3.0              # no message for this long: robot is powered off
STUCK_LIMIT = 4.0               # messages but no movement this long: physical fault
HOMES = {1: (150, 570), 2: (850, 570)}
BOX_STARTS = {"A": (250, 350), "B": (750, 350)}
DEFAULT_DROPS = {"A": (425, 110), "B": (575, 110)}

BUMPER = 8                      # rounded tip: the single point that touches the box
REACH = ROBOT_SIZE / 2 + BUMPER # robot centre to tip
STANDOFF = 26                   # gap left before the final drive into contact
MAX_OFFSET = 24                 # furthest contact point from the middle of a face
SLIDE_SPEED = 0.6
# Limit-surface constant of a uniformly loaded square box on a flat floor
FRICTION_C = 0.38 * BOX_SIZE


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def angle_difference(target, current):
    return (target - current + math.pi) % (2 * math.pi) - math.pi


def distance(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def push_box(box, contact_x, contact_y, vx, vy):
    """Quasi-static pushing (ellipsoidal limit surface, no slip at the contact).

    Push through the centre: the box slides straight.
    Push left of centre:     the box turns right.
    Push right of centre:    the box turns left.
    """
    rx, ry = contact_x - box.x, contact_y - box.y
    c2 = FRICTION_C ** 2
    denom = c2 + rx * rx + ry * ry
    box_vx = ((c2 + rx * rx) * vx + rx * ry * vy) / denom
    box_vy = (rx * ry * vx + (c2 + ry * ry) * vy) / denom
    spin = (rx * box_vy - ry * box_vx) / c2
    box.x += box_vx
    box.y += box_vy
    box.angle += spin


def corners(x, y, angle, size):
    h = size / math.sqrt(2)
    return [(x + h * math.cos(angle + math.pi / 4 + k * math.pi / 2),
             y + h * math.sin(angle + math.pi / 4 + k * math.pi / 2)) for k in range(4)]


def separation(p, q):
    """Gap between two squares in px (negative when they overlap)."""
    best = -1e9
    for poly in (p, q):
        for i in range(2):
            ax, ay = poly[i]
            bx, by = poly[i + 1]
            length = math.hypot(bx - ax, by - ay)
            nx, ny = (ay - by) / length, (bx - ax) / length
            a = [x * nx + y * ny for x, y in p]
            b = [x * nx + y * ny for x, y in q]
            best = max(best, min(b) - max(a), min(a) - max(b))
    return best


class Box:
    def __init__(self, name, x, y, drop_x, drop_y):
        self.name = name
        self.x, self.y = x, y
        self.angle = 0.0
        self.drop_x, self.drop_y = drop_x, drop_y
        self.done = False
        self.assigned_robot = None

    @property
    def pos(self):
        return self.x, self.y


class Robot:
    def __init__(self, number):
        self.number = number
        self.x, self.y = HOMES[number]
        self.angle = -math.pi / 2
        self.powered = True       # False: switched off, sends and receives nothing
        self.motors_ok = True     # False: hears signals but cannot move
        self.flagged = None       # fault that the others have detected
        self.mode = "idle"
        self.box = None
        self.face = 0
        self.path = []            # robot's own route
        self.plan = []            # planned pushes: (face, contact offset, steps)
        self.banned = {}          # box face -> time until which not to retry it
        self.blocked_at = -99.0   # last time it had to wait for a clear path
        self.blocks = 0           # waits since it last started a push
        self.creeps = 0           # small moves made to get room for turning
        self.replan_at = 0.0
        self.target = None
        self.offset = 0.0
        self.gap = 0.0
        self.peers = {}           # what this robot has heard from the others
        self.note = "Waiting"

    @property
    def pos(self):
        return self.x, self.y

    @property
    def home(self):
        return HOMES[self.number]

    @property
    def working(self):
        return self.powered and self.motors_ok


class Swarm:
    """Robots, boxes and their logic. No graphics in here."""

    def __init__(self, drops=None):
        drops = drops or DEFAULT_DROPS
        self.now = 0.0
        self.coordination = "decentralised"
        self.robots = [Robot(1), Robot(2)]
        self.boxes = [Box(n, *BOX_STARTS[n], *drops[n]) for n in ("A", "B")]
        self.log = []
        self.reports = []         # fault reports waiting to be shown
        self.scheduled = []       # (time, robot number, fault type)
        self.central = {}         # central controller's view of the robots
        self.started = False
        self.next_message = 0.0

    def say(self, text):
        self.log.append(f"{self.now:6.1f}s  {text}")
        del self.log[:-200]

    def robot(self, number):
        return self.robots[number - 1]

    # ---------- tasks ----------
    def start(self):
        """Central controller hands out the first tasks."""
        self.started = True
        free = list(self.robots)
        for box in self.boxes:
            usable = [r for r in free if r.working]
            if usable:
                r = min(usable, key=lambda r: distance(r.pos, box.pos))
                free.remove(r)
                self.give_task(r, box)
        self.broadcast()

    def give_task(self, robot, box):
        box.assigned_robot = robot.number
        robot.box, robot.path = box, []
        robot.mode, robot.replan_at = "approach", 0.0
        robot.plan, robot.banned = [], {}
        self.say(f"Task box {box.name} -> R{robot.number}, drop ({box.drop_x:.0f}, {box.drop_y:.0f})")

    def set_drop(self, box, x, y):
        """Move a drop point. Returns a reason if the point is not allowed."""
        other = next(b for b in self.boxes if b is not box)
        if box.done:
            return f"Box {box.name} is already delivered. Press Reset first."
        if not (70 <= x <= WIDTH - 70 and 100 <= y <= 590):
            return "Too close to the edge."
        if any(distance((x, y), home) < 110 for home in HOMES.values()):
            return "Too close to a robot parking place."
        if distance((x, y), (other.drop_x, other.drop_y)) < 110:
            return "Too close to the other drop point."
        if distance((x, y), other.pos) < 110:
            return f"Too close to box {other.name}."
        box.drop_x, box.drop_y = x, y
        for r in self.robots:
            if r.box is box:
                r.plan, r.path, r.replan_at = [], [], 0.0
                if r.working:
                    r.mode = "approach"
        self.say(f"New drop point for box {box.name}: ({x:.0f}, {y:.0f})")
        return None

    # ---------- faults ----------
    def fail(self, number, kind):
        robot = self.robot(number)
        if kind == "off" and robot.powered:
            robot.powered = False
            robot.mode, robot.note = "off", "Powered off"
            self.say(f"[fault injected] R{number} powered OFF")
        elif kind == "physical" and robot.working:
            robot.motors_ok = False
            robot.mode, robot.note = "stuck", "Signal OK, cannot move"
            self.say(f"[fault injected] R{number} physical fault")

    # ---------- communication ----------
    def status_of(self, r):
        # Coordinates come from the central localisation system (overhead camera)
        return {"id": r.number, "x": r.x, "y": r.y, "angle": r.angle, "mode": r.mode,
                "waiting": r.working and self.now - r.blocked_at < 2.0,
                "box": r.box.name if r.box else None,
                "drop": (r.box.drop_x, r.box.drop_y) if r.box else None}

    def remember(self, memory, msg):
        old = memory.get(msg["id"])
        # A healthy robot that says it is waiting for space is not broken
        changed = (old is None or msg["waiting"] or old["msg"]["box"] != msg["box"]
                   or distance((msg["x"], msg["y"]), old["anchor"][:2]) > 4
                   or abs(angle_difference(msg["angle"], old["anchor"][2])) > math.radians(5))
        memory[msg["id"]] = {
            "msg": msg, "heard": self.now,
            "moved": self.now if changed else old["moved"],
            "anchor": (msg["x"], msg["y"], msg["angle"]) if changed else old["anchor"]}

    def broadcast(self):
        for sender in self.robots:
            if not sender.powered:
                continue
            msg = self.status_of(sender)
            self.remember(self.central, msg)
            for other in self.robots:
                if other is not sender and other.powered:
                    self.remember(other.peers, msg)
            if sender.box:
                self.say(f"R{sender.number} msg: pos ({msg['x']:.0f},{msg['y']:.0f}) "
                         f"box {msg['box']} drop ({msg['drop'][0]:.0f},{msg['drop'][1]:.0f}) {msg['mode']}")

    def diagnose(self, entry):
        if self.now - entry["heard"] > SILENT_LIMIT:
            return "off"
        if entry["msg"]["box"] and self.now - entry["moved"] > STUCK_LIMIT:
            return "physical"
        return None

    def report_fault(self, failed, kind, detected_by):
        failed.flagged = kind
        reason = ("no messages received: powered off" if kind == "off"
                  else "messages received but no movement: physical fault")
        self.say(f"{detected_by}: R{failed.number} {reason}")
        self.reports.append(
            f"Robot {failed.number} fault\n\nDetected by: {detected_by}\nReason: {reason}\n"
            f"Position: ({failed.x:.0f}, {failed.y:.0f})\n"
            f"Unfinished task: {'box ' + failed.box.name if failed.box else 'none'}\n"
            f"Time: {self.now:.1f} s")

    def release_task(self, failed):
        box = failed.box
        if box:
            box.assigned_robot = None
            failed.box = None
            if failed.working:
                failed.mode, failed.path = "return", []
            if failed.powered:
                self.say(f"R{failed.number}: task release received, box {box.name} given up")
                failed.note = "Cannot move; task released"
        return box

    def reallocate_decentralised(self):
        """A robot that has finished its own task checks on the others."""
        for me in self.robots:
            if not me.working or me.box or me.mode not in ("idle", "parked", "return"):
                continue
            for number, entry in me.peers.items():
                failed, name = self.robot(number), entry["msg"]["box"]
                if not name or not failed.box or failed.box.name != name:
                    continue
                kind = self.diagnose(entry)
                if kind:
                    self.report_fault(failed, kind, f"R{me.number}")
                    box = self.release_task(failed)
                    self.say(f"R{me.number} takes over box {box.name}")
                    self.give_task(me, box)
                    break

    def reallocate_centralised(self):
        """The central controller watches every robot and reassigns tasks."""
        for number, entry in self.central.items():
            failed = self.robot(number)
            if failed.flagged or not failed.box:
                continue
            kind = self.diagnose(entry)
            if kind:
                self.report_fault(failed, kind, "Central controller")
                self.release_task(failed)
        for box in self.boxes:
            if box.done or box.assigned_robot:
                continue
            free = [r for r in self.robots if r.working and not r.box
                    and r.mode in ("idle", "parked", "return")]
            if free:
                r = min(free, key=lambda r: distance(r.pos, box.pos))
                self.say(f"Central controller reassigns box {box.name} to R{r.number}")
                self.give_task(r, box)

    # ---------- collision safety ----------
    def safe(self, robot, pose, box_pose=None):
        """May the robot (and the box it pushes) move to this pose?

        A move is refused if it brings either of them within SAFE_GAP of another
        robot or box. Moving away from something already close is allowed.
        """
        moving = [(corners(robot.x, robot.y, robot.angle, ROBOT_SIZE),
                   corners(*pose, ROBOT_SIZE))]
        box = robot.box
        if box_pose:
            moving.append((corners(box.x, box.y, box.angle, BOX_SIZE),
                           corners(*box_pose, BOX_SIZE)))
        others = [corners(o.x, o.y, o.angle, ROBOT_SIZE) for o in self.robots if o is not robot]
        others += [corners(b.x, b.y, b.angle, BOX_SIZE) for b in self.boxes if b is not box]
        for old, new in moving:
            for other in others:
                gap = separation(new, other)
                if gap < SAFE_GAP and gap < separation(old, other) - 1e-6:
                    return False
        # The robot body must not enter its own box either
        if box and not box_pose:
            own = corners(box.x, box.y, box.angle, BOX_SIZE)
            gap = separation(moving[0][1], own)
            if gap < 1 and gap < separation(moving[0][0], own) - 1e-6:
                return False
        return True

    # ---------- path planning ----------
    def find_path(self, start, goal, obstacles, bounds):
        """A* on a 10 px grid. obstacles = [(x, y, clearance)]. None if unreachable."""
        cell = 10
        x0, x1, y0, y1 = bounds
        # If we already start close to an obstacle we may move away, never closer
        obstacles = [(x, y, min(c, distance(start, (x, y)) - 8)) for x, y, c in obstacles]

        def blocked(x, y):
            if not (x0 <= x <= x1 and y0 <= y <= y1):
                return True
            return any(math.hypot(x - ox, y - oy) < c for ox, oy, c in obstacles)

        a = (round(start[0] / cell), round(start[1] / cell))
        end = (round(goal[0] / cell), round(goal[1] / cell))
        queue, came, cost = [(0.0, 0.0, a)], {a: None}, {a: 0.0}
        while queue:
            _, g, node = heapq.heappop(queue)
            if distance(node, end) <= 1.5:
                path = [goal]
                while node != a:
                    path.append((node[0] * cell, node[1] * cell))
                    node = came[node]
                return path[::-1]
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nxt = (node[0] + dx, node[1] + dy)
                    new = g + math.hypot(dx, dy)
                    if nxt == node or new >= cost.get(nxt, 1e9):
                        continue
                    p = (nxt[0] * cell, nxt[1] * cell)
                    if blocked(*p):
                        continue
                    cost[nxt], came[nxt] = new, node
                    heapq.heappush(queue, (new + distance(nxt, end), new, nxt))
        return None

    def robot_obstacles(self, robot):
        return ([(b.x, b.y, 84) for b in self.boxes]
                + [(o.x, o.y, 74) for o in self.robots if o is not robot])

    def robot_path(self, robot, goal):
        return self.find_path(robot.pos, goal, self.robot_obstacles(robot),
                              (30, WIDTH - 30, 75, HEIGHT - 50))

    def face_angle(self, box, face):
        return box.angle + face * math.pi / 2

    def push_pose(self, x, y, angle, offset, face, wanted):
        """One push step: the new box pose, robot pose and contact offset."""
        offset += clamp(wanted - offset, -SLIDE_SPEED, SLIDE_SPEED)
        a = angle + face * math.pi / 2
        fx, fy = math.cos(a), math.sin(a)
        trial = SimpleNamespace(x=x, y=y, angle=angle)
        push_box(trial, x - fx * BOX_SIZE / 2 - fy * offset, y - fy * BOX_SIZE / 2 + fx * offset,
                 fx * PUSH_SPEED, fy * PUSH_SPEED)
        a = trial.angle + face * math.pi / 2
        fx, fy = math.cos(a), math.sin(a)
        d = BOX_SIZE / 2 + REACH
        return ((trial.x, trial.y, trial.angle),
                (trial.x - fx * d - fy * offset, trial.y - fy * d + fx * offset, a), offset)

    def plan_push(self, robot):
        """Search for pushes that take the box to its drop point without touching anything.

        Every candidate is simulated with the real pushing model, checking both
        the box and the robot behind it. Returns [(face, offset, steps), ...].
        """
        box = robot.box
        goal = (box.drop_x, box.drop_y)
        boxes = [(b.x, b.y, corners(b.x, b.y, b.angle, BOX_SIZE))
                 for b in self.boxes if b is not box]
        robots = [(o.x, o.y, corners(o.x, o.y, o.angle, ROBOT_SIZE))
                  for o in self.robots if o is not robot]
        obstacles = boxes + robots
        gap = SAFE_GAP + 2

        # If the box already sits close to something, it may stay that close but no closer
        now = corners(box.x, box.y, box.angle, BOX_SIZE)
        limits = [min(gap, separation(now, other) - 0.3) for _, _, other in obstacles]

        def free(x, y, angle, size):
            if not (30 <= x <= WIDTH - 30 and 80 <= y <= HEIGHT - 45):
                return False
            square = None
            for (ox, oy, other), limit in zip(obstacles, limits):
                if math.hypot(x - ox, y - oy) < 98:
                    square = square or corners(x, y, angle, size)
                    if separation(square, other) < (limit if size == BOX_SIZE else gap):
                        return False
            return True

        def can_start(x, y, angle, face):
            a = angle + face * math.pi / 2
            d = BOX_SIZE / 2 + REACH + STANDOFF
            return free(x - math.cos(a) * d, y - math.sin(a) * d, a, ROBOT_SIZE)

        queue, seen, count = [], set(), 0
        for face in range(4):
            if robot.banned.get(face, 0) <= self.now and can_start(box.x, box.y, box.angle, face):
                h = distance(box.pos, goal)
                heapq.heappush(queue, (1.5 * h, count, 0.0, (box.x, box.y, box.angle), face, 0.0, ()))
                count += 1
        expanded = 0
        while queue and expanded < 5000:
            _, _, cost, pose, face, offset, plan = heapq.heappop(queue)
            key = (round(pose[0] / 14), round(pose[1] / 14),
                   round((pose[2] % (2 * math.pi)) / 0.26), face)
            if key in seen:
                continue
            seen.add(key)
            expanded += 1
            choices = [(face, w, 0.0) for w in (-MAX_OFFSET, -10, 0, 10, MAX_OFFSET)]
            choices += [(f, 0, 110.0) for f in range(4)
                        if f != face and plan and robot.banned.get(f, 0) <= self.now
                        and can_start(*pose, f)]
            for new_face, wanted, penalty in choices:
                state, off = pose, offset if new_face == face else 0.0
                for i in range(1, SEGMENT + 1):
                    state, rob, off = self.push_pose(*state, off, new_face, wanted)
                    done = math.hypot(state[0] - goal[0], state[1] - goal[1]) <= DELIVERY_TOLERANCE
                    if (i % 4 == 0 or done) and not (free(state[0], state[1], state[2], BOX_SIZE)
                                                     and free(*rob, ROBOT_SIZE)):
                        break
                    if done:
                        return list(plan) + [(new_face, wanted, i)]
                else:
                    g = cost + SEGMENT * PUSH_SPEED + penalty
                    h = math.hypot(state[0] - goal[0], state[1] - goal[1])
                    count += 1
                    heapq.heappush(queue, (g + 1.5 * h, count, g, state, new_face, off,
                                           plan + ((new_face, wanted, SEGMENT),)))
        return None

    def drive_to_face(self, robot, face):
        box = robot.box
        n = self.face_angle(box, face)
        d = BOX_SIZE / 2 + REACH + STANDOFF
        path = self.robot_path(robot, (box.x - math.cos(n) * d, box.y - math.sin(n) * d))
        if path:
            robot.face, robot.path = face, path
            robot.note = f"Driving to box {box.name}"
        return bool(path)

    def plan_approach(self, robot):
        box = robot.box
        if not robot.plan:
            robot.plan = self.plan_push(robot) or []
        if robot.plan and self.drive_to_face(robot, robot.plan[0][0]):
            return
        if robot.plan:
            robot.banned[robot.plan[0][0]] = self.now + 8.0   # cannot reach that side
        else:
            robot.banned.clear()
        robot.plan, robot.path = [], []
        robot.blocked_at = self.now
        robot.note = f"No clear way to box {box.name}"
        if distance(box.pos, (box.drop_x, box.drop_y)) < 40:
            self.finish_delivery(robot)

    # ---------- motion ----------
    def turn_towards(self, robot, angle):
        err = angle_difference(angle, robot.angle)
        aligned = abs(err) <= ANGLE_TOLERANCE
        new = angle if aligned else robot.angle + clamp(err, -ROTATION_SPEED, ROTATION_SPEED)
        if not self.safe(robot, (robot.x, robot.y, new)):
            # No room to turn: creep forwards or backwards to make space
            for way in (-PUSH_SPEED, PUSH_SPEED):
                x = robot.x + math.cos(robot.angle) * way
                y = robot.y + math.sin(robot.angle) * way
                if robot.creeps < 40 and self.safe(robot, (x, y, robot.angle)):
                    robot.x, robot.y = x, y
                    robot.creeps += 1
                    return False
            robot.creeps = 0
            self.yield_way(robot)
            return False
        robot.angle = new
        return aligned

    def yield_way(self, robot):
        """Something is in the way: drop this path and plan another shortly."""
        robot.blocked_at = self.now
        robot.path = []
        robot.replan_at = self.now + 0.3
        if robot.mode in ("align", "contact"):
            robot.banned[robot.face] = self.now + 8.0
            robot.mode = "approach"
        robot.blocks += 1
        if robot.blocks >= 4 and robot.mode == "approach" and robot.plan:
            # Keeps getting in the way on this route: try another side
            robot.banned[robot.plan[0][0]] = self.now + 12.0
            robot.plan, robot.blocks = [], 0

    def follow_path(self, robot):
        if not robot.path:
            return True
        tx, ty = robot.path[0]
        d = distance(robot.pos, (tx, ty))
        if d <= POSITION_TOLERANCE:
            robot.path.pop(0)
        elif self.turn_towards(robot, math.atan2(ty - robot.y, tx - robot.x)):
            step = min(MOVE_SPEED, d)
            x = robot.x + math.cos(robot.angle) * step
            y = robot.y + math.sin(robot.angle) * step
            if self.safe(robot, (x, y, robot.angle)):
                robot.x, robot.y = x, y
            else:
                self.yield_way(robot)
                return False
        return not robot.path

    def contact_frame(self, robot):
        n = self.face_angle(robot.box, robot.face)
        return (math.cos(n), math.sin(n)), (-math.sin(n), math.cos(n))

    def back_off(self, robot):
        robot.target = (robot.x - math.cos(robot.angle) * 30, robot.y - math.sin(robot.angle) * 30)
        robot.mode = "backoff"

    def control_robot(self, robot):
        if not robot.working or robot.mode in ("idle", "parked"):
            return
        box = robot.box
        if robot.mode == "approach":
            if not box:
                robot.mode, robot.path = "return", []
            elif not robot.path:
                if self.now >= robot.replan_at:
                    robot.replan_at = self.now + 1.0
                    self.plan_approach(robot)
            elif self.follow_path(robot):
                robot.mode = "align"
        elif robot.mode == "align":
            if self.turn_towards(robot, self.face_angle(box, robot.face)):
                f, r = self.contact_frame(robot)
                rel = (robot.x - box.x, robot.y - box.y)
                robot.offset = rel[0] * r[0] + rel[1] * r[1]
                robot.gap = max(0.0, -(rel[0] * f[0] + rel[1] * f[1]) - BOX_SIZE / 2 - REACH)
                robot.mode = "contact"
        elif robot.mode == "contact":
            step = min(PUSH_SPEED, robot.gap)
            f, r = self.contact_frame(robot)
            side = clamp(-robot.offset, -SLIDE_SPEED, SLIDE_SPEED)
            x, y = robot.x + f[0] * step + r[0] * side, robot.y + f[1] * step + r[1] * side
            if not self.safe(robot, (x, y, robot.angle)):
                self.yield_way(robot)
                return
            robot.x, robot.y = x, y
            robot.gap -= step
            robot.offset += side
            if robot.gap <= 0.01 and abs(robot.offset) <= 0.01:
                robot.mode, robot.replan_at, robot.blocks = "push", 0.0, 0
        elif robot.mode == "push":
            self.push_step(robot)
        elif robot.mode == "backoff":
            x = robot.x - math.cos(robot.angle) * PUSH_SPEED
            y = robot.y - math.sin(robot.angle) * PUSH_SPEED
            clear = self.safe(robot, (x, y, robot.angle))
            if clear:
                robot.x, robot.y = x, y
            if not clear or distance(robot.pos, robot.target) <= PUSH_SPEED:
                robot.mode = "approach" if box else "return"
                robot.path, robot.replan_at = [], 0.0
        elif robot.mode == "return":
            if not robot.path:
                if distance(robot.pos, robot.home) <= 2 * POSITION_TOLERANCE:
                    robot.mode, robot.note = "parked", "Parked"
                elif self.now >= robot.replan_at:
                    robot.replan_at = self.now + 1.0
                    robot.path = self.robot_path(robot, robot.home) or []
            else:
                self.follow_path(robot)

    def push_step(self, robot):
        box = robot.box
        if distance(box.pos, (box.drop_x, box.drop_y)) <= DELIVERY_TOLERANCE:
            self.finish_delivery(robot)
            return
        if not robot.plan:
            self.back_off(robot)
            return
        face, wanted, steps = robot.plan[0]
        if face != robot.face:      # the plan continues from another side
            self.back_off(robot)
            return
        pose, rob, offset = self.push_pose(box.x, box.y, box.angle, robot.offset, face, wanted)
        if not self.safe(robot, rob, pose):
            self.say(f"R{robot.number}: obstacle ahead, planning a way around")
            robot.plan = []
            self.back_off(robot)
            return
        box.x, box.y, box.angle = pose
        robot.x, robot.y, robot.angle = rob
        robot.offset = offset
        if steps > 1:
            robot.plan[0] = (face, wanted, steps - 1)
        else:
            robot.plan.pop(0)
        side = ("LEFT side, turns RIGHT" if offset < -3 else
                "RIGHT side, turns LEFT" if offset > 3 else "CENTRE, goes STRAIGHT")
        robot.note = f"Box {box.name}: pushing {side}"

    def finish_delivery(self, robot):
        box = robot.box
        box.done, box.assigned_robot, robot.box = True, None, None
        robot.plan = []
        robot.note = f"Box {box.name} delivered"
        self.say(f"R{robot.number} completed box {box.name}")
        self.back_off(robot)

    @property
    def finished(self):
        return all(b.done for b in self.boxes)

    def step(self):
        if not self.started:
            return
        self.now += TICK
        for item in [s for s in self.scheduled if s[0] <= self.now]:
            self.scheduled.remove(item)
            self.fail(item[1], item[2])
        for r in self.robots:
            self.control_robot(r)
        if self.now >= self.next_message:
            self.next_message = self.now + MESSAGE_PERIOD
            self.broadcast()
        if not self.finished:
            if self.coordination == "centralised":
                self.reallocate_centralised()
            else:
                self.reallocate_decentralised()


class SwarmSimulation:
    def __init__(self, root):
        self.root = root
        root.title("Swarm Robotics - Centralised Localisation, Task Reallocation")
        root.resizable(False, False)
        self.canvas = tk.Canvas(root, width=WIDTH, height=HEIGHT, bg="#f7f8fa", highlightthickness=0)
        self.canvas.pack(side="left")
        self.status = tk.StringVar()
        self.coordination = tk.StringVar(value="decentralised")
        self.fail_robot = tk.IntVar(value=1)
        self.fail_type = tk.StringVar(value="off")
        self.fail_delay = tk.StringVar(value="0")
        self.drops = dict(DEFAULT_DROPS)
        self.placing = None
        self._build_controls()
        self.canvas.bind("<Button-1>", self.on_click)
        self.reset()
        self.update()

    def _build_controls(self):
        panel = tk.Frame(self.root, width=320, padx=8, pady=6)
        panel.pack(side="left", fill="y")

        def section(title):
            frame = tk.LabelFrame(panel, text=title, padx=6, pady=3)
            frame.pack(fill="x", pady=3)
            return frame

        f = section("1. Drop points (press, then click the arena)")
        for name in ("A", "B"):
            tk.Button(f, text=f"Place drop for box {name}",
                      command=lambda n=name: self.choose_drop(n)).pack(fill="x", pady=1)

        f = section("2. Task reallocation")
        for value, label in (("decentralised", "Decentralised (robots check each other)"),
                             ("centralised", "Centralised (central controller)")):
            tk.Radiobutton(f, text=label, value=value, variable=self.coordination,
                           command=self.set_coordination).pack(anchor="w")

        f = section("3. Run")
        for text, command in (("Start", self.start), ("Pause / Resume", self.toggle_pause),
                              ("Reset", self.reset)):
            tk.Button(f, text=text, command=command).pack(side="left", expand=True, fill="x")

        f = section("4. Fail a robot")
        row = tk.Frame(f)
        row.pack(anchor="w")
        for n in (1, 2):
            tk.Radiobutton(row, text=f"Robot {n}", value=n, variable=self.fail_robot).pack(side="left")
        tk.Radiobutton(f, text="Powered off (no signal)", value="off",
                       variable=self.fail_type).pack(anchor="w")
        tk.Radiobutton(f, text="Physical fault (signal OK, cannot move)", value="physical",
                       variable=self.fail_type).pack(anchor="w")
        row = tk.Frame(f)
        row.pack(anchor="w")
        tk.Label(row, text="Fail after (seconds):").pack(side="left")
        tk.Spinbox(row, from_=0, to=120, width=5, textvariable=self.fail_delay).pack(side="left")
        tk.Button(f, text="Fail robot", command=self.schedule_failure).pack(fill="x", pady=2)

        tk.Label(panel, textvariable=self.status, wraplength=300, justify="left",
                 fg="#1d4ed8").pack(fill="x")
        f = section("Robot messages")
        self.log_box = tk.Text(f, width=46, height=14, font=("Consolas", 8), wrap="word")
        self.log_box.pack()

    def choose_drop(self, name):
        self.placing = name
        self.status.set(f"Click in the arena to place the drop point for box {name}")

    def on_click(self, event):
        if not self.placing:
            return
        box = self.swarm.boxes[0 if self.placing == "A" else 1]
        problem = self.swarm.set_drop(box, event.x, event.y)
        if problem:
            self.status.set(problem + " Click another place.")
            return
        self.drops[self.placing] = (event.x, event.y)
        self.status.set(f"Drop point for box {self.placing} set")
        self.placing = None

    def set_coordination(self):
        self.swarm.coordination = self.coordination.get()
        self.swarm.say(f"Reallocation mode: {self.swarm.coordination}")

    def start(self):
        if not self.swarm.started:
            self.swarm.start()
        self.paused = False
        self.status.set("Simulation running")

    def toggle_pause(self):
        self.paused = not self.paused
        self.status.set("Paused" if self.paused else "Simulation running")

    def reset(self):
        self.swarm = Swarm(self.drops)
        self.swarm.coordination = self.coordination.get()
        self.paused = False
        self.placing = None
        self.status.set("Place the drop points, then press Start")

    def schedule_failure(self):
        try:
            delay = max(0.0, float(self.fail_delay.get()))
        except ValueError:
            self.status.set("Enter the delay as a number of seconds")
            return
        number, kind = self.fail_robot.get(), self.fail_type.get()
        if delay == 0 and self.swarm.started:
            self.swarm.fail(number, kind)
        else:
            self.swarm.scheduled.append((self.swarm.now + delay, number, kind))
        self.status.set(f"Robot {number} fault set" + (f": in {delay:g} s" if delay else ""))

    def draw_apriltag_marker(self, cx, cy, tag_id, size=28):
        """Draw a high-contrast ID marker for the visual simulation.

        This is an illustrative marker pattern, not a standards-compliant
        AprilTag 36h11 code. Use genuine 36h11 marker images for camera detection.
        """
        c = self.canvas
        half = size / 2
        cell = size / 6
        pattern = [
            [1, 1, 1, 1, 1, 1],
            [1, 0, 1, 0, 0, 1],
            [1, 1, 0, 0, 1, 1],
            [1, 0, 0, 1, 0, 1],
            [1, 1, 1, 0, 1, 1],
            [1, 1, 1, 1, 1, 1],
        ]
        # Vary inner cells so each displayed marker has a distinct appearance.
        bit_positions = [(1, 1), (1, 4), (2, 2), (2, 3),
                         (3, 2), (3, 3), (4, 1), (4, 4)]
        for bit, (row, col) in enumerate(bit_positions):
            pattern[row][col] = (tag_id >> bit) & 1
        c.create_rectangle(cx-half, cy-half, cx+half, cy+half,
                           fill="white", outline="black", width=1)
        for row in range(6):
            for col in range(6):
                if pattern[row][col]:
                    x1 = cx - half + col * cell
                    y1 = cy - half + row * cell
                    c.create_rectangle(x1, y1, x1+cell, y1+cell,
                                       fill="black", outline="black")
        c.create_text(cx, cy + half + 9, text=f"ID {tag_id}",
                      fill="#111827", font=("Arial", 8, "bold"))

    def draw_plan(self, robot):
        """Dotted line: where the robot intends to push the box."""
        box = robot.box
        pose, offset, face = (box.x, box.y, box.angle), robot.offset, robot.face
        points = [box.x, box.y]
        for new_face, wanted, steps in robot.plan:
            if new_face != face:
                offset, face = 0.0, new_face
            for _ in range(steps):
                pose, _, offset = self.swarm.push_pose(*pose, offset, face, wanted)
            points.extend(pose[:2])
        if len(points) >= 4:
            self.canvas.create_line(*points, fill="#64748b", dash=(4, 4))

    def draw_robot(self, robot):
        c, half = self.canvas, ROBOT_SIZE / 2
        cos, sin = math.cos(robot.angle), math.sin(robot.angle)
        pts = []
        for lx, ly in [(-half, -half), (half, -half), (half, half), (-half, half)]:
            pts.extend((robot.x + lx * cos - ly * sin, robot.y + lx * sin + ly * cos))
        color = ("#4b5563" if not robot.powered else "#dc2626" if not robot.motors_ok
                 else "#16a34a" if robot.mode == "push" else "#2563eb")
        c.create_polygon(pts, fill=color, outline="#172554", width=2)
        tx, ty = robot.x + cos * (REACH - BUMPER / 2), robot.y + sin * (REACH - BUMPER / 2)
        c.create_line(robot.x + cos * half, robot.y + sin * half, tx, ty, fill="#facc15", width=4)
        c.create_oval(tx - 4, ty - 4, tx + 4, ty + 4, fill="#facc15", outline="#a16207")
        self.draw_apriltag_marker(robot.x, robot.y, 4 + robot.number, size=22)
        c.create_text(robot.x, robot.y - 40, text=f"R{robot.number}: {robot.mode}", fill="#111827")

    def draw(self):
        c = self.canvas
        c.delete("all")
        for tx, ty, tag_id in [(45, 75, 1), (955, 75, 2), (955, 625, 3), (45, 625, 4)]:
            self.draw_apriltag_marker(tx, ty, tag_id, size=30)
        for box in self.swarm.boxes:
            c.create_rectangle(box.drop_x - 40, box.drop_y - 40, box.drop_x + 40, box.drop_y + 40,
                               fill="#dcfce7", outline="#15803d", width=2, dash=(5, 3))
            c.create_text(box.drop_x, box.drop_y - 48, text=f"DROP {box.name}",
                          fill="#166534", font=("Arial", 10, "bold"))
        for box in self.swarm.boxes:
            pts = []
            for k in range(4):
                a = box.angle + math.pi / 4 + k * math.pi / 2
                pts.extend((box.x + math.cos(a) * BOX_SIZE / math.sqrt(2),
                            box.y + math.sin(a) * BOX_SIZE / math.sqrt(2)))
            c.create_polygon(pts, fill="#86efac" if box.done else "#f59e0b",
                             outline="#78350f", width=2)
            c.create_text(box.x, box.y - 20, text=f"BOX {box.name}", font=("Arial", 10, "bold"))
            self.draw_apriltag_marker(box.x, box.y + 8, 7 if box.name == "A" else 8, size=22)
        for robot in self.swarm.robots:
            if robot.working and robot.box and robot.plan:
                self.draw_plan(robot)
            self.draw_robot(robot)
        info = "   ".join(f"R{r.number}: {r.note}" for r in self.swarm.robots)
        c.create_text(500, 675, text=info, fill="#334155", width=950)

    def update(self):
        swarm = self.swarm
        if not self.paused:
            swarm.step()
            if swarm.started and swarm.finished:
                self.status.set("All boxes delivered")
            elif swarm.started and not any(r.working for r in swarm.robots):
                self.status.set("No working robot left. Press Reset.")
        self.draw()
        text = "\n".join(swarm.log[-60:])
        if self.log_box.get("1.0", "end-1c") != text:
            self.log_box.delete("1.0", "end")
            self.log_box.insert("1.0", text)
            self.log_box.see("end")
        while swarm.reports:
            self.show_report(swarm.reports.pop(0))
        self.root.after(int(TICK * 1000), self.update)

    def show_report(self, report):
        win = tk.Toplevel(self.root)
        win.title("Fault report")
        tk.Label(win, text=report, justify="left", padx=20, pady=15).pack()
        tk.Button(win, text="Close", command=win.destroy).pack(pady=(0, 10))


def main():
    root = tk.Tk()
    SwarmSimulation(root)
    root.mainloop()


if __name__ == "__main__":
    main()
