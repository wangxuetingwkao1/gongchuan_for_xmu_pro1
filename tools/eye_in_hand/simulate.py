"""Eye-in-hand mission rehearsal. Run 'python simulate.py --help' offline.

All geometry, tolerances, speeds and servo times below are simulation fixtures.
Vectors are planar millimetres in a station frame. Yaw is counter-clockwise.
Ground truth is used only by the virtual camera, contact model and diagnostics.
"""
import argparse
import csv
from dataclasses import dataclass, field
from math import atan2, cos, degrees, pi, radians, sin


DT = 0.025
FRAME_PERIOD = 2                    # 20 Hz camera, 40 Hz plant
MAX_FRAME_AGE = 0.15                # exposure time, in simulated seconds
LOOK_Z = 140.0
CAMERA_OFFSET = complex(14, -7)     # claw to optical centre, in wrist axes
CONTACT_Z = {"grab": 18, "place": 8, "back": 18, "stack": 43}
SERVO_DWELL = 0.20                  # timed qualification; no physical feedback
RING_PITCH = 74.0
ROW_HEADING_AGE = 45.0             # fixture budget for single-neighbour prediction
DISK_STOP_AFTER = 1.75             # seconds after arrival, moving-then-still fixture
SETTLED_OFFSET = complex(6, 0)      # bottom-offset fixture, station frame in mm
TRACK_SCENARIOS = ("moving", "moving-lost", "moving-jump", "moving-range", "moving-close-loss")
CAPTURE_MARGIN = 3.5               # fixture: allowable lateral error over jaw closing


def unit(angle):
    return complex(cos(angle), sin(angle))


def bearing(vector):
    return atan2(vector.imag, vector.real)


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def cap(value, limit):
    return max(-limit, min(limit, value))


def limit_vec(value, limit):
    return value if abs(value) <= limit else value * (limit / abs(value))


class MotionTrack:
    """Local constant-acceleration extrapolation of the last three image measurements.

    Input is one colour in the station frame, transformed with each exposure pose.
    The model knows neither turntable centre nor angular speed.
    """
    def __init__(self):
        self.samples = []
        self.velocity = self.acceleration = 0j

    def add(self, stamp, position):
        if self.samples and not 0 < stamp - self.samples[-1][0] <= MAX_FRAME_AGE:
            self.samples.clear()
        self.samples = (self.samples + [(stamp, position)])[-3:]
        if len(self.samples) == 3:
            (t0, p0), (t1, p1), (t2, p2) = self.samples
            v1 = (p1 - p0) / (t1 - t0)
            v2 = (p2 - p1) / (t2 - t1)
            self.acceleration = 2 * (v2 - v1) / (t2 - t0)
            self.velocity = v2 + .5 * self.acceleration * (t2 - t1)

    def predict(self, now):
        stamp, point = self.samples[-1]
        dt = now - stamp
        return (point + self.velocity * dt + .5 * self.acceleration * dt * dt,
                self.velocity + self.acceleration * dt)


@dataclass
class Plant:
    base: complex = 0j
    radius: float = 128.0
    yaw: float = 0.0
    z: float = LOOK_Z
    base_v: complex = 0j
    radius_v: float = 0.0
    yaw_v: float = 0.0
    z_v: float = 0.0

    @property
    def claw(self):
        return self.base + self.radius * unit(self.yaw)

    def stop(self):
        self.base_v = 0j
        self.radius_v = self.yaw_v = self.z_v = 0.0

    def align(self, error):
        # One commanded tool velocity, split across base translation, rack and yaw.
        velocity = limit_vec(4.0 * error, 125.0)
        share = 0.48 if abs(error) > 25 else 0.18
        self.planar_velocity(velocity, share)

    def planar_velocity(self, velocity, share):
        self.base_v = share * velocity
        wrist_v = (1 - share) * velocity / unit(self.yaw)
        self.radius_v = cap(wrist_v.real, 95)
        self.yaw_v = cap(wrist_v.imag / self.radius, radians(80))
        # At an arm limit give the remaining planar request to the chassis.
        if share and ((self.radius <= 61 and self.radius_v < 0)
                or (self.radius >= 224 and self.radius_v > 0)):
            self.base_v += self.radius_v * unit(self.yaw)
            self.radius_v = 0

    def joint_pose(self, radius, yaw, z):
        self.radius_v = cap(6 * (radius - self.radius), 135)
        self.yaw_v = cap(7 * wrap(yaw - self.yaw), radians(145))
        self.height(z)
        return (abs(radius - self.radius) < 1.0
                and abs(wrap(yaw - self.yaw)) < radians(.6)
                and abs(self.z - z) < .8)

    def height(self, target):
        self.z_v = cap(7 * (target - self.z), 160)
        return abs(self.z - target) < .8

    def tick(self):
        self.base += self.base_v * DT
        self.radius = max(60, min(225, self.radius + self.radius_v * DT))
        self.yaw = wrap(self.yaw + self.yaw_v * DT)
        self.z += self.z_v * DT


@dataclass
class Frame:
    seq: int
    exposed: float
    optical_xy: complex
    yaw: float
    rings: dict
    blocks: dict

    def world(self, image_xy):
        # Calibrated metric image-plane vector at this height; exposure pose matters.
        return self.optical_xy + image_xy * unit(self.yaw)


@dataclass
class RingMap:
    centre: complex = 0j
    axis: complex = 0j
    pairs: int = 0
    singles: int = 0
    updated: float = -1
    last_pair: float = -1

    def update(self, points, stamp):
        ids = sorted(points)
        if len(ids) >= 2:
            left, right = ids[0], ids[-1]
            difference = points[right] - points[left]
            expected = (right - left) * RING_PITCH
            if abs(abs(difference) - expected) > 8:
                return
            self.axis = difference / abs(difference)
            self.pairs += 1
            self.last_pair = stamp
        elif len(ids) == 1 and self.axis and stamp - self.last_pair <= ROW_HEADING_AGE:
            self.singles += 1          # one identified ring only updates translation
        else:
            return
        self.centre = sum(points[i] - (i - 2) * RING_PITCH * self.axis
                          for i in ids) / len(ids)
        self.updated = stamp

    def position(self, ring):
        return self.centre + (ring - 2) * RING_PITCH * self.axis


@dataclass
class Scene:
    station: str
    scenario: str
    blocks: dict = field(default_factory=dict)  # colour -> physical pocket or ground ring
    hidden_rings: set = field(default_factory=set)
    entered_at: float = 0.0
    speed_change_at: float = None

    def ring(self, ring):
        return complex(152, 4) + (ring - 2) * RING_PITCH * unit(radians(77))

    def block(self, color, now):
        if self.station == "raw":
            elapsed = now - self.entered_at
            rotation = 0.0
            if self.scenario in TRACK_SCENARIOS or self.scenario == "moving-hold":
                rotation = .95 * elapsed
                if self.speed_change_at is not None:
                    rotation += 2.55 * max(0, now - self.speed_change_at)
            elif self.scenario == "moving-then-still":
                rotation = .95 * min(elapsed, DISK_STOP_AFTER)
            pocket = self.blocks[color]
            center = 149 + (133j if self.scenario == "edge-search" else 0j)
            return center + 67 * unit(rotation + 2 * pi * (pocket - 1) / 3)
        centre = self.ring(self.blocks[color])
        if self.scenario == "bottom-offset":
            centre += SETTLED_OFFSET
        return centre

    def expose(self, plant, seq, now, completed, action):
        if (self.scenario == "moving-jump" and action == "grab"
                and plant.z < 100 and self.speed_change_at is None):
            self.speed_change_at = now
        yaw = plant.yaw
        assumed_optical = plant.claw + CAMERA_OFFSET * unit(yaw)
        optical = assumed_optical + (7 * unit(yaw) if self.scenario == "bias-7mm" else 0j)
        radius = 40 + .72 * plant.z

        def project(target):
            image = (target - optical) / unit(yaw)
            return image if abs(image) < radius else None

        rings, blocks = {}, {}
        if self.station != "raw":
            for ring in (1, 2, 3):
                if ring in self.hidden_rings:
                    continue
                cover_z = 80 if self.scenario == "early-cover" else CONTACT_Z["place"] + 9
                if (action == "place" and plant.z < cover_z
                        and abs(self.ring(ring) - plant.claw) < 20):
                    continue
                point = project(self.ring(ring))
                if point is not None:
                    rings[ring] = point
            if self.scenario == "one-ring" and completed and rings:
                # After first transfer, only one of the unobstructed IDs is observable.
                ring = min(rings, key=lambda i: abs(rings[i]))
                rings = {ring: rings[ring]}
            if self.scenario == "all-hidden" and completed:
                rings = {}
        for color in self.blocks:
            point = project(self.block(color, now))
            if point is not None:
                blocks[color] = point
        return Frame(seq, now, assumed_optical, yaw, rings, blocks)


class Run:
    def __init__(self, scenario):
        self.scenario = scenario
        self.tick = 0
        self.plant = Plant()
        self.tray = {}
        self.holding = None
        self.pending = None
        self.seq = 0
        self.camera_tick = -1
        self.last_seq = -1
        self.last_exposure = -1
        self.completed = []
        self.events = []
        self.results = []
        self.rejected_frames = 0
        self.gaps = 0
        self.bounded_finishes = 0
        self.drop_seen = False
        self.total_pairs = self.total_singles = 0
        self.closing = False
        self.captures = []           # test-only independent motion / contact audit

    @property
    def now(self):
        return self.tick * DT

    def event(self, state, detail=""):
        self.events.append((round(self.now, 3), self.batch + 1, self.scene.station,
                            self.action, self.color, self.slot, self.ring, state, detail,
                            round(self.plant.base.real, 2), round(self.plant.base.imag, 2),
                            round(self.plant.radius, 2), round(degrees(self.plant.yaw), 2),
                            round(self.plant.z, 2), self.last_seq))

    def step(self):
        self.plant.tick()
        self.tick += 1

    def observation(self):
        if self.tick % FRAME_PERIOD or self.camera_tick == self.tick:
            return None
        self.camera_tick = self.tick
        frame = self.pending             # fixed one-camera-period delivery latency
        self.seq += 1
        self.pending = self.scene.expose(self.plant, self.seq, self.now, self.station_count, self.action)
        first_pick = self.batch == 0 and self.action == "grab" and self.slot == 1
        if first_pick and ((self.scenario == "moving-lost" and self.plant.z < 95)
                           or (self.scenario == "moving-close-loss" and self.closing)):
            self.pending = None       # injected camera outage, including newly exposed frame
            return None
        if self.scenario == "dropout" and first_pick:
            if 12 <= self.tick - self.align_start < 52:
                self.drop_seen = True
                return None
        if self.scenario == "replay" and first_pick:
            if self.first_replay is None and frame is not None:
                self.first_replay = frame
            frame = self.first_replay
        if frame is None:
            return None
        age = self.now - frame.exposed
        if (frame.seq <= self.last_seq or frame.exposed <= self.last_exposure
                or not 0 <= age <= MAX_FRAME_AGE):
            self.rejected_frames += 1
            return None
        self.last_seq = frame.seq
        self.last_exposure = frame.exposed
        pairs, singles = self.map.pairs, self.map.singles
        self.map.update({i: frame.world(p) for i, p in frame.rings.items()}, frame.exposed)
        self.total_pairs += self.map.pairs - pairs
        self.total_singles += self.map.singles - singles
        return frame

    def joint(self, state, radius, yaw, z):
        self.event(state)
        for _ in range(180):
            self.plant.stop()
            if self.plant.joint_pose(radius, yaw, z):
                self.plant.stop()
                return
            self.step()
        raise RuntimeError("joint did not settle")

    def servo(self, name):
        self.plant.stop()
        self.event(name, "timed servo; no measured jaw angle")
        for _ in range(round(SERVO_DWELL / DT)):
            self.step()

    def tray_move(self, take):
        # One fixed pickup pose relative to base, tray servo indexes by task slot.
        self.event("tray-index", str(self.slot))
        self.servo("tray-index-dwell")
        self.joint("tray-above", 77, radians(134), LOOK_Z)
        self.joint("tray-contact-height", 77, radians(134), 55)
        if take:
            if self.tray.get(self.slot) != self.color or self.holding is not None:
                raise RuntimeError("wrong tray inventory during pickup")
            self.servo("tray-close")
            self.holding = self.tray.pop(self.slot)
        else:
            if self.slot in self.tray or self.holding != self.color:
                raise RuntimeError("wrong tray inventory during release")
            self.servo("tray-open")
            self.tray[self.slot], self.holding = self.holding, None
        self.joint("tray-clear", 77, radians(134), LOOK_Z)

    def observed_target(self, frame):
        if self.action != "place":
            point = frame.blocks.get(self.color)
            return (frame.world(point) if point is not None else None), False
        if not self.map.axis:
            return None, False
        point = frame.rings.get(self.ring)
        if point is not None:
            return frame.world(point), False
        if frame.rings and abs(self.map.updated - frame.exposed) < 1e-6:
            return self.map.position(self.ring), True
        return None, False

    def align(self):
        self.joint("observe-pose", 128, 0, LOOK_Z)
        self.event("observe")
        self.align_start = self.tick
        self.pending = self.first_replay = None
        last_time = last_target = target = None
        confirmations = 0
        estimate = False
        logged_anchor = False
        logged_motion = False
        speed = float("inf")
        waiting = False
        hold_reason = "no fresh frame"
        missing_frames = search_index = 0
        search_angles = (30, -30, 0)
        for _ in range(480):
            self.plant.stop()
            frame = self.observation()
            if frame:
                target, estimate = self.observed_target(frame)
                if estimate and not logged_anchor:
                    self.event("neighbour-anchor", "direct target absent; known ring anchors row")
                    logged_anchor = True
                if self.action == "grab":
                    missing_frames = missing_frames + 1 if target is None else 0
                    if missing_frames >= 4 and search_index < len(search_angles):
                        self.joint("search-at-height", 145, radians(search_angles[search_index]), LOOK_Z)
                        search_index += 1
                        missing_frames = 0
                        self.pending = None
                        last_target = last_time = None
                        confirmations = 0
                        continue
                speed = (abs(target - last_target) / (frame.exposed - last_time)
                         if target is not None and last_target is not None
                         and frame.exposed - last_time <= MAX_FRAME_AGE else float("inf"))
                last_target, last_time = target, frame.exposed
            fresh = last_time is not None and self.now - last_time <= MAX_FRAME_AGE
            if fresh and target is not None:
                waiting = False
                err = target - self.plant.claw
                if self.action == "grab" and speed >= 8:
                    # Observe a moving target without making the chassis chase the disk.
                    confirmations = 0
                    hold_reason = "target speed exceeds capture window or lacks two observations"
                    if speed < float("inf") and not logged_motion:
                        self.event("wait-disk", f"measured target speed {speed:.1f} mm/s")
                        logged_motion = True
                elif abs(err) <= 2 and speed < 8:
                    hold_reason = "alignment confirmation incomplete"
                    if frame:
                        confirmations += 1
                    if confirmations == 3:
                        self.event("aligned", "neighbour ring" if estimate else "direct")
                        if self.scenario == "bottom-offset" and self.action in ("back", "stack"):
                            # Read-only diagnostic oracle after visual alignment.
                            delta = target - self.scene.ring(self.ring)
                            self.event("block-vs-ring",
                                       f"observed block minus nominal ring ({delta.real:+.2f},"
                                       f"{delta.imag:+.2f}) mm; claw-to-block {abs(err):.2f} mm")
                        return target
                else:
                    confirmations = 0
                    hold_reason = "target outside alignment tolerance"
                    self.plant.align(err)
            else:
                confirmations = 0
                hold_reason = "target or usable anchor absent" if fresh else "no fresh frame"
                if not waiting:
                    self.gaps += 1
                    self.event("wait-fresh", hold_reason)
                    waiting = True
            self.step()
        self.event("hold", hold_reason)
        return None

    def field_contact(self, target):
        # Raw pickup requires direct observation. Static targets must remain
        # observable down to the last 12 mm, with fresh neighbour anchors allowed.
        raw = self.action == "grab"
        self.event("vertical-commit", "track raw target" if raw else "XY held; calibrated descent")
        initial_xy = self.plant.claw
        seen_at = self.now - FRAME_PERIOD * DT
        last_target = target
        final = False
        for _ in range(100):
            self.plant.stop()
            monitored = raw or self.plant.z > CONTACT_Z[self.action] + 12
            if monitored:
                frame = self.observation()
                if frame:
                    observation, _ = self.observed_target(frame)
                    if raw and self.scenario == "lost-before-close" and self.plant.z < 90:
                        observation = None
                    if observation is None:
                        self.event("hold", "target or usable anchor lost during descent")
                        return False
                    seen_at = frame.exposed
                    last_target = observation
                if self.now - seen_at > MAX_FRAME_AGE or abs(self.plant.claw - last_target) > 3:
                    self.event("hold", "target stale or moved during descent")
                    return False
            elif not final:
                final = True
                self.event("final-12mm", "static target; recent anchor and bounded XY")
            if abs(self.plant.claw - initial_xy) > 2:
                self.event("hold", "lateral drift during final descent")
                return False
            if self.plant.height(CONTACT_Z[self.action]):
                break
            self.step()
        else:
            self.event("hold", "vertical timeout")
            return False
        pick = self.action in ("grab", "back")
        self.servo("field-close" if pick else "field-open")
        truth = (self.scene.block(self.color, self.now)
                 if self.action in ("grab", "back", "stack") else self.scene.ring(self.ring))
        error = abs(self.plant.claw - truth)  # virtual contact evaluator only
        self.results.append(error)
        if error > 4:
            self.event("contact-miss", f"{error:.2f} mm")
            return False
        if pick:
            del self.scene.blocks[self.color]
            self.scene.hidden_rings.discard(self.ring)
            self.holding = self.color
        else:
            if self.holding != self.color:
                raise RuntimeError("wrong colour at release")
            self.holding = None
            self.scene.hidden_rings.add(self.ring)
            self.scene.blocks[self.color] = self.ring
            if self.scenario == "bottom-offset" and self.action == "place":
                self.event("release-settled", "fixture: block settled 6 mm from nominal ring")
        self.bounded_finishes += 1
        self.joint("field-clear", self.plant.radius, self.plant.yaw, LOOK_Z)
        return True

    def station(self, name, blocks=(), hidden=()):
        self.plant = Plant()             # stand-in for completion of route waypoint
        self.map = RingMap()
        self.scene = Scene(name, self.scenario, dict(blocks), set(hidden), self.now)
        self.station_count = 0

    def survey(self):
        # Empty jaw and observation height. Ring 2 provides a repeatable centre;
        # at least two identified rings are needed to initialise the row direction.
        self.pending = None
        self.event("survey-ring2")
        stable = 0
        for _ in range(200):
            self.plant.stop()
            frame = self.observation()
            if frame:
                point = frame.rings.get(2)
                if point is None or not self.map.axis:
                    stable = 0
                else:
                    error = frame.world(point) - self.plant.claw
                    if abs(error) <= 2:
                        stable += 1
                        if stable == 3:
                            self.event("row-recorded", "known ring spacing; observed ring 2 + row heading")
                            return True
                    else:
                        stable = 0
                        self.plant.align(error)
            self.step()
        self.event("hold", "ring 2 or independent row direction unavailable")
        return False

    def three(self, action, items):
        self.action = action
        if action == "stack":
            # Mirror the current NX stack task: visit storage rings 1, 2, 3;
            # use the second-batch slot whose colour matches each bottom block.
            items = sorted(items, key=lambda item: item.storage_ring)
        for item in items:
            self.color, self.slot = item.color, item.slot
            self.ring = (None if action == "grab" else
                         item.storage_ring if self.scene.station == "storage" else item.process_ring)
            if action == "place" and self.station_count == 0 and not self.survey():
                return False
            if action in ("place", "stack"):
                self.tray_move(take=True)
            target = self.align()
            if target is None or not self.field_contact(target):
                return False
            if action in ("grab", "back"):
                self.tray_move(take=False)
            self.completed.append((self.scene.station, action, self.slot, self.color, self.ring))
            self.station_count += 1
            self.event("done", "one completion after transfer")
        return True

    def mission(self, orders):
        storage_blocks = {}
        for batch, items in enumerate(orders):
            self.batch = batch
            pockets = {color: i for i, color in enumerate(sorted(item.color for item in items), 1)}
            self.station("raw", pockets)
            if not self.three("grab", items):
                return False
            self.station("process")
            if not self.three("place", items) or not self.three("back", items):
                return False
            self.station("storage", storage_blocks, storage_blocks.values())
            if not self.three("place" if batch == 0 else "stack", items):
                return False
            storage_blocks = self.scene.blocks.copy()
        return True


@dataclass(frozen=True)
class Item:
    slot: int
    color: int
    process_ring: int
    storage_ring: int


def parse_task(text):
    parts = text.split("+")
    if len(parts) != 4:
        raise argparse.ArgumentTypeError("expected four groups, e.g. 156+123+516+231")
    first, first_rings, second, second_rings = parts
    if any(len(s) != 3 or len(set(s)) != 3 or not set(s) <= set("123456")
           for s in (first, second)):
        raise argparse.ArgumentTypeError("each colour group needs three distinct colours from 1..6")
    if any(sorted(s) != list("123") for s in (first_rings, second_rings)):
        raise argparse.ArgumentTypeError("each ground placement group needs rings 1, 2 and 3 once")
    if set(first) != set(second):
        raise argparse.ArgumentTypeError("second batch has no matching first-layer colour")
    storage = {color: int(ring) for color, ring in zip(first, first_rings)}
    return [[Item(slot, int(color), int(ring), storage[color])
             for slot, (color, ring) in enumerate(zip(colors, rings), 1)]
            for colors, rings in ((first, first_rings), (second, second_rings))]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", type=parse_task, default="156+123+516+231")
    parser.add_argument("--scenario", choices=("normal", "one-ring", "dropout", "replay", "moving",
                                               "lost-before-close", "all-hidden", "early-cover",
                                               "edge-search", "bias-7mm", "bottom-offset",
                                               "moving-then-still"),
                        default="normal")
    parser.add_argument("--trace", metavar="FILE.csv", help="write simulated phase/event timeline")
    parser.add_argument("--timeline", action="store_true", help="show the event timeline in the terminal")
    args = parser.parse_args()
    run = Run(args.scenario)
    finished = run.mission(args.task)
    if args.trace:
        with open(args.trace, "w", encoding="utf-8-sig", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(("seconds", "batch", "station", "action", "color", "tray_slot", "ground_ring",
                             "state", "detail", "base_x_mm", "base_y_mm", "radius_mm",
                             "wrist_deg", "z_mm", "last_frame_seq"))
            writer.writerows(run.events)
    if args.timeline:
        for row in run.events:
            stamp, batch, station, action, color, slot, ring, state, detail = row[:9]
            print(f"{stamp:7.2f}s B{batch} {station:7} {action:5} color={color} slot={slot}"
                  f" ring={ring or '-'}  {state:18} {detail}".rstrip())
    print(f"{'COMPLETE' if finished else 'HOLD'} | {args.scenario} | transfers={len(run.completed)}/24"
          f" | simulated time={run.now:.2f}s | rejected_frames={run.rejected_frames}")
    contact = f"{max(run.results):.2f} mm" if run.results else "no contact"
    print(f"ring updates with >=2 / 1 = {run.total_pairs} / {run.total_singles}"
          f" | virtual contact max error={contact}")
    if not finished:
        print("last event:", run.events[-1])
    return 0 if finished else 2


if __name__ == "__main__":
    raise SystemExit(main())
