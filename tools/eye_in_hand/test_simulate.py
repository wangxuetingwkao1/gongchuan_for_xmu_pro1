"""Run offline with python -B test_simulate.py (Python 3.8+)."""
import argparse
import unittest
from math import radians

from simulate import CONTACT_Z, DISK_STOP_AFTER, DT, ROW_HEADING_AGE, SERVO_DWELL, SETTLED_OFFSET
from simulate import RingMap, Run, parse_task, unit


RULE_EXAMPLE = "156+123+516+231"


def rehearsal(scenario, task=RULE_EXAMPLE):
    run = Run(scenario)
    return run, run.mission(parse_task(task))


def steps(run):
    return [entry[7] for entry in run.events]


class MissionTests(unittest.TestCase):
    def test_qr_slot_color_process_storage(self):
        first, second = parse_task(RULE_EXAMPLE)
        self.assertEqual([(x.slot, x.color, x.process_ring, x.storage_ring) for x in second],
                         [(1, 5, 2, 2), (2, 1, 3, 1), (3, 6, 1, 3)])
        self.assertEqual([x.color for x in first], [1, 5, 6])
        for invalid in ("123+231", "147+123+471+231", "156+113+516+231",
                        "156+123+516+232", "156+123+412+231"):
            with self.subTest(task=invalid), self.assertRaises(argparse.ArgumentTypeError):
                parse_task(invalid)

    def test_full_two_batches(self):
        run, finished = rehearsal("normal")
        self.assertTrue(finished)
        self.assertEqual(len(run.completed), 24)
        self.assertEqual(steps(run).count("done"), 24)
        self.assertEqual(steps(run).count("row-recorded"), 3)
        self.assertEqual(run.completed[-3:], [
            ("storage", "stack", 2, 1, 1), ("storage", "stack", 1, 5, 2),
            ("storage", "stack", 3, 6, 3)])
        self.assertFalse(run.tray)
        self.assertIsNone(run.holding)
        self.assertEqual(run.scene.blocks, {1: 1, 5: 2, 6: 3})
        # Last fixture represents the visible top-colour map in storage.
        self.assertLess(max(run.results), 2.1)
        self.assertTrue(any(x[7] == "aligned" and abs(x[9]) + abs(x[10]) > 1
                            and abs(x[11] - 128) > 1 for x in run.events))

    def test_alternate_colour_ring_order(self):
        run, finished = rehearsal("normal", "642+312+264+132")
        self.assertTrue(finished)
        self.assertEqual(run.completed[-3:], [
            ("storage", "stack", 3, 4, 1), ("storage", "stack", 1, 2, 2),
            ("storage", "stack", 2, 6, 3)])

    def test_field_and_tray_servo_interlocks(self):
        run, _ = rehearsal("normal")
        for i, event in enumerate(run.events):
            phase = event[7]
            if phase in ("field-close", "field-open", "tray-close", "tray-open"):
                x, y, radius, yaw, z = event[9:14]
                expected_z = CONTACT_Z[event[3]] if phase.startswith("field") else 55
                self.assertLess(abs(z - expected_z), .81)
                following = run.events[i + 1]
                self.assertGreaterEqual(following[0] - event[0], SERVO_DWELL - DT / 2)
                self.assertEqual(following[9:14], (x, y, radius, yaw, z))

    def test_one_identified_ring_preserves_row_direction(self):
        local_map = RingMap()
        local_map.update({2: 100 + 5j}, 0)
        self.assertFalse(local_map.axis)
        local_map.update({1: 0j, 3: 148j}, .1)
        axis = local_map.axis
        local_map.update({3: 10 + 152j}, .2)
        self.assertEqual(local_map.axis, axis)
        self.assertEqual(local_map.position(1), 10 + 4j)
        local_map.update({3: 20 + 152j}, ROW_HEADING_AGE + 1)
        self.assertEqual(local_map.updated, .2)
        run, finished = rehearsal("one-ring")
        self.assertTrue(finished)
        self.assertGreater(run.total_singles, 0)
        self.assertIn("neighbour-anchor", steps(run))

    def test_drop_then_recover_once(self):
        run, finished = rehearsal("dropout")
        self.assertTrue(run.drop_seen and finished)
        first_done = steps(run).index("done")
        self.assertGreaterEqual(steps(run)[:first_done].count("wait-fresh"), 2)
        self.assertEqual(steps(run).count("done"), 24)

    def test_stale_and_moving_never_close(self):
        for scenario in ("replay", "moving", "lost-before-close"):
            with self.subTest(scenario=scenario):
                run, finished = rehearsal(scenario)
                self.assertFalse(finished)
                self.assertNotIn("field-close", steps(run))
                self.assertEqual(run.completed, [])
                if scenario == "replay":
                    self.assertGreater(run.rejected_frames, 0)
                if scenario == "moving":
                    self.assertEqual(run.plant.base, 0j)
                if scenario == "lost-before-close":
                    self.assertIn("vertical-commit", steps(run))

    def test_invisible_rings_do_not_complete(self):
        run, finished = rehearsal("all-hidden")
        self.assertFalse(finished)
        self.assertEqual(len(run.completed), 4)
        self.assertEqual(run.holding, 5)
        self.assertEqual(steps(run).count("field-open"), 1)
        run, finished = rehearsal("early-cover")
        self.assertFalse(finished)
        self.assertEqual(len(run.completed), 3)
        self.assertNotIn("field-open", steps(run))

    def test_search_and_miscalibration(self):
        run, finished = rehearsal("edge-search")
        self.assertTrue(finished)
        self.assertIn("search-at-height", steps(run))
        run, finished = rehearsal("bias-7mm")
        self.assertFalse(finished)
        self.assertEqual(steps(run)[-1], "contact-miss")
        self.assertGreater(run.results[-1], 4)

    def test_actual_block_centre_after_offset_release(self):
        run, finished = rehearsal("bottom-offset")
        self.assertTrue(finished)
        self.assertEqual(steps(run).count("release-settled"), 9)
        observations = [event for event in run.events if event[7] == "block-vs-ring"]
        self.assertEqual([event[3] for event in observations], ["back"] * 6 + ["stack"] * 3)
        for event in observations:
            ring = run.scene.ring(event[6])
            x, y, radius, yaw = event[9:13]
            actual_claw = complex(x, y) + radius * unit(radians(yaw))
            self.assertLess(abs(actual_claw - ring - SETTLED_OFFSET), 2.1)
            self.assertGreater(abs(actual_claw - ring), 3.9)

    def test_disk_stops_after_arrival_then_three_grabs(self):
        run, finished = rehearsal("moving-then-still")
        self.assertTrue(finished)
        for batch in (1, 2):
            events = [e for e in run.events if e[1] == batch and e[2] == "raw"]
            self.assertEqual([e[5] for e in events if e[7] == "wait-disk"], [1])
            closes = [e for e in events if e[7] == "field-close"]
            self.assertEqual([e[5] for e in closes], [1, 2, 3])
            first_alignment = next(e for e in events if e[7] == "aligned")
            self.assertGreater(first_alignment[0] - events[0][0], DISK_STOP_AFTER)


if __name__ == "__main__":
    unittest.main(verbosity=2)
