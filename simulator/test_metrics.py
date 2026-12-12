"""Regression checks for whole-run metrics across core session transitions."""
import unittest
from dataclasses import fields

from simulator.smart_trolley_sim.native_core import NavSnapshot, NavState
from simulator.smart_trolley_sim.telemetry import MetricsAccumulator


def snapshot(state=NavState.NAVIGATING, planned=8.0, destination=2):
    values = {field.name: 0 for field in fields(NavSnapshot)}
    values.update(state=state, planned_distance_m=planned,
                  remaining_distance_m=planned,
                  destination_node=destination, route=[0, destination])
    return NavSnapshot(**values)


class MissionMetricsTests(unittest.TestCase):
    def test_estop_resume_preserves_full_plan_and_arrival_updates_immediately(self):
        metrics = MetricsAccumulator()
        for x, state, plan in [(0, NavState.NAVIGATING, 8),
                               (2, NavState.EMERGENCY_STOP, 8),
                               (2, NavState.NAVIGATING, 6),
                               (8, NavState.ARRIVED, 6)]:
            metrics.observe(x, 0, snapshot(state, plan), (8, 0), x)
        self.assertEqual(metrics.metrics.planned_distance_m, 8)
        self.assertEqual(metrics.metrics.path_efficiency_percent, 100)
        self.assertEqual(metrics.metrics.excess_distance_m, 0)

    def test_changed_destination_uses_driven_prefix_plus_new_plan(self):
        metrics = MetricsAccumulator()
        metrics.observe(0, 0, snapshot(), None, 0)
        changed = snapshot(planned=8, destination=3)
        changed.remaining_distance_m = 3
        metrics.observe(2, 0, changed, None, 1)
        metrics.observe(5, 0, snapshot(NavState.ARRIVED, 3, 3), (5, 0), 2)
        self.assertEqual(metrics.metrics.planned_distance_m, 5)
        self.assertEqual(metrics.metrics.path_efficiency_percent, 100)

    def test_error_is_terminal_but_has_no_completion_efficiency(self):
        metrics = MetricsAccumulator()
        metrics.observe(0, 0, snapshot(), None, 0)
        metrics.observe(2, 0, snapshot(NavState.ERROR), None, 1)
        self.assertTrue(metrics.metrics.completed)
        self.assertFalse(metrics.metrics.success)
        self.assertEqual(metrics.metrics.path_efficiency_percent, 0)


if __name__ == "__main__":
    unittest.main()
