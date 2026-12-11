"""Exercise the hardware executor with quantized sensor feedback and a moving plant."""
import itertools
import json
import math
import unittest

from simulator.smart_trolley_sim.config import REPO_ROOT, load_simulator_config
from simulator.smart_trolley_sim.map_loader import load_market_map
from simulator.smart_trolley_sim.scenario import Scenario
from simulator.smart_trolley_sim.simulation import SimulationEngine


class EncoderNavigationTests(unittest.TestCase):
    def test_all_product_routes_with_sensor_polarity_and_ratio(self):
        market = load_market_map(REPO_ROOT / "config/map.json", REPO_ROOT / "config/graph.json")
        graph = json.loads(market.graph_json)
        start = next(n for n in graph["nodes"] if n.get("type") == "entry")
        products = [n for n in graph["nodes"] if n.get("type") == "destination"]
        self.assertTrue(products)
        scene = (REPO_ROOT / "config/navigation_scene.json").read_text(encoding="utf-8")
        for destination, heading, seed in itertools.product(products, (0, math.pi / 2, math.pi-.01), (12345, 7, 91)):
            with self.subTest(destination=destination["id"], heading=heading, seed=seed):
                config = load_simulator_config()
                config.logging.enabled = False
                config.simulation.random_seed = seed
                scenario = Scenario("encoder_regression", "Quantized encoder route", start_x_m=start["x_m"],
                    start_y_m=start["y_m"], start_theta_rad=heading, destination_node=destination["id"],
                    timeout_s=300, navigation_overrides={"encoders": {
                        "common": {"counts_per_revolution": 2048 if seed == 7 else 4096},
                        "left": {"invert_direction": seed != 7, "sensor_to_wheel_ratio": 2.0 if seed == 91 else 1.0},
                        "right": {"invert_direction": seed == 7}},
                        "execution": {"commissioning_speed_mps": .3}})
                with SimulationEngine(scenario, config, market, scene_json_override=scene,
                                      encoder_navigation=True) as engine:
                    metrics = engine.run_to_completion()
                    status = json.loads(engine.core.telemetry_json("REGRESSION", int(engine.state.sim_time_s*1000)+1000))
                    self.assertEqual(metrics.final_state, "ARRIVED", status)
                    self.assertLessEqual(metrics.destination_error_m, .05)
                    self.assertLessEqual(math.dist(engine.true_pose[:2],
                        (status["pose"]["x_m"], status["pose"]["y_m"])), .01)
                    self.assertAlmostEqual(engine.core.status().left_motor, 0)
                    self.assertAlmostEqual(engine.core.status().right_motor, 0)

    def test_disturbed_route_stops_at_footprint_limit(self):
        config = load_simulator_config()
        config.logging.enabled = False
        config.simulation.random_seed = 91
        config.physics.wheel_noise_std_mps = .001
        scenario = Scenario("clearance_regression", "Disturbed route safety", start_x_m=.9, start_y_m=1.2,
            destination_node=11, timeout_s=300, navigation_overrides={"encoders": {
                "left": {"invert_direction": True, "sensor_to_wheel_ratio": 2.0},
                "right": {"invert_direction": False}}, "execution": {"commissioning_speed_mps": .3}})
        scene = (REPO_ROOT / "config/navigation_scene.json").read_text(encoding="utf-8")
        with SimulationEngine(scenario, config, scene_json_override=scene, encoder_navigation=True) as engine:
            metrics = engine.run_to_completion()
            status = json.loads(engine.core.telemetry_json("REGRESSION", int(engine.state.sim_time_s*1000)+1000))
            # This asserts the protective stop, not successful disturbed-route completion.
            self.assertEqual(metrics.final_state, "ERROR")
            self.assertEqual(status["navigation"]["execution_error"], "static footprint collision")
            self.assertEqual((engine.core.status().left_motor, engine.core.status().right_motor), (0, 0))


if __name__ == "__main__":
    unittest.main()
