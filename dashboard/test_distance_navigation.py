import copy
import json
import math
import time
import unittest
from unittest.mock import patch

from fastapi import HTTPException
from dashboard import main


class DistanceNavigationTests(unittest.TestCase):
    def setUp(self):
        self.saved = {key: getattr(main.station,key) for key in (
            'mode','mission_active','telemetry','simulation','simulation_clock','device_config','packet_received_at',
            'simulation_speed_mps','simulation_time_scale','simulation_map_signature')}
        main.station.simulation = None
        main.station.mission_active = False
        main.station.simulation_speed_mps=.3
        main.station.simulation_time_scale=1

    def tearDown(self):
        if main.station.simulation:
            main.station.simulation.close()
        for key,value in self.saved.items():
            setattr(main.station,key,value)

    def test_metric_plan_uses_actual_map_and_executable_instructions(self):
        result = main.route({'start':1,'destination':11,'heading_rad':math.pi/4})
        nodes = {n['id']:n for n in main.station.graph['nodes']}
        total = 0
        for segment in result['segments']:
            a,b = nodes[segment['from']],nodes[segment['to']]
            total += math.hypot(b['x_m']-a['x_m'],b['y_m']-a['y_m'])
            self.assertAlmostEqual(total,segment['cumulative_distance_m'],places=5)
        self.assertAlmostEqual(total,result['distance_m'],places=5)
        self.assertEqual([i['type'] for i in result['instructions'][-2:]],['STOP','ARRIVED'])
        self.assertEqual(result['instructions'][0]['type'],'ROTATE')
        self.assertGreater(result['estimated_mission_time_s'],result['estimated_translation_time_s'])

    def test_dashboard_simulation_reaches_product_without_hardware_commands(self):
        main.station.mode = 'simulation'
        with patch.object(main.station.bridge,'send') as send:
            main.simulation_action('start',{'start':1,'destination':11,'heading_rad':0})
            for index in range(1400):
                if index==10: main.simulation_action('pause')
                if index==20: main.simulation_action('resume')
                main.station.simulation_clock -= .5
                snapshot = main.station.snapshot()
                if 11<=index<20:
                    self.assertEqual(snapshot['telemetry']['navigation']['execution_state'],'PAUSED')
                if not snapshot['mission_active']:
                    break
            navigation = snapshot['telemetry']['navigation']
            self.assertEqual(navigation['state'],'ARRIVED',snapshot['telemetry'])
            self.assertEqual(navigation['progress_percent'],100)
            self.assertEqual(snapshot['telemetry']['source'],'simulation_encoder')
            send.assert_not_called()

    def test_motion_configuration_validates_before_saving(self):
        main.station.mode = 'simulation'
        config = main.read_json(main.CONFIG / 'navigation.json')
        invalid = copy.deepcopy(config)
        invalid['execution']['max_deceleration_mps2'] = -1
        with patch.object(main,'atomic_json_write') as write:
            with self.assertRaises(HTTPException):
                main.navigation_config(invalid)
            write.assert_not_called()
            self.assertTrue(main.navigation_config(config)['saved'])
            write.assert_called_once()
        from scripts.validate_config import validate_navigation, validate_map, ValidationError
        map_info=validate_map(main.read_json(main.CONFIG / 'map.json'))
        with self.assertRaises(ValidationError): validate_navigation(invalid,map_info)
        validate_navigation(config,map_info)

    def test_hardware_arm_requires_fresh_boot_identity(self):
        main.station.mode = 'hardware'
        main.station.device_config = None
        with patch.object(main.station.bridge,'send') as send:
            with self.assertRaises(HTTPException): main.control({'type':'navigation.arm'})
            send.assert_not_called()
            main.station.device_config = {'boot_id':123,'map_signature':main.map_signature(main.station.graph,main.station.scene)}
            main.station.telemetry = {'timestamp_ms':5000}
            main.station.packet_received_at = {'telemetry':time.monotonic()}
            main.control({'type':'navigation.arm'})
            command = send.call_args.args[0]
            self.assertEqual(command['boot_id'],123)
            self.assertGreater(command['command_id'],0)
            self.assertFalse(main.station.mission_active)

    def test_arm_advances_device_timestamp_and_rejects_stale_navigation_packet(self):
        main.station.mode = 'hardware'
        main.station.device_config = {'boot_id':123, 'map_signature':main.map_signature(main.station.graph,main.station.scene)}
        main.station.telemetry = {'timestamp_ms':5000}
        main.station.packet_received_at = {'telemetry':100.0, 'wheel_telemetry':100.45}
        with patch.object(main.station.bridge, 'send') as send, patch.object(main.time, 'monotonic', return_value=100.45):
            main.station.receive_packet({'type':'wheel_telemetry','timestamp_ms':5200})
            main.station.receive_packet({'type':'position_verification','timestamp_ms':5350})
            self.assertEqual(main.station.telemetry['timestamp_ms'],5000)
            self.assertEqual(main.station.telemetry['wheel_timestamp_ms'],5200)
            main.control({'type':'navigation.arm'})
            self.assertEqual(send.call_args.args[0]['timestamp_ms'],5450)
            main.station.packet_received_at['telemetry'] = 98.0
            send.reset_mock()
            with self.assertRaises(HTTPException): main.control({'type':'navigation.arm'})
            send.assert_not_called()

    def finish_mission(self):
        for _ in range(1400):
            main.station.simulation_clock-=.5
            snapshot=main.station.snapshot()
            if not snapshot['mission_active']:
                self.assertEqual(snapshot['telemetry']['navigation']['state'],'ARRIVED',snapshot['telemetry'])
                return snapshot
        self.fail('simulation timed out')

    def test_next_destination_keeps_b1_pose_and_encoder_travel_until_explicit_reset(self):
        main.station.mode='simulation'
        main.simulation_action('start',{'start':1,'destination':5,'heading_rad':0})
        self.finish_mission()
        engine=main.station.simulation
        pose=engine.true_pose
        travel=engine.plant.state.left_distance_m
        planned=main.route({'start':1,'destination':8})
        self.assertEqual(planned['start'],5)
        self.assertEqual(planned['nodes'][0],5)
        self.assertTrue(planned['from_current_position'])
        main.simulation_action('start',{'start':1,'destination':8,'heading_rad':0})
        self.assertIs(main.station.simulation,engine)
        self.assertEqual(engine.true_pose,pose)
        self.assertEqual(engine.plant.state.left_distance_m,travel)
        self.finish_mission()
        self.assertEqual(engine.core.status().start_node,5)
        main.simulation_action('reset')
        self.assertIsNone(main.station.simulation)
        self.assertEqual(main.route({'start':1,'destination':5})['start'],1)

    def test_stop_mid_segment_keeps_pose_and_plans_checked_entry_leg(self):
        main.station.mode='simulation'
        main.simulation_action('start',{'start':1,'destination':5,'heading_rad':0})
        for _ in range(100):
            main.station.simulation_clock-=.1
            main.station.snapshot()
            p=main.station.simulation.true_pose
            if math.hypot(p[0]-.9,p[1]-1.2)>.15: break
        main.simulation_action('stop')
        engine=main.station.simulation
        pose=engine.true_pose
        self.assertGreater(math.hypot(pose[0]-.9,pose[1]-1.2),.03)
        planned=main.route({'start':1,'destination':2})
        self.assertEqual(planned['segments'][0]['from'],-1)
        main.simulation_action('start',{'start':1,'destination':2})
        self.assertEqual(main.station.simulation.true_pose,pose)
        self.finish_mission()

    def test_speed_settings_are_bounded_and_time_scale_preserves_fixed_steps(self):
        main.station.mode='simulation'
        for payload in ({'speed_mps':float('nan')},{'speed_mps':1},{'time_scale':0},{'time_scale':True}):
            with self.assertRaises(HTTPException): main.simulation_action('settings',payload)
        main.simulation_action('settings',{'speed_mps':.4,'time_scale':5})
        main.simulation_action('start',{'start':1,'destination':5})
        engine=main.station.simulation
        self.assertEqual(json.loads(engine.navigation_config_json)['execution']['commissioning_speed_mps'],.4)
        before=engine.state.sim_time_s
        main.station.simulation_clock-=.2
        main.station.snapshot()
        self.assertGreaterEqual(engine.state.sim_time_s-before,.98)
        with self.assertRaises(HTTPException): main.simulation_action('settings',{'speed_mps':.1})
        main.simulation_action('settings',{'time_scale':2})
        self.assertEqual(main.station.simulation_time_scale,2)


if __name__ == '__main__':
    unittest.main()
