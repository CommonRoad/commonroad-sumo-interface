import os
import unittest
from sumo2cr.interface.sumo_simulation import SumoSimulation
from sumo_config.default import SumoCommonRoadConfig as conf

import numpy as np

from commonroad.prediction.prediction import TrajectoryPrediction, SetBasedPrediction, Occupancy
from commonroad.geometry.shape import Rectangle, Circle, ShapeGroup
from commonroad.common.util import Interval
from commonroad.scenario.trajectory import Trajectory, State
from commonroad.scenario.scenario import Scenario, LaneletNetwork
from commonroad.scenario.obstacle import ObstacleType, DynamicObstacle

class TestGeneratedScenario(unittest.TestCase):
    """
    Test whether the scenarios generated from methods "commonroad_scenario_at_time_step" and
    "commonroad_scenarios_all_time_steps" are correct.
    """


    def setUp(self) -> None:
        scenario_name = "a9"
        conf.scenario_name = scenario_name
        self.sumo_scenario_folder = os.path.join(os.path.dirname(__file__), '../../scenarios/', scenario_name)
        self.sumo_sim = SumoSimulation()


    def tearDown(self) -> None:
        self.sumo_sim.stop()


    def test_commonroad_scenario_at_time_step(self):
        self.sumo_sim.initialize(conf)

        # expected scenario

        # generated scenario
        commonroad_scenario = self.sumo_sim.commonroad_scenario_at_time_step(0)


    def test_commonroad_scenarios_all_time_steps(self):
        self.scenarios = self.sumo_sim._initialize_new(conf, self.sumo_scenario_folder)

        for step in range(conf.simulation_steps):
            self.sumo_sim.simulate_step()

        # expected scenario
        self.cr_scenario = Scenario(conf.dt, '1')
        self.cr_scenario.lanelet_network = self.scenarios.lanelet_network  # simply use lanelet_network converted from opendrive
        self.cr_scenario.add_objects(self.sumo_sim._get_all_cr_obstacles())

        # generated scenario
        commonroad_scenario = self.sumo_sim.commonroad_scenarios_all_time_steps()

        self.assertIsInstance(commonroad_scenario, Scenario)
        self.assertDictEqual(commonroad_scenario.lanelet_network._lanelets, self.cr_scenario.lanelet_network._lanelets)

        self.assertEqual(commonroad_scenario._dynamic_obstacles.keys(),
                         self.cr_scenario._dynamic_obstacles.keys())

        for key in commonroad_scenario._dynamic_obstacles.keys():

            expected_obstacle = self.cr_scenario._dynamic_obstacles[key]
            generated_obstacle = commonroad_scenario._dynamic_obstacles[key]

            self.assertEqual(expected_obstacle.obstacle_id, generated_obstacle.obstacle_id)
            self.assertEqual(expected_obstacle.initial_state, generated_obstacle.initial_state)
            self.assertEqual(expected_obstacle.obstacle_type, generated_obstacle.obstacle_type)
            self.assertEqual(expected_obstacle.obstacle_shape, generated_obstacle.obstacle_shape)
            self.assertEqual(expected_obstacle.prediction.initial_time_step,
                             generated_obstacle.prediction.initial_time_step)
            self.assertEqual(expected_obstacle.prediction.trajectory.state_list,
                             generated_obstacle.prediction.trajectory.state_list)
            break


if __name__ == '__main__':
    unittest.main()
