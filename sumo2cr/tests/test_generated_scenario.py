import os
import unittest
import numpy as np
from sumo2cr.interface.sumo_simulation import SumoSimulation
from sumo2cr.interface.ego_vehicle import EgoVehicle
from sumo_config.default import SumoCommonRoadConfig as conf
from commonroad.scenario.trajectory import State
from commonroad.scenario.scenario import Scenario, LaneletNetwork

__author__ = "Chuxuan Li"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = ""
__maintainer__ = "Chuxuan Li"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "in development"
__date__ = "2020-04-28"


class TestSumoSimulation(unittest.TestCase):
    """
    Test functionalities of class SumoSimulation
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

        time_step = 0

        # expected scenario
        self.cr_scenario = Scenario(conf.dt, '1')
        # self.cr_scenario.lanelet_network = self.scenarios.lanelet_network
        self.cr_scenario.add_objects(self.sumo_sim._get_cr_obstacles(time_step=time_step, add_ego=False, start_0=True))

        # generated scenario
        commonroad_scenario = self.sumo_sim.commonroad_scenario_at_time_step(time_step)

        self.assertIsInstance(commonroad_scenario, Scenario)
        self.assertEqual(commonroad_scenario._dynamic_obstacles.keys(),
                         self.cr_scenario._dynamic_obstacles.keys())

        for key in commonroad_scenario._dynamic_obstacles.keys():

            expected_obstacle = self.cr_scenario._dynamic_obstacles[key]
            generated_obstacle = commonroad_scenario._dynamic_obstacles[key]

            self.assertEqual(expected_obstacle.obstacle_id, generated_obstacle.obstacle_id)
            self.assertEqual(expected_obstacle.initial_state, generated_obstacle.initial_state)
            self.assertEqual(expected_obstacle.obstacle_type, generated_obstacle.obstacle_type)
            self.assertEqual(expected_obstacle.obstacle_shape, generated_obstacle.obstacle_shape)

            # only test one obstalce
            break


    def test_commonroad_scenarios_all_time_steps(self):
        # self.scenarios = self.sumo_sim._initialize_new(conf, self.sumo_scenario_folder)
        self.sumo_sim._initialize_new(conf, self.sumo_scenario_folder)

        for step in range(conf.simulation_steps):
            self.sumo_sim.simulate_step()

        # expected scenario
        self.cr_scenario = Scenario(conf.dt, '1')
        # self.cr_scenario.lanelet_network = self.scenarios.lanelet_network  # simply use lanelet_network converted from opendrive
        self.cr_scenario.add_objects(self.sumo_sim._get_all_cr_obstacles())

        # generated scenario
        commonroad_scenario = self.sumo_sim.commonroad_scenarios_all_time_steps()

        self.assertIsInstance(commonroad_scenario, Scenario)
        # self.assertDictEqual(commonroad_scenario.lanelet_network._lanelets, self.cr_scenario.lanelet_network._lanelets)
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

            # test only one obstacle
            break


    def test_interface(self):
        self.sumo_sim.initialize(conf)

        # expected ego position
        # self.cr_scenario = Scenario(conf.dt, '1')
        initial_state = State(position=np.array([0,0]),
                              orientation=0.2,
                              velocity=5,
                              acceleration=0,
                              time_step=0)
        ego_current = EgoVehicle(id=4444,
                                 initial_state=initial_state,
                                 delta_steps=conf.delta_steps,
                                 width=conf.ego_veh_width,
                                 length=conf.ego_veh_length)
        self.sumo_sim._add_ego_vehicle(ego_current)
        expected_pos = np.array([np.cos(0.2)* conf.dt * 5, np.sin(0.2)* conf.dt * 5])
        ego_trajectory =  # plug in a trajectory planner here
        ego_current.set_planned_trajectory(ego_trajectory)

        # simulated ego position
        self.sumo_sim.simulate_step()
        ego_next = self.sumo_sim.ego_vehicles.items()[0]

        self.assertEqual(expected_pos, ego_next.current_state.position)


if __name__ == '__main__':
    unittest.main()
