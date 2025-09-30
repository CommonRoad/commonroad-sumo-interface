"""
Tests for interactive simulations with a CommonRoad motion planner.
"""

import logging
import math
from typing import Optional

import numpy as np
import pytest
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.common.solution import VehicleModel
from commonroad.geometry.shape import Rectangle
from commonroad.planning.planner_interface import TrajectoryPlannerInterface
from commonroad.planning.planning_problem import (
    GoalRegion,
    PlanningProblem,
    PlanningProblemSet,
)
from commonroad.prediction.prediction import TrajectoryPrediction
from commonroad.scenario.lanelet import Lanelet, LaneletNetwork
from commonroad.scenario.obstacle import DynamicObstacle
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.state import InitialState, Interval, PMState, STState
from commonroad.scenario.trajectory import Trajectory

from commonroad_sumo.simulation import InteractiveSumoSimulationWithMotionPlanner
from commonroad_sumo.utils import convert_state_to_state_type

from tests.resources import ResourceType

logger = logging.getLogger()


class CopyingMotionPlanner(TrajectoryPlannerInterface):
    def plan(
        self, sc: Scenario, pp: PlanningProblem, ref_path: Optional[np.ndarray] = None
    ) -> Trajectory:
        logger.debug(
            f"Planning for {pp.planning_problem_id} with initial state {pp.initial_state}"
        )
        new_state = convert_state_to_state_type(pp.initial_state, STState)
        new_state.time_step += 1
        assert isinstance(new_state.time_step, int)
        return Trajectory(initial_time_step=new_state.time_step, state_list=[new_state])


class DrivingMotionPlanner(TrajectoryPlannerInterface):
    def plan(
        self, sc: Scenario, pp: PlanningProblem, ref_path: Optional[np.ndarray] = None
    ) -> Trajectory:
        new_state = convert_state_to_state_type(pp.initial_state, STState)
        new_state.time_step += 1
        v = new_state.velocity
        assert isinstance(new_state.position, np.ndarray)
        x, y = new_state.position
        o = new_state.orientation
        assert isinstance(o, float)

        new_state.position = np.array([x + v * math.cos(o), y + v * math.sin(o)])

        assert isinstance(new_state.time_step, int)
        trajectory = Trajectory(
            initial_time_step=new_state.time_step, state_list=[new_state]
        )

        return trajectory


class TestInteractiveSumoSimulation:
    def test_stops_once_goal_region_is_reached(self):
        lanelet_network = LaneletNetwork()
        lanelet_network.add_lanelet(
            Lanelet(
                left_vertices=np.array([[2.0, 0.0], [2.0, 20.0]]),
                center_vertices=np.array([[1.0, 0.0], [1.0, 20.0]]),
                right_vertices=np.array([[0.0, 0.0], [0.0, 20.0]]),
                lanelet_id=1,
            )
        )

        scenario = Scenario(dt=0.1)
        scenario.add_objects(lanelet_network)

        initial_state = InitialState(
            time_step=0,
            position=np.array([1.0, 0.0]),
            orientation=0.5 * math.pi,
            velocity=0.5,
            acceleration=0,
            yaw_rate=0.0,
            slip_angle=0.0,
        )
        goal_state = PMState(
            time_step=Interval(0, 1000),
            # Chose a location that is not at the end of the road, so that SUMO does not accidentally remove our vehicle...
            position=Rectangle(2.0, 2.0, np.array([1.0, 15.0])),
        )
        goal_region = GoalRegion(state_list=[goal_state])
        planning_problem = PlanningProblem(
            planning_problem_id=1, initial_state=initial_state, goal_region=goal_region
        )
        planning_problem_set = PlanningProblemSet(
            planning_problem_list=[planning_problem]
        )

        interactive_simulation = (
            InteractiveSumoSimulationWithMotionPlanner.from_scenario(
                scenario,
                planning_problem_set,
            )
        )

        max_simulation_steps = 500
        driving_motion_planner = DrivingMotionPlanner()
        result = interactive_simulation.run(
            driving_motion_planner, max_simulation_steps=max_simulation_steps
        )
        ego_vehicle = list(result.ego_vehicles.values())[0]
        assert ego_vehicle.prediction is not None
        assert isinstance(ego_vehicle.prediction, TrajectoryPrediction)
        assert (
            len(ego_vehicle.prediction.trajectory.state_list) * 2 < max_simulation_steps
        ), "When the ego vehicle reaches the goal region, the simulation should be significantly shorter"
        goal_reached, _ = planning_problem.goal_reached(
            ego_vehicle.prediction.trajectory
        )
        assert goal_reached

    @pytest.mark.parametrize(
        "scenario_name",
        [
            "BEL_Brussels-63_1_T-1",
            "CHN_Tianjin-12_7_T-1",
            "DEU_Aschaffenburg-37_2_T-1",
            "USA_Phoenix-43_6_T-1",
            "HRV_Pula-3_1_T-1",
            "ESP_Bilbao-30_30_T-1",
            "DEU_Hennigsdorf-16_6_T-1",
        ],
    )
    def test_can_run_interactive_sumo_simulation(self, scenario_name: str):
        scenario_path = ResourceType.COMMONROAD_TRAJECTORY_SCENARIO.get_scenario_path(
            scenario_name
        )
        orig_scenario, planning_problem_set = CommonRoadFileReader(scenario_path).open()

        interactive_sumo_simulation = (
            InteractiveSumoSimulationWithMotionPlanner.from_scenario(
                orig_scenario, planning_problem_set
            )
        )
        copying_motion_planner = CopyingMotionPlanner()
        result = interactive_sumo_simulation.run(copying_motion_planner)
        for ego_vehicle in result.ego_vehicles.values():
            assert (
                ego_vehicle.prediction is not None
            ), f"Ego vehicle {ego_vehicle.obstacle_id} has no prediction"
            assert isinstance(
                ego_vehicle.prediction, TrajectoryPrediction
            ), f"The prediction of the ego vehicle {ego_vehicle.obstacle_id} is not a TrajectoryPrediction but {type(ego_vehicle.prediction)}"

        # Verify that the trajectory starts at the initial time step of the planning problem.
        planning_problem_solutions = result.get_planning_problem_solutions(
            vehicle_model=VehicleModel.ST
        )
        for solution in planning_problem_solutions:
            planning_problem = planning_problem_set.find_planning_problem_by_id(
                solution.planning_problem_id
            )
            assert (
                planning_problem.initial_state.time_step
                == solution.trajectory.initial_time_step
            ), "Solution trajectory created by interactive motion planning does not start at initial time step of planning problem"

        assert (
            len(result.scenario.dynamic_obstacles)
            == len(orig_scenario.dynamic_obstacles)
        ), "Amount of dynamic obstacles in interactive simulation result does not match amount of dynamic obstacles in original scenario"

        # Test whether the probe vehicles could be successfully simulated.
        for orig_obstacle in orig_scenario.dynamic_obstacles:
            assert isinstance(orig_obstacle.prediction, TrajectoryPrediction)

            simulated_obstacle = result.scenario.obstacle_by_id(
                orig_obstacle.obstacle_id
            )
            assert isinstance(
                simulated_obstacle, DynamicObstacle
            ), f"Obstacle {orig_obstacle.obstacle_id} is not a dynamic obstacle (It is a {type(simulated_obstacle)}). This usually means that it's trajectory conversion produced an invalid route."
            assert isinstance(
                simulated_obstacle.prediction, TrajectoryPrediction
            ), f"Dynamic obstacle {orig_obstacle.obstacle_id} has no trajectory prediction. This usually means that it could not be successfully simulated for its full trajectory, but the trajectory conversion produced a valid route."

            # Obstacles must start at the exact time step as in the original scenario.
            assert (
                orig_obstacle.initial_state.time_step
                == simulated_obstacle.initial_state.time_step
            )

        # TODO: It would be useful to check whether the predictions of the dynamic obstacles are correctly populated.
        # However, this is quite difficult since in many scenarios some vehicles encounter errors and have no prediction:
        # Vehicles which start or end in an intersection are especially difficult because
        # SUMO refuses to simulate them and evicts them after one simulation step.
        # Therefore, they are not part of the simulation for long and have no prediction.
        # To solve this, the traffic generation needs to take care of those vehicles and needs to create valid routes through the intersections.
        # However, it is unclear whether SUMO is even able to handle this.
