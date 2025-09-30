import copy
import logging
import math
from pathlib import Path
from typing import Optional

import numpy as np
from commonroad.common.file_writer import CommonRoadFileWriter
from commonroad.planning.planner_interface import TrajectoryPlannerInterface
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.trajectory import Trajectory

from commonroad_sumo.simulation import (
    InteractiveSumoSimulationWithMotionPlanner,
)


class DeaceleratingPlanner(TrajectoryPlannerInterface):
    def plan(
        self,
        sc: Scenario,
        pp: PlanningProblem,
        ref_path: Optional[np.ndarray] = None,
    ) -> Trajectory:
        next_state = copy.deepcopy(pp.initial_state)
        next_state.time_step += 1
        next_state.steering_angle = 0.0
        a = -2.0
        dt = 0.1
        if next_state.velocity > 0:
            v = next_state.velocity
            x, y = next_state.position
            o = next_state.orientation

            next_state.position = np.array(
                [x + v * math.cos(o) * dt, y + v * math.sin(o) * dt]
            )
            next_state.velocity += a * dt

        return Trajectory(
            initial_time_step=next_state.time_step, state_list=[next_state]
        )


logger = logging.getLogger("commonroad_sumo")
logger.setLevel(logging.INFO)
logger.addHandler(logging.StreamHandler())

commonroad_scenario_file = Path(
    "./tests/resources/trajectory_scenarios/BEL_Brussels-63_1_T-1.xml"
)

interactive_sumo_simulation = InteractiveSumoSimulationWithMotionPlanner.from_file(
    commonroad_scenario_file,
)
result = interactive_sumo_simulation.run(motion_planner=DeaceleratingPlanner())
result.create_video("/tmp")

planned_scenario = result.get_scenario_with_ego_vehicles_as_dynamic_obstacles()
CommonRoadFileWriter(planned_scenario, result.planning_problem_set).write_to_file(
    "/tmp/USA.solution.xml"
)
