# Interactive Simulations

Interactive Simulations enable you to execute your motion planner in tandem with SUMO.
 During an interactive simulation, SUMO will simulate all dynamic obstacles, while your motion planner will plan the trajectory to solve a planning problem. The SUMO Simulation (and the dynamic obstacles) will react to the behaviour of your ego vehicle.

## Quickstart

```python
from pathlib import Path
from typing import Optional
import math
import copy

from commonroad.common.file_writer import CommonRoadFileWriter
from commonroad.scenario.scenario import Scenario
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.planning.planner_interface import TrajectoryPlannerInterface
from commonroad.scenario.trajectory import Trajectory

from commonroad_sumo.interactive_scenarios.simulations import (
    InteractiveSumoSimulation,
)
import numpy as np

class MyAwesomeMotionPlanner(TrajectoryPlannerInterface):
    """
    My awesome motion planner that is not very good: The ego vehicle just stays where it is.
    """
    def plan(
        self,
        sc: Scenario,
        pp: PlanningProblem,
        ref_path: np.ndarray | None = None,
    ) -> Trajectory:
        next_state = copy.deepcopy(pp.initial_state)
        next_state.time_step += 1
        return Trajectory(
            initial_time_step=next_state.time_step, state_list=[next_state]
        )

# Replace with the path to your scenario
commonroad_scenario_file = Path("<scenario id>.xml")

interactive_sumo_simulation = InteractiveSumoSimulation.from_file(
    commonroad_scenario_file
)
result = interactive_sumo_simulation.run(motion_planner=MyAwesomeMotionPlanner())

planned_scenario = result.get_scenario_with_ego_vehicles_as_dynamic_obstacles()
# Replace the result path with the path where you want to save the result
CommonRoadFileWriter(planned_scenario, result.planning_problem_set).write_to_file(
    "./result.xml"
)
```
After executing the script above, you can check `./result.xml` and observe the behavior of your ego vehicle and all other dynamic obstacles.

## Write Your Own Motion Planner

Your motion planner *must* implement the `TrajectoryPlannerInterface` from commonroad-io. During the interactive simulation, the planner will be called to retrieve the new planned trajectory. The trajectory that is returned by your motion planner, *must* be at least 1 state but can contain as many more states as you like, but it does not have to reach the goal region. Through the length of the trajectory, you can influence how often the motion planner is called, because your motion planner will be called continously each time after the ego vehicle has driven the last trajectory. Note however, that the `InteractiveSumoSimulation` can be configured with an optional `reevaluation_interval`. If this parameter is given, your trajectory will be cut down to the `reevaluation_interval` and your motion planner will be called once the cut trajectory was driven (which might be shorter than the trajectory your motion planner created.)

Your motion planner will receive the scenario and the planning problem as arguments. The scenario, contains all dynamic obstacles with their states to the current time step. The planning problem in turn will be aligned to the current time step. For this purpose the initial state of the planning problem is set to either:

- the original state of the planning problem (this is the case, for the first call to your motion planner), or
- the last state of the planned trajectory (this is the case, for all subsequent calls to your motion planner).
In contrast, the goal state of the planning problem will not be modified.

Your motion planner *must not* modify the initial state of the planning problem (i.e. use `copy.deepcopy` for the state) and must take care of the time steps (i.e. `new_state.time_step += 1`).

## Internals

### Simulation Loop

1. The state of the ego vehicle is updated to the state in the trajectory. If there is no trajectory for this time step, the motion planner will be called.
2. The returned trajectory is cut to the `reevaluation_interval` and the planning problem initial state is aligned to the end of the trajectory
2. The new states of all dynamic obstacles are fetched from SUMO.
3. The simulation is advanced one step.
4. If all ego vehicles have reached their goal region, the simulation is stopped, otherwise the simulation continues
