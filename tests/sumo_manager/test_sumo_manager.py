"""
Module tests of the module scenario_generator
"""

import pickle
import warnings
from typing import Tuple

import matplotlib as mpl

from commonroad.scenario.trajectory import Trajectory
from simulation.simulations import SimulationOption, simulate_scenario
from sumocr.visualization.gif import create_gif

mpl.use('TkAgg')

from sumocr.maps.scenario_wrapper import AbstractScenarioWrapper

from commonroad.scenario.scenario import Scenario
from commonroad.planning.planning_problem import PlanningProblemSet
from commonroad.common.solution import Solution, CommonRoadSolutionReader
######

import os
import re
from copy import deepcopy
from pathlib import Path

from commonroad.common.file_reader import CommonRoadFileReader
from crdesigner.conversion.sumo_map.errors import ScenarioException

from example_scripts.simulate_on_commonroad_map import simulate_cr_map
from sumocr.interface.sumo_simulation import SumoSimulation
from sumocr.interface.util import EgoCollisionError

from sumocr.maps.sumo_scenario import ScenarioWrapper
from sumocr.maps.util import get_scenario_name_from_crfile
from sumocr.sumo_config import DefaultConfig
from tests.common.marker import *
from tests.common.path import resource_root, output_root

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical System Group"
__credits__ = []
__version__ = "0.1"
__maintainer__ = "Peter Kocsis"
__email__ = "peter.kocsis@tum.de"
__status__ = "Integration"

resource_path_cr = os.path.join(resource_root("cr_maps"))
resource_path_sumo = os.path.join(resource_root("sumo_scenarios"))
output_path = output_root("__pycache__")

exception_whitelist = (ScenarioException,EgoCollisionError)


def collect_trajectory_based_scenarios(root_path: str):
    all_scenarios = [str(path.relative_to(root_path)) for path in Path(root_path).rglob('*.xml')]
    pattern = re.compile(r".+\d+_\d+_T-\d+\.xml")
    return [scenario for scenario in all_scenarios if pattern.match(scenario)]


def collect_sumo_scenarios(root_path: str):
    # all_scenarios = [str(path.relative_to(root_path)) for path in Path(root_path).rglob('*.xml')]
    all_folders = [x[0] for x in os.walk(root_path)]
    pattern = re.compile(r".+\d+_\d+_I-\d")
    return next(os.walk(root_path))[1]

# def simulate_scenario(mode: SimulationOption,
#                       conf: SumoConf,
#                       scenario_wrapper: AbstractScenarioWrapper,
#                       scenario_path: str,
#                       num_of_steps: int = None,
#                       planning_problem_set: PlanningProblemSet = None,
#                       solution: Solution = None,
#                       use_sumo_manager: bool = False):
#     """
#     Simulates an interactive scenario with specified mode
#
#     :param mode: 0 = without ego, 1 = with plugged in planner, 2 = with solution trajectory
#     :param conf: config of the simulation
#     :param scenario_wrapper: scenario wrapper used by the Simulator
#     :param scenario_path: path to the interactive scenario folder
#     :param num_of_steps: number of steps to simulate
#     :param planning_problem_set: planning problem set of the scenario
#     :param solution: solution to the planning problem
#     :param use_sumo_manager: indicates whether to use the SUMO Manager
#     :return: simulated scenario
#     """
#
# #     if use_sumo_manager:
# #         raise NotImplementedError("Usage of SUMO Manager is not supported yet.")
#
#     if num_of_steps is None:
#         num_of_steps = conf.simulation_steps
#
#     simulated_scenario = None
#     num_of_trials = 3
#
#     for _ in range(num_of_trials):
#         try:
#             sumo_interface = None
#             if use_sumo_manager:
#                 try:
#                     from commonroad_sumo_manager.crsumo.interface.sumo_interface import SumoInterface
#                 except ImportError:
#                     SumoInterface = None
#                     raise ImportError("CommonRoad SUMO Manager not installed!")
#
#                 sumo_interface = SumoInterface(use_docker=True)
#                 sumo_sim = sumo_interface.start_simulator()
#
#                 sumo_sim.send_sumo_scenario(conf.scenario_name,
#                                             scenario_path)
#             else:
#                 sumo_sim = SumoSimulation()
#
#             if planning_problem_set is not None:
#                 sumo_sim.planning_problem_set = planning_problem_set
#
#             # initialize simulation
#             sumo_sim.initialize(conf, scenario_wrapper)
#
#             # dict to store state list of the ego vehicle
#             dict_idx_to_list_state = defaultdict(list)
#
#             if mode is SimulationOption.WITHOUT_EGO:
#                 # simulation without ego vehicle
#                 for step in range(num_of_steps):
#                     # set to dummy simulation
#                     sumo_sim.dummy_ego_simulation = True
#                     sumo_sim.simulate_step()
#
#             elif mode is SimulationOption.MOTION_PLANNER:
#                 # simulation with plugged in planner
#
#                 # specify planning duration (1 step = 0.1 seconds)
#                 duration_planning = 80
#
#                 def run_simulation():
#                     ego_vehicles = sumo_sim.ego_vehicles
#                     for step in range(num_of_steps):
#                         if use_sumo_manager:
#                             ego_vehicles = sumo_sim.ego_vehicles
#                         # retrieve the CommonRoad scenario at the current time step
#                         commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(sumo_sim.current_time_step)
#                         for idx, ego_vehicle in enumerate(ego_vehicles.values()):
#                             # retrieve the current state of the ego vehicle
#                             state_current_ego = ego_vehicle.current_state
#
#                             # save to list of states for later creation of Trajectory object
#                             dict_idx_to_list_state[idx].append(state_current_ego)
#
#                             if duration_planning <= step:
#                                 # return if exceeds specified planning horizon
#                                 return
#
#                             next_state = copy.deepcopy(state_current_ego)
#                             # ====== plug in your motion planner here
#                             # example motion planner which decelerates to full stop
#                             a = -5.0
#                             dt = 0.1
#                             if next_state.velocity > 0:
#                                 v = next_state.velocity
#                                 x, y = next_state.position
#                                 o = next_state.orientation
#
#                                 next_state.position = np.array([x + v * cos(o) * dt, y + v * sin(o) * dt])
#                                 next_state.velocity += a * dt
#                             # ====== end of motion planner
#
#                             # update the ego vehicle with new trajectory with only 1 state for the current step
#                             next_state.time_step = 1
#                             trajectory_ego = [next_state]
#                             ego_vehicle.set_planned_trajectory(trajectory_ego)
#
#                         if use_sumo_manager:
#                             # set the modified ego vehicles to synchronize in case of using SUMO Manager
#                             sumo_sim.ego_vehicles = ego_vehicles
#
#                         sumo_sim.simulate_step()
#
#                 run_simulation()
#
#             elif mode is SimulationOption.SOLUTION:
#                 # simulation with given solution trajectory
#
#                 def run_simulation():
#                     ego_vehicles = sumo_sim.ego_vehicles
#
#                     for step in range(num_of_steps):
#                         if use_sumo_manager:
#                             ego_vehicles = sumo_sim.ego_vehicles
#                         for idx, ego_vehicle in enumerate(ego_vehicles.values()):
#                             # retrieve the current state of the ego vehicle
#                             state_current_ego = ego_vehicle.current_state
#
#                             # save to list of states for later creation of Trajectory object
#                             dict_idx_to_list_state[idx].append(state_current_ego)
#
#                             # update the ego vehicles with solution trajectories
#                             trajectory_solution = solution.planning_problem_solutions[idx].trajectory
#                             if len(trajectory_solution.state_list) <= step:
#                                 return
#
#                             next_state = copy.deepcopy(trajectory_solution.state_list[step])
#                             next_state.time_step = 1
#                             trajectory_ego = [next_state]
#                             ego_vehicle.set_planned_trajectory(trajectory_ego)
#
#                         if use_sumo_manager:
#                             # set the modified ego vehicles to synchronize in case of using SUMO Manager
#                             sumo_sim.ego_vehicles = ego_vehicles
#
#                         sumo_sim.simulate_step()
#
#                 run_simulation()
#
#             # retrieve the simulated scenario in CR format
#             simulated_scenario = sumo_sim.commonroad_scenarios_all_time_steps()
#
#             # stop the simulation
#             sumo_sim.stop()
#             if use_sumo_manager:
#                 sumo_interface.stop_simulator()
#
#             dict_idx_to_trajectory = {}
#
#             if mode is not SimulationOption.WITHOUT_EGO:
#                 for idx, list_states in dict_idx_to_list_state.items():
#                     trajectory = create_trajectory_from_list_states(list_states)
#                     dict_idx_to_trajectory[idx] = trajectory
#
#             return simulated_scenario, dict_idx_to_trajectory
#
#         except Exception as e:
#             warnings.warn(f"Unsuccessful simulation, trying again: {e}")
#
#     if simulated_scenario is None:
#         raise RuntimeError("Unexpected errors occurred during the simulation.")

@pytest.mark.timeout(300)
@pytest.mark.parametrize(
    "interactive_scenario_path", collect_sumo_scenarios(resource_path_sumo)[:1],
    # "solution_path", []
)
@module_test
@functional
def test_simulate_with_solution(interactive_scenario_path: str,
                                # solution_path: str
                                ):
    """
    Simulates an interactive scenario with a given solution

    :param interactive_scenario_path: path to the interactive scenario folder
    :param solution: solution to the planning problem
    :return: Tuple of the simulated scenario and the planning problem set
    """
    # solution = CommonRoadSolutionReader().open(solution_path)
    interactive_scenario_path = os.path.join(resource_path_sumo, interactive_scenario_path)
    with open(os.path.join(interactive_scenario_path, "simulation_config.p"), "rb") as input_file:
        conf = pickle.load(input_file)

    scenario_file = os.path.join(interactive_scenario_path, f"{conf.scenario_name}.cr.xml")
    scenario, planning_problem_set = CommonRoadFileReader(scenario_file).open()

    scenario_wrapper = AbstractScenarioWrapper()
    scenario_wrapper.sumo_cfg_file = os.path.join(interactive_scenario_path, f"{conf.scenario_name}.sumo.cfg")
    scenario_wrapper.lanelet_network = scenario.lanelet_network

    scenario_with_solution, dict_idx_to_trajectory = simulate_scenario(SimulationOption.WITHOUT_EGO, conf,
                                                                       scenario_wrapper,
                                                                       interactive_scenario_path,
                                                                       num_of_steps=conf.simulation_steps,
                                                                       planning_problem_set=planning_problem_set,
                                                                       solution=None,
                                                                       use_sumo_manager=True)
    scenario_with_solution.scenario_id = scenario.scenario_id
    create_gif(scenario_with_solution,
               "/home/klischat/Downloads/tmp2",
               trajectory=None,
               follow_ego=True,
               suffix=SimulationOption.SOLUTION.value)

# @pytest.mark.timeout(300)
# @module_test
# @functional
# def test_simulate_map_with_ego(sumo_scenario_rel_path):
#     cr_scenario_path = os.path.join(resource_path_sumo, sumo_scenario_rel_path, sumo_scenario_rel_path + ".cr.xml")
#     scenario_output_folder = os.path.join(output_path, os.path.dirname(sumo_scenario_rel_path))
#     scenario_path_sumo = os.path.join(resource_path_sumo, sumo_scenario_rel_path)
#
#     # Expected scenario
#     _, cr_planning_problem_set = CommonRoadFileReader(cr_scenario_path).open()
#
#     try:
#         # Simulation
#         scenario_name = sumo_scenario_rel_path
#         config = DefaultConfig()
#         config.scenario_name = scenario_name
#         config.scenarios_path = scenario_path_sumo
#
#         # convert commonroad xml to sumo net file, then generate add file + rou file + cfg file
#         scenario_wrapper = ScenarioWrapper.init_from_scenario(config)
#
#         sumo_sim = SumoSimulation()
#         sumo_sim.planning_problem_set = cr_planning_problem_set
#         sumo_sim.initialize(config, scenario_wrapper)
#
#         for _ in range(config.simulation_steps):
#             ego_vehicles = sumo_sim.ego_vehicles
#             commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(
#                 sumo_sim.current_time_step)
#
#             # assert len(commonroad_scenario.obstacles) > 0
#             # plan trajectories for all ego vehicles
#             for id, ego_vehicle in ego_vehicles.items():
#                 current_state = ego_vehicle.current_state
#
#                 # own implementation for testing - ego vehicle just stays in the initial position
#                 next_state = deepcopy(current_state)
#                 next_state.time_step = 1
#
#                 ego_vehicle.set_planned_trajectory([next_state])
#
#             sumo_sim.simulate_step()
#
#         # Generated scenario
#         out_scenario = sumo_sim.commonroad_scenarios_all_time_steps()
#         sumo_sim.stop()
#
#     except Exception as exp:
#         if not isinstance(exp, exception_whitelist):
#             raise exp
#         else:
#             pytest.skip(str(exp))
#             return
