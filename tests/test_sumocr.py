"""
Module tests of the module scenario_generator
"""
import os
import re
from copy import deepcopy
from pathlib import Path
import numpy as np

from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.common.solution import CommonRoadSolutionReader
from commonroad.scenario.scenario import Scenario
from crdesigner.conversion.sumo_map.errors import ScenarioException

# from example_scripts.simulate_on_commonroad_map import simulate_cr_map
from simulation.simulations import simulate_without_ego, simulate_with_solution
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
resource_path_interactive_scenarios= os.path.join(resource_root("interactive_scenarios"))
output_path = output_root("__pycache__")

exception_whitelist = (ScenarioException)


def collect_trajectory_based_scenarios(root_path: str):
    all_scenarios = [str(path.relative_to(root_path)) for path in Path(root_path).rglob('*.xml')]
    pattern = re.compile(r".+\d+_\d+_T-\d+\.xml")
    return [scenario for scenario in all_scenarios if pattern.match(scenario)]


def collect_sumo_scenarios(root_path: str):
    # all_scenarios = [str(path.relative_to(root_path)) for path in Path(root_path).rglob('*.xml')]
    all_folders = [x[0] for x in os.walk(root_path)]
    pattern = re.compile(r".+\d+_\d+_I-\d")
    return next(os.walk(root_path))[1]


@pytest.mark.timeout(300)
@pytest.mark.parametrize(
    "scenario_rel_path", [
        "USA_US101-26_2_I-1-1",
    ],
)
@module_test
@functional
def test_compatibility_interactive_scenarios(scenario_rel_path):
    scenario_path = os.path.join(resource_path_interactive_scenarios, scenario_rel_path)
    scenario_output_folder = os.path.join(output_path, os.path.dirname(scenario_rel_path))
    path_solutions = os.path.join(scenario_path, "solution.xml")
    solution = CommonRoadSolutionReader.open(path_solutions)

    scenario, pp, egos = simulate_with_solution(interactive_scenario_path=scenario_path,
                                                solution=solution,
                                                create_video=False,
                                                use_sumo_manager=False)
    assert isinstance(scenario, Scenario)


# @pytest.mark.timeout(300)
# @pytest.mark.parametrize(
#     "scenario_rel_path", [
#         "DEU_Test-1_1_T-1.xml",
#         "DEU_Test-2_1_T-1.xml",
#         "USA_US101-12_3_T-1.xml",
#     ],
# )
# @module_test
# @functional
# def test_simulate_map(scenario_rel_path):
#     scenario_path = os.path.join(resource_path_cr, scenario_rel_path)
#     scenario_output_folder = os.path.join(output_path, os.path.dirname(scenario_rel_path))
#
#     try:
#         simulate_cr_map(cr_scenario_file=scenario_path,
#                         output_folder_path=scenario_output_folder,
#                         creating_video=False)
#     except Exception as exp:
#         if not isinstance(exp, exception_whitelist):
#             raise exp
#         else:
#             pytest.skip(str(exp))
#             return


@pytest.mark.timeout(300)
@pytest.mark.parametrize(
    "sumo_scenario_rel_path", collect_sumo_scenarios(resource_path_sumo),
)
@module_test
@functional
def test_simulate_map_with_ego(sumo_scenario_rel_path):
    cr_scenario_path = os.path.join(resource_path_sumo, sumo_scenario_rel_path, sumo_scenario_rel_path + ".cr.xml")
    scenario_output_folder = os.path.join(output_path, os.path.dirname(sumo_scenario_rel_path))
    scenario_path_sumo = os.path.join(resource_path_sumo, sumo_scenario_rel_path)

    # Expected scenario
    _, cr_planning_problem_set = CommonRoadFileReader(cr_scenario_path).open()

    try:
        # Simulation
        scenario_name = sumo_scenario_rel_path
        config = DefaultConfig()
        config.scenario_name = scenario_name
        config.scenarios_path = scenario_path_sumo

        # convert commonroad xml to sumo net file, then generate add file + rou file + cfg file
        scenario_wrapper = ScenarioWrapper.init_from_scenario(config)

        sumo_sim = SumoSimulation()
        sumo_sim.planning_problem_set = cr_planning_problem_set
        sumo_sim.initialize(config, scenario_wrapper)

        for _ in range(config.simulation_steps):
            ego_vehicles = sumo_sim.ego_vehicles
            commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(
                sumo_sim.current_time_step)

            # assert len(commonroad_scenario.obstacles) > 0
            # plan trajectories for all ego vehicles
            for id, ego_vehicle in ego_vehicles.items():
                current_state = ego_vehicle.current_state

                # own implementation for testing - ego vehicle just stays in the initial position
                next_state = deepcopy(current_state)
                next_state.time_step = 1
                next_state.position = current_state.position + np.array([np.cos(current_state.orientation) * current_state.velocity * config.dt,
                                                                         np.sin(current_state.orientation) * current_state.velocity * config.dt])

                ego_vehicle.set_planned_trajectory([next_state])

            sumo_sim.simulate_step()

        # Generated scenario
        out_scenario = sumo_sim.commonroad_scenarios_all_time_steps()
        sumo_sim.stop()

    except Exception as exp:
        if not isinstance(exp, exception_whitelist):
            raise exp
        else:
            pytest.skip(str(exp))
            return
