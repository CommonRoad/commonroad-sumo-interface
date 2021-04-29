'''
Integration tests of the CommonRoad-SUMO-Manager repository
'''
# from example.simulate_scenario import *
# from example.convert_scenario import *
from config import CONFIG_TYPE
# from not_for_public_repo.scenario_converter.convert_scenarios import convert_scenario
from simulation.simulations import simulate_scenario, SimulationOption, simulate_without_ego
from sumocr.sumo_config import DefaultConfig
from tests.common.marker import *
from tests.common.path import *
from multiprocessing import Process
import pytest
import filecmp
import time
import os

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical System Group"
__credits__ = []
__version__ = "0.1"
__maintainer__ = "Peter Kocsis"
__email__ = "peter.kocsis@tum.de"
__status__ = "Integration"

# from tests.common.path import reference_root, output_root


@pytest.mark.parametrize("num_of_simulations", [1, 2, 8])
@integration_test
@functional
def test_simulate_scenario(num_of_simulations):
    scenario_name = "DEU_Muehlhausen-1_1_I-1-1"
    processes = list()
    for _ in range(num_of_simulations):
        processes.append(Process(target=simulate_without_ego,
                                 kwargs={"interactive_scenario_path": os.path.join(os.path.dirname(__file__),
                                                                                   "resources", scenario_name),
                                         "use_sumo_manager": True}))

    for process in processes:
        process.daemon = True
        process.start()

    for process in processes:
        process.join()

    assert any([process.exitcode == 0 for process in processes])


@integration_test
@nonfunctional
def test_simulate_scenario_time():
    interactive_scenario_path = os.path.join(os.path.dirname(__file__), "../sumo_manager/resources/DEU_Ibbenbueren-4_1_I-1-1")
    start = time.time()
    simulated_scenario_without_ego, planning_problem_set = simulate_without_ego(interactive_scenario_path,
                                                                                output_folder_path=None,
                                                                                use_sumo_manager = True)

    end = time.time()
    elapsed_time_sec = end - start
    assert elapsed_time_sec < 20.0


# @integration_test
# @functional
# def test_convert_scenario():
#     scenario_path = os.path.join(os.path.dirname(__file__), "resources", "a9.xml")
#     ref_path = reference_root("test_convert_scenario")
#     out_path = output_root("test_convert_scenario")
#     convert_scenario(scenario_path,
#                      config_type=CONFIG_TYPE.SUMO_CONFIG_1,
#                      output_folder_path=out_path)
#
#     def recursive_dir_compare(dcmp):
#         # TODO: set the seed of SUMO to ensure that always the same traffic is generated with the same settings
#         # assert len(dcmp.diff_files) == 0, f"Different file was found {dcmp.diff_files}"
#         assert len(dcmp.left_only) == 0, f"Missing file was found {dcmp.left_only}"
#         assert len(dcmp.right_only) == 0, f"Additional unnecessary file was found {dcmp.right_only}"
#         for sub_dcmp in dcmp.subdirs.values():
#             recursive_dir_compare(sub_dcmp)
#
#     dcmp = filecmp.dircmp(os.path.join(ref_path, scenario_path), os.path.join(out_path, scenario_path))
#     recursive_dir_compare(dcmp)


# @integration_test
# @nonfunctional
# def test_convert_scenario_time():
#     scenario_name = "a9.xml"
#     out_path = output_root("test_convert_scenario_time")
#     start = time.time()
#     convert_scenario(os.path.join(os.path.dirname(__file__), "resources/", scenario_name), config_type=CONFIG_TYPE.SUMO_CONFIG_1,
#                      output_folder_path=out_path)
#     end = time.time()
#     elapsed_time_sec = end - start
#     assert elapsed_time_sec < 60


@integration_test
@nonfunctional
def test_simulate_complex_scenario():
    scenario_name = "DEU_Muehlhausen-1_1_I-1-1"
    start = time.time()
    simulate_without_ego(os.path.join(os.path.dirname(__file__), "resources", scenario_name),
                         create_GIF=False,
                         use_sumo_manager=True)