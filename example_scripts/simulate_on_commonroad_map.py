"""
Tutorial script, which
-converts a CommonRoad (cr) lanelet_network from an .xml file to a sumo net file .net.xml,
-creates rou files and an additional configuration file for sumo simulation,
-uses net file and rou file to start a sumo simulation with an ego vehicle.
"""
import argparse
import os
import sys

from commonroad.common.file_reader import CommonRoadFileReader

from sumocr.maps.sumo_scenario import ScenarioWrapper
from sumocr.interface.sumo_simulation import SumoSimulation
from sumocr.maps.util import get_scenario_name_from_crfile
from sumocr.sumo_config import DefaultConfig
from sumocr.visualization.video import create_video


__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical System Group"
__credits__ = []
__version__ = "0.1"
__maintainer__ = "Moritz Klischat"
__email__ = "moritz.klischat@tum.de"
__status__ = "Integration"


def simulate_map_argsparser() -> argparse.ArgumentParser:
    """Returns a parser for the script's arguments"""
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "-i", "--input_scenario", type=str,
        default="./scenarios/DEU_A9-1_1_T-1/DEU_A9-1_1_T-1.cr.xml",
        help="Path to the CommonRoad scenario"
    )
    parser.add_argument(
        "-o", "--output", type=str, default=None, help="Output folder path",
    )
    parser.add_argument(
        "-v", "--video", action="store_true", default=False, help="Create video",
    )
    return parser


def simulate_cr_map(cr_scenario_file: str, output_folder_path: str = None, creating_video: bool = False):

    assert not creating_video or output_folder_path is not None, \
        "The output folder path was not defined for video creation"

    if output_folder_path is None:
        output_folder_path = os.path.dirname(cr_scenario_file)

    conf = DefaultConfig()
    conf.scenario_name = get_scenario_name_from_crfile(cr_scenario_file)
    conf.n_ego_vehicles = 0
    conf.ego_ids = []
    conf.scenarios_path = output_folder_path

    # convert commonroad xml to sumo net file, then generate add file + rou file + cfg file
    scenario_wrapper = ScenarioWrapper.init_from_cr_file(cr_scenario_file, conf)

    # start sumo simulation with ego vehicles
    sumo_sim = SumoSimulation()
    sumo_sim.initialize(conf, scenario_wrapper=scenario_wrapper)

    for t in range(conf.simulation_steps):
        sumo_sim.simulate_step()

    sumo_sim.stop()

    if creating_video:
        print(f"Creating video {cr_scenario_file}")
        create_video(sumo_sim, conf.video_start, conf.video_end, output_folder_path)
        print(f"Video {cr_scenario_file} created")


if __name__ == '__main__':
    arguments = simulate_map_argsparser().parse_args(sys.argv[1:])
    simulate_cr_map(cr_scenario_file=arguments.input_scenario,
                    output_folder_path=arguments.output,
                    creating_video=arguments.video)
