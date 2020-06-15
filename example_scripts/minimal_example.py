"""
Minimal example, plugging in of trajectory planner required.
"""
import copy
import os
from typing import List

from commonroad.scenario.trajectory import State
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.common.file_writer import CommonRoadFileWriter

from sumo2cr.interface.sumo_simulation import SumoSimulation
from sumo2cr.maps.scenario_wrapper import ScenarioWrapper
from sumo2cr.visualization.video import create_video

from scenarios.Madrid.scenario_config import Conf

from crmapconverter.sumo_map.cr2sumo import CR2SumoMapConverter

__author__ = "Moritz Klischat"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "1.0.0"
__maintainer__ = "Moritz Klischat"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Released"

config = Conf()
cr_file = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'scenarios',
                 config.scenario_name, config.scenario_name + '.cr.xml'))

# Change this as you see fit
output_folder = os.path.dirname(cr_file)
print("Reading file:", cr_file, " Outputing to folder:", output_folder)

scenario, _ = CommonRoadFileReader(cr_file).open()
wrapper = CR2SumoMapConverter(scenario.lanelet_network, config)
wrapper.convert_to_net_file(os.path.dirname(cr_file))

##
## SIMULATION
##
sumo_sim = SumoSimulation()
sumo_sim.initialize(config, wrapper)

for t in range(config.simulation_steps):
    ego_vehicles = sumo_sim.ego_vehicles
    commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(
        sumo_sim.current_time_step)

    # plan trajectories for all ego vehicles
    for id, ego_vehicle in ego_vehicles.items():
        current_state = ego_vehicle.current_state

        # plug in a trajectory planner here, currently staying on initial state
        next_state = copy.deepcopy(current_state)
        next_state.time_step = 1
        ego_trajectory: List[State] = [next_state]

        ego_vehicle.set_planned_trajectory(ego_trajectory)

    sumo_sim.simulate_step()

sumo_sim.stop()

##
## WRITE TO FILE
##
simulated_scenario = sumo_sim.commonroad_scenarios_all_time_steps()
CommonRoadFileWriter(simulated_scenario,
                     None,
                     author=scenario.author,
                     affiliation=scenario.affiliation,
                     source=scenario.source,
                     tags=scenario.tags,
                     location=scenario.location).write_scenario_to_file(
                         os.path.join(
                             output_folder,
                             config.scenario_name + ".simulated.cr.xml"),
                         overwrite_existing_file=True)

create_video(sumo_sim, config.video_start, config.video_end, output_folder)
