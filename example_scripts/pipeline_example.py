"""
Tutorial script, which
-converts a CommonRoad (cr) lanelet_network from an .xml file to a sumo net file .net.xml,
-creates rou files and an additional configuration file for sumo simulation,
-uses net file and rou file to start a sumo simulation with an ego vehicle.
"""

import os
import matplotlib.pyplot as plt
from typing import List
from commonroad.visualization.draw_dispatch_cr import draw_object
from commonroad.common.util import Interval
from commonroad.scenario.trajectory import State
from sumo2cr.maps.sumo_scenario import ScenarioWrapper
from sumo2cr.interface.sumo_simulation import SumoSimulation
from sumo2cr.visualization.video import create_video
from scenarios.Madrid.sumo_config import SumoConf   # adpat to corresponding configuration file

conf = SumoConf()

__author__ = "Moritz Klischat, Chuxuan Li"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__date__ = "2020-03-28"


conf.scenario_name = 'Madrid_2'
scenario_folder = os.path.join(os.path.dirname(__file__),'../scenarios')

cr_file = os.path.join(scenario_folder, conf.scenario_name, conf.scenario_name + '.xml')  # path to cr_map_file

# convert commonroad xml to sumo net file, then generate add file + rou file + cfg file
scenario_wrapper = ScenarioWrapper.init_from_cr_file(cr_file, scenario_folder, conf)

# start sumo simulation with ego vehicles
sumo_sim = SumoSimulation()
sumo_sim.initialize(conf, scenario_wrapper=scenario_wrapper)

output_folder = scenario_folder #"/path/to/output_folder"

for t in range(conf.simulation_steps):
    ego_vehicles = sumo_sim.ego_vehicles
    commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(sumo_sim.current_time_step)

    # # plan trajectories for all ego vehicles
    # for id, ego_vehicle in ego_vehicles.items():
    #     current_state = ego_vehicle.current_state
    #     ego_trajectory = # plug in a trajectory planner here
    #     ego_vehicle.set_planned_trajectory(ego_trajectory)

    sumo_sim.simulate_step()

sumo_sim.stop()

create_video(sumo_sim, conf.video_start, conf.video_end, output_folder)

print('Finished!')