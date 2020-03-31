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
from scenarios.Cornaredo.sumo_config import SumoCommonRoadConfig as conf  # adpat to corresponding configuration file


__author__ = "Moritz Klischat, Chuxuan Li"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__date__ = "2020-03-28"


scenario_name = 'Madrid'
scenario_folder = os.path.join(os.path.dirname(__file__),'../scenarios')

cr_file = os.path.join(scenario_folder, scenario_name, scenario_name + '.xml')  # path to cr_map_file
net_file = os.path.join(scenario_folder, scenario_name, scenario_name + '.net.xml') # path to sumo_net_file


# convert commonroad xml to sumo net file
max_node_distance:int = 15
overwrite_speed_limit = 120  # [m/s]
total_lanes_length, _ = ScenarioWrapper.init_from_cr_file(cr_file, net_file, max_node_distance, overwrite_speed_limit, conf)


# generate commonroad map + add file + rou file + cfg file
ScenarioWrapper.init_from_net_file(net_file, conf.dt, conf.n_vehicles_max, conf.max_veh_per_km, conf.n_ego_vehicles,
                                   conf.ego_ids, conf.ego_start_time, conf.departure_time_ego, conf.departure_interval_vehicles,
                                   conf.veh_per_second, scenario_folder, conf.fringe_factor, conf.veh_distribution,
                                   conf.veh_params, conf.driving_params, total_lanes_length, cr_file)

#
# # start sumo simulation with ego vehicles
# sumo_sim = SumoSimulation()
# sumo_sim.initialize(conf)
#
# output_folder = scenario_folder #"/path/to/output_folder"
#
# for t in range(conf.simulation_steps):
#     ego_vehicles = sumo_sim.ego_vehicles
#     commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(sumo_sim.current_time_step)
#
#     # plan trajectories for all ego vehicles
#     for id, ego_vehicle in ego_vehicles.items():
#         current_state = ego_vehicle.current_state
#         ego_trajectory = # plug in a trajectory planner here
#         ego_vehicle.set_planned_trajectory(ego_trajectory)
#
#     sumo_sim.simulate_step()
#
# sumo_sim.stop()
#
# create_video(sumo_sim, conf.video_start, conf.video_end, output_folder)