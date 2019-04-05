import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from typing import List
from commonroad.visualization.draw_dispatch_cr import draw_object
from sumo_roadnet import RoadConverter
from sumo2cr.maps.sumo_scenario import ScenarioWrapper
from commonroad.common.util import Interval
from commonroad.scenario.trajectory import State

from scenarios.cross_example_map.scenario_config import Conf as conf
net_file = "/home/klischat/GIT_REPOS/sumo-interface/scenarios/cross_example_map/cross_example_map.net.xml"

# parameters
n_vehicles_max:int= 50
n_ego_vehicles:int= 5
ego_ids:List[int]=[]
initial_states:List[State]=[]
ego_start_time:int=20
departure_time_ego = 0
departure_interval_vehicles = Interval(0,20)

# generate commonroad map + rou file + trip file
scenario = ScenarioWrapper.full_conversion_from_net(net_file, n_vehicles_max, n_ego_vehicles, ego_ids, initial_states, ego_start_time, departure_time_ego, departure_interval_vehicles)
plt.figure(figsize=(25, 25))
draw_object(scenario.lanelet_network)
plt.autoscale()
plt.axis('equal')
plt.show()