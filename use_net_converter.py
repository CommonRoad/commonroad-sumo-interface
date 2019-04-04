import os
import matplotlib.pyplot as plt
from typing import List
from commonroad.visualization.draw_dispatch_cr import draw_object
from sumo_roadnet import RoadConverter
from sumo2cr.maps.sumo_scenario import SumoScenario
from config import conf
from commonroad.common.util import Interval
from commonroad.scenario.trajectory import State
from pathConfig import *

net_file = "/home/klischat/GIT_REPOS/sumo-interface/scenarios/test_convert/test_convert.net.xml"

road_converter = RoadConverter(net_file)
cr_net = road_converter.get_lanelet_net()

### draw commonroad road network
plt.figure(figsize=(25, 25))
plt.gca().set_aspect('equal')
draw_object(cr_net)
plt.show()

### or alternatively:
road_converter.print_lanelet_net()


# parameters
n_vehicles_max:int= 10
n_ego_vehicles:int= 3
ego_ids:List[int]=[]
initial_states:List[State]=[]
ego_start_time:int=10
departure_interval_vehicles = Interval(0,conf.simulation_steps)

# generate commonroad map + rou file + trip file
SumoScenario.generate_from_net_file(net_file,n_vehicles_max, n_ego_vehicles,ego_ids,initial_states,ego_start_time,departure_interval_vehicles)