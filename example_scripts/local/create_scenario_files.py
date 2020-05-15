"""
Converts net.xml to Commonroad xml files and creates rou files for simulation.
"""

import os
import matplotlib.pyplot as plt
from typing import List
from commonroad.visualization.draw_dispatch_cr import draw_object
from sumo2cr.maps.sumo_scenario import ScenarioWrapper
from commonroad.common.util import Interval
from commonroad.scenario.trajectory import State
from scenarios.a9.scenario_config import Conf as conf

__author__ = "Moritz Klischat"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "1.0.0"
__maintainer__ = "Moritz Klischat"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Released"

scenario_folder = os.path.join(os.path.dirname(__file__),'../scenarios')

net_file = os.path.join(scenario_folder, 'a9/a9.net.xml')
sumo_cfg_file = os.path.join(scenario_folder, 'a9/a9.sumo.cfg')

# parameters
convert_map = True
cr_map_path = None  # if no cr map file is specified, a cr map will be automatically converted by opendrive

if convert_map:
    # generate commonroad map + add file + rou file + cfg file
    scenario = ScenarioWrapper.init_from_net_file(net_file, scenario_folder, cr_map_path, conf)
else:
    # generate rou file
    scenario = ScenarioWrapper.recreate_route_file(sumo_cfg_file, conf)

plt.figure(figsize=(25, 25))
draw_object(scenario.lanelet_network)

plt.autoscale()
plt.axis('equal')
plt.xlim([290,380])
plt.ylim([195,250])
plt.show()