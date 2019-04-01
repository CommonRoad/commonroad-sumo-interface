import os

import matplotlib.pyplot as plt

from commonroad.visualization.draw_dispatch_cr import draw_object
from sumo_roadnet import RoadConverter
from pathConfig import *

net_file = os.path.join(PROJECT_DIR, '/home/stefanie/PycharmProjects/CoInCiDE/sumo-interface/scenarios'
                                     '/sumolympics/sumolympics.net.xml')

road_converter = RoadConverter(net_file)
cr_net = road_converter.get_lanelet_net()

### draw commonroad road network
plt.figure(figsize=(25, 25))
plt.gca().set_aspect('equal')
draw_object(cr_net)
plt.show()

### or alternatively:
road_converter.print_lanelet_net()
