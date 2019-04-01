from pathConfig import *
from sumo_roadnet import RoadConverter
import subprocess
from threading import Thread
import queue


netedit_queue = queue.Queue()


def start_netedit(net_file):
    args = ['netedit', '-s', net_file]
    p = subprocess.Popen(args)
    netedit_queue.put(p)


net_files = [
    '/simple_crossing/simple_crossing.net.xml',
    '/traci_tls/cross.net.xml',
    '/Bologna_small-0.29.0/acosta_buslanes.net.xml'
]


for net_file in net_files:
    sumo_net_file = PROJECT_DIR + '/SUMO-CR-Interface/scenarios' + net_file
    road_converter = RoadConverter(sumo_net_file)

    t = Thread(target=start_netedit, args=(sumo_net_file, ))
    t.start()

    road_converter.print_lanelet_net()
    netedit_queue.get().kill()
