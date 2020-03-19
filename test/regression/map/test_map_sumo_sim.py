from copy import deepcopy
from commonroad.visualization.draw_dispatch_cr import draw_object
from sumo2cr.interface.sumo_simulation import SumoSimulation
from sumo2cr.visualization.video import create_video
from sumo_config.default import SumoCommonRoadConfig
import sys
import argparse

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "1.0.0"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Testing"

parser = argparse.ArgumentParser(description='Testing a defined map by running SUMO simulation')
parser.add_argument('scenario', metavar='SCENARIO', type=str, nargs=1, help='the name of the scenario to be tested')

args = parser.parse_args()

# Define the desired scenario here
print("Testing {}".format(args.scenario[0]))
conf = SumoCommonRoadConfig(args.scenario[0])

sumo_sim = SumoSimulation()
sumo_sim.initialize(conf)

for t in range(conf.simulation_steps):
    ego_vehicles = sumo_sim.ego_vehicles
    commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(sumo_sim.current_time_step)

    # plan trajectories for all ego vehicles
    for id, ego_vehicle in ego_vehicles.items():
        current_state = ego_vehicle.current_state
        state = deepcopy(current_state)
        state.time_step = 1
        ego_trajectory = [state]
        ego_vehicle.set_planned_trajectory(ego_trajectory)

    sumo_sim.simulate_step()

sumo_sim.stop()
scenario = sumo_sim.commonroad_scenarios_all_time_steps()
