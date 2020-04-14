from copy import deepcopy
from sumo_client import SumoClient
from sumo_config.default import SumoCommonRoadConfig
import argparse

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "1.0.0"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Testing"

def test_scenario(scenario_name):
    print("Testing {}".format(scenario_name))
    conf = SumoCommonRoadConfig(scenario_name)

    sumo_sim = SumoClient()
    sumo_sim.initialize(conf)

    for t in range(conf.simulation_steps):
        ego_vehicles = sumo_sim.ego_vehicles()
        time_step = sumo_sim.current_time_step()
        commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(time_step)

        # plan trajectories for all ego vehicles
        for id, ego_vehicle in ego_vehicles.items():
            current_state = ego_vehicle.current_state
            state = deepcopy(current_state)
            state.time_step = 1
            ego_trajectory = [state]
            ego_vehicle.set_planned_trajectory(ego_trajectory)

        sumo_sim.simulate_step()

    sumo_sim.stop()
    print("Testing {} ended".format(scenario_name))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Testing a defined map by running SUMO simulation')
    parser.add_argument('scenario', metavar='SCENARIO', type=str, nargs=1, help='the name of the scenario to be tested')

    args = parser.parse_args()
    test_scenario(args.scenario[0])