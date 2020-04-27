from copy import deepcopy
from sumo_interface import SumoInterface
from sumo_config.default import SumoCommonRoadConfig
from docker_runner import DockerRunner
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
    conf = SumoCommonRoadConfig()
    conf.scenario_name = scenario_name

    sumo_interface = SumoInterface()
    sumo_client = sumo_interface.start_session()

    sumo_client.initialize(conf)

    for t in range(conf.simulation_steps):
        ego_vehicles = sumo_client.ego_vehicles
        time_step = sumo_client.current_time_step
        commonroad_scenario = sumo_client.commonroad_scenario_at_time_step(time_step)

        # plan trajectories for all ego vehicles
        for id, ego_vehicle in ego_vehicles.items():
            current_state = ego_vehicle.current_state
            state = deepcopy(current_state)
            state.time_step = 1
            ego_trajectory = [state]
            ego_vehicle.set_planned_trajectory(ego_trajectory)

        sumo_client.simulate_step()

    sumo_client.stop()
    sumo_client.stop_server()
    print("Testing {} ended".format(scenario_name))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Testing a defined map by running SUMO simulation')
    parser.add_argument('scenario', metavar='SCENARIO', type=str, nargs=1, help='the name of the scenario to be tested')

    args = parser.parse_args()
    test_scenario(args.scenario[0])