import argparse
from copy import deepcopy
from commonroad.scenario.scenario import Scenario
from cr2sumo_interface.sumo_interface import SumoInterface
from cr2sumo_interface.sumo_client import SumoClient
from sumo_config.default import SumoCommonRoadConfig

__author__ = "Peter Kocsis, Moritz Klischat"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "0.3.0"
__maintainer__ = "Peter Kocsis, Moritz Klischat"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Integration"


def simulate_scenario(scenario_name: str) -> None:
    """
    Simulating a scenario using SUMO.
    This function shows how to use SUMO interactively by changing the state of the ego_vehicle in each iteration.
    :param scenario_name: The name of the scenario to be simualted
    """
    print('Testing {}'.format(scenario_name))
    conf = SumoCommonRoadConfig()
    conf.scenario_name = scenario_name

    sumo_interface = SumoInterface()  # Create Interface to SUMO
    sumo_client: SumoClient = sumo_interface.start_simulator()  # Start a session which gives a client

    # Run the simulation
    sumo_client.initialize(conf)

    for t in range(conf.simulation_steps):
        ego_vehicles = sumo_client.ego_vehicles
        time_step = sumo_client.current_time_step
        commonroad_scenario: Scenario = sumo_client.commonroad_scenario_at_time_step(time_step)

        # plan trajectories for all ego vehicles
        for id, ego_vehicle in ego_vehicles.items():
            current_state = ego_vehicle.current_state
            state = deepcopy(current_state)
            state.time_step = 1
            ego_trajectory = [state]
            ego_vehicle.set_planned_trajectory(ego_trajectory)

        sumo_client.simulate_step()

    sumo_client.stop()
    sumo_interface.stop_simulator()
    print('Testing {} ended'.format(scenario_name))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Testing a defined map by running SUMO simulation')
    parser.add_argument('scenario', metavar='SCENARIO', type=str, nargs=1,
                        help='The name of the scenario to be tested, e.g. a9')

    args = parser.parse_args()
    simulate_scenario(args.scenario[0])
