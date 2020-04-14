from concurrent import futures
import logging
import threading

import grpc

from typing import Tuple, Dict

from sumo2cr.interface.sumo_interface_pb2 import *
import sumo2cr.interface.sumo_interface_pb2_grpc as sumo_grpc

from sumo2cr.interface.sumo_simulation import SumoSimulation
from sumo_config.default import SumoCommonRoadConfig

from sumo2cr.interface.message_utils import *

from commonroad.scenario.trajectory import State,Trajectory
from commonroad.planning.planning_problem import PlanningProblemSet, PlanningProblem
from commonroad.scenario.scenario import Scenario, LaneletNetwork
from commonroad.scenario.obstacle import ObstacleType, DynamicObstacle
from commonroad.geometry.shape import Rectangle
from sumo2cr.interface.ego_vehicle import EgoVehicle

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "1.0.0"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Testing"


class SumoServer(sumo_grpc.SumoInterfaceServicer):

    def __init__(self):
        self.sumo_sim = SumoSimulation()

    def initialize(self, request: Any, context) -> Empty:
        print("SumoServer server initialize called")
        conf :SumoCommonRoadConfig = Unpack(request)
        self.sumo_sim.initialize(conf)
        return Empty()

    def commonroad_scenario_at_time_step(self, request: Any, context) -> Any:
        print("SumoServer server commonroad_scenario_at_time_step called")
        args : Tuple = Unpack(request)
        commonroad_scenario : Scenario = self.sumo_sim.commonroad_scenario_at_time_step(args[0], args[1], args[2])
        return Pack(commonroad_scenario)

    def simulate_step(self, request: Empty, context) -> Empty:
        print("SumoServer server simulate_step called")
        self.sumo_sim.simulate_step()
        return Empty()

    def stop(self, request: Empty, context) -> Empty:
        print("SumoServer server stop called")
        self.sumo_sim.stop()
        return Empty()

    def ego_vehicles(self, request: Empty, context) -> Any:
        print("SumoServer server ego_vehicles called")
        ego_vehicles : Dict[int, EgoVehicle] = self.sumo_sim.ego_vehicles
        return Pack(ego_vehicles)

    def current_time_step(self, request: Empty, context) -> Any:
        print("SumoServer server current_time_step called")
        current_time_step : int = self.sumo_sim.current_time_step
        return Pack(current_time_step)

    def stop_server(self, request, context) -> Empty:
        print("SumoServer stop_server called")
        self.stop_event.set()
        return Empty()

    def serve(self):
        self.stop_event = threading.Event()
        server = grpc.server(futures.ThreadPoolExecutor(max_workers=10))
        sumo_grpc.add_SumoInterfaceServicer_to_server(self, server)
        port = '50051'
        server.add_insecure_port('[::]:' + port)
        server.start()
        print("SumoSimulation server started, listening on localhost:" + port)
        self.stop_event.wait()
        server.stop(grace=1)
        return server


if __name__ == '__main__':
    logging.basicConfig()
    sumo_interface = SumoServer()
    sumo_interface.serve()
    print("SumoServer terminated")
