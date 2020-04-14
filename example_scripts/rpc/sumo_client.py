from __future__ import print_function
import logging

import grpc

from sumo_interface_pb2 import *
import sumo_interface_pb2_grpc as sumo_grpc
from message_utils import *
from ego_vehicle import EgoVehicle

from sumo_config.default import SumoCommonRoadConfig

from typing import Dict

from commonroad.scenario.scenario import Scenario

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "1.0.0"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Testing"


class SumoClient:

    def __init__(self):
        logging.basicConfig()
        self.channel = grpc.insecure_channel('127.0.0.1:50051')
        self.sumo_sim_stub = sumo_grpc.SumoInterfaceStub(self.channel)

    def __del__(self):
        self.sumo_sim_stub.stop_server(Empty())
        self.channel.close()

    def initialize(self, conf: SumoCommonRoadConfig = None) -> None:
        print("SumoClient server initialize called")
        self.sumo_sim_stub.initialize(Pack(conf))

    def commonroad_scenario_at_time_step(self, time_step:int, add_ego=False, start_0=True) -> Scenario:
        print("SumoClient server commonroad_scenario_at_time_step called")
        args_any = Pack((time_step, add_ego, start_0))
        commonroad_scenario_any = self.sumo_sim_stub.commonroad_scenario_at_time_step(args_any)
        return Unpack(commonroad_scenario_any)

    def simulate_step(self) -> None:
        print("SumoClient server simulate_step called")
        self.sumo_sim_stub.simulate_step(Empty())

    def stop(self) -> None:
        print("SumoClient server stop called")
        self.sumo_sim_stub.stop(Empty())


    def ego_vehicles(self) -> Dict[int, EgoVehicle]:
        print("SumoClient server ego_vehicles called")
        ego_vehicles_any = self.sumo_sim_stub.ego_vehicles(Empty())
        return Unpack(ego_vehicles_any)

    def current_time_step(self) -> int:
        print("SumoClient server current_time_step called")
        time_step_any = self.sumo_sim_stub.current_time_step(Empty())
        return Unpack(time_step_any)