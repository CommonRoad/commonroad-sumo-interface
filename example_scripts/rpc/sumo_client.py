import pickle
import grpc
from functools import wraps
from functools import partial
from typing import Dict

from ego_vehicle import EgoVehicle
from sumo_config.default import SumoCommonRoadConfig

from commonroad.scenario.scenario import Scenario

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "0.2"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Testing"


def log_call(func):
    """
    Logging decorator
    :param func: The function which call need to be logged
    """
    @wraps(func)
    def logged_call(*args, **kwargs):
        print(func.__qualname__ + " called")
        return func(*args, *kwargs)

    return logged_call


class SumoClient:
    __module__ = 'sumointerface.SumoInterface'
    __version__ = __version__

    def __init__(self, address: str):
        self._address = address
        self.channel = grpc.insecure_channel(self._address)
        self.request_stop_server = self._create_request_method('stop_server')
        self.request_ping = self._create_request_method('ping')

        self.request_current_time_step = self._create_request_method('current_time_step')
        self.request_ego_vehicles = self._create_request_method('ego_vehicles')

        self.request_initialize = self._create_request_method('initialize')
        self.request_commonroad_scenario_at_time_step = self._create_request_method('commonroad_scenario_at_time_step')
        self.request_simulate_step = self._create_request_method('simulate_step')
        self.request_stop = self._create_request_method('stop')

    def _create_request_method(self, method_name):
        empty_message = (None,)

        def pack_tuple_parameters(func, obj_to_bind=None):

            @wraps(func)
            def func_called_with_arguments(*args):

                if obj_to_bind is not None:
                    func_to_call = partial(func, obj_to_bind)
                else:
                    func_to_call = func

                # Add None if size is zero
                if len(args) == 0:
                    args = empty_message
                else:
                    args = tuple(args)

                ret_val = func_to_call(args)
                if isinstance(ret_val, tuple) and len(ret_val) == 1 and ret_val[0] is None:
                    ret_val = None
                return ret_val

            return func_called_with_arguments

        def pack(obj) -> bytes:
            """Packs the specified message into current Any message."""
            return pickle.dumps(obj)

        def unpack(msg: bytes) -> object:
            """Unpacks the current Any message into specified message."""
            return pickle.loads(msg)

        return pack_tuple_parameters(self.channel.unary_unary(
            "/" + self.__module__ + "/" + method_name,
            request_serializer=pack,
            response_deserializer=unpack,
        ))

    def __del__(self):
        if self.server_is_alive():
            self.stop_server()
        self.channel.close()

    @log_call
    def stop_server(self):
        self.request_stop_server()

    def server_is_alive(self) -> bool:
        try:
            self.ping()
            return True
        except grpc.RpcError as e:
            return False

    @log_call
    def ping(self):
        self.request_ping()

    @property
    @log_call
    def current_time_step(self) -> int:
        current_time_step = self.request_current_time_step()
        return current_time_step

    @property
    @log_call
    def ego_vehicles(self) -> Dict[int, EgoVehicle]:
        ego_vehicles = self.request_ego_vehicles()
        return ego_vehicles

    @log_call
    def initialize(self, conf: SumoCommonRoadConfig = None) -> None:
        self.request_initialize(conf)

    @log_call
    def commonroad_scenario_at_time_step(self, time_step: int, add_ego=False, start_0=True) -> Scenario:
        commonroad_scenario = self.request_commonroad_scenario_at_time_step(time_step, add_ego, start_0)
        return commonroad_scenario

    @log_call
    def simulate_step(self) -> None:
        self.request_simulate_step()

    @log_call
    def stop(self) -> None:
        self.request_stop()
