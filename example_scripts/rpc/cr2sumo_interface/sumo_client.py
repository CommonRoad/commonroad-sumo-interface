import time
import pickle
import grpc
import logging
from functools import wraps
from functools import partial
from typing import Dict

from commonroad.scenario.scenario import Scenario

from cr2sumo_interface.ego_vehicle import EgoVehicle
from sumo_config.default import SumoCommonRoadConfig

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "0.3.0"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Testing"


class SumoClient:
    """RPC client between CommonRoad and SUMO."""
    __version__ = __version__
    __rpc_module = 'cr2sumo_interface.sumo_interface'

    logger = logging.getLogger(__rpc_module)
    logger.setLevel(logging.INFO)

    class Decorators:
        @classmethod
        def log_call(cls, level=logging.DEBUG):
            """
            Logging decorator
            :param level: The level of the log
            """

            def decorator(func):
                @wraps(func)
                def logged_call(*args, **kwargs):
                    SumoClient.logger.log(level, func.__qualname__ + " called")
                    return func(*args, *kwargs)

                return logged_call

            return decorator

    def __init__(self, address: str):
        """Init empty object"""
        logging.basicConfig()
        self._address = address
        self.channel = grpc.insecure_channel(self._address)

        # ============================= GRPC REQUESTS ===============================
        # ---------------------------------------------------------------------------
        # ---------------------------- HELPER REQUESTS ------------------------------

        self.request_stop_server = self._create_request_method('stop_server')
        self.request_ping = self._create_request_method('ping')

        # ---------------------------- HELPER REQUESTS ------------------------------
        # ---------------------------------------------------------------------------
        # ---------------------- SIMULATION PROPERTY REQUESTS -----------------------

        self.request_current_time_step = self._create_request_method('current_time_step')
        self.request_ego_vehicles = self._create_request_method('ego_vehicles')

        # ---------------------- SIMULATION PROPERTY REQUESTS -----------------------
        # ---------------------------------------------------------------------------
        # ----------------------- SIMULATION METHOD REQUESTS ------------------------

        self.request_initialize = self._create_request_method('initialize')
        self.request_commonroad_scenario_at_time_step = self._create_request_method('commonroad_scenario_at_time_step')
        self.request_simulate_step = self._create_request_method('simulate_step')
        self.request_stop = self._create_request_method('stop')

        # ----------------------- SIMULATION METHOD REQUESTS ------------------------
        # ---------------------------------------------------------------------------
        # ===========================================================================

    def _create_request_method(self, method_name):
        """
        Creating RPC request by a method name
        The gRPC methods are unary-unary, therefore the call is wrapped so that the request arguments
        and the reply is placed into tuples.
        :param method_name: The name of the method which call is requested by the gRPC server
        """
        empty_message = (None,)

        def pack_tuple_parameters(func, obj_to_bind=None):
            """
            Wrapper function to place the arguments into tuple and get the result from a tuple
            :param func: The function object which need to be wrapped
            :param obj_to_bind: Object to which the function should be bounded
            """

            @wraps(func)
            def func_called_with_arguments(*args):
                if obj_to_bind is not None:
                    func_to_call = partial(func, obj_to_bind)
                else:
                    func_to_call = func

                if len(args) == 0:
                    args = empty_message
                else:
                    args = tuple(args)

                ret_val = func_to_call(args)
                if isinstance(ret_val, tuple) and len(ret_val) == 1 and ret_val[0] is None:
                    ret_val = None
                return ret_val

            return func_called_with_arguments

        def pack(obj: object) -> bytes:
            """
            Packs an object to a message.
            :param obj: The object to be packed
            """
            return pickle.dumps(obj)

        def unpack(msg: bytes) -> object:
            """
            Unpacks a message to object.
            :param msg: The message to be unpacked
            """
            return pickle.loads(msg)

        grpc_request = self.channel.unary_unary("/" + self.__rpc_module + "/" + method_name,
                                                request_serializer=pack,
                                                response_deserializer=unpack)
        return pack_tuple_parameters(grpc_request)

    def __del__(self):
        """ Destruct the object """
        if self.server_is_alive():
            self.stop_server()
        self.channel.close()

    @Decorators.log_call(level=logging.NOTSET)
    def check_connection(self) -> bool:
        """
        Check the connection by pinging many times
        :return: True if the serve has been responded
        """
        connected = False
        max_num_cycles = 5
        cycle = 0
        while not connected and cycle < max_num_cycles:
            try:
                self.ping()
                connected = True
                self.logger.info("Connected to SumoSimulator!")
            except grpc.RpcError as e:
                self.logger.debug("Connection to SumoSimulator not yet established, retrying, message: {}".format(e))
                cycle += 1
                time.sleep(1)
        return connected

    @Decorators.log_call(level=logging.DEBUG)
    def server_is_alive(self) -> bool:
        """Check whether the server is alive"""
        try:
            self.ping()
            return True
        except grpc.RpcError as e:
            self.logger.debug("Server didn't respond, {}".format(e))
            return False

    # ============================= GRPC METHODS ================================
    # ---------------------------------------------------------------------------
    # ---------------------------- HELPER METHODS -------------------------------

    @Decorators.log_call(level=logging.DEBUG)
    def stop_server(self):
        """Stop the server"""
        self.request_stop_server()

    @Decorators.log_call(level=logging.NOTSET)
    def ping(self):
        """Check whether the server is alive"""
        self.request_ping()

    # ---------------------------- HELPER METHODS -------------------------------
    # ---------------------------------------------------------------------------
    # ------------------------- SIMULATION PROPERTIES ---------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def current_time_step(self) -> int:
        """ :return: current time step of interface """
        current_time_step = self.request_current_time_step()
        return current_time_step

    @current_time_step.setter
    @Decorators.log_call(level=logging.DEBUG)
    def current_time_step(self, current_time_step):
        """ Time step should not be set manually. """
        raise (ValueError('Time step should not be set manually'))

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def ego_vehicles(self) -> Dict[int, EgoVehicle]:
        """ :return: the ego vehicles of the current simulation. """
        ego_vehicles = self.request_ego_vehicles()
        return ego_vehicles

    @ego_vehicles.setter
    @Decorators.log_call(level=logging.DEBUG)
    def ego_vehicles(self, ego_vehicles: Dict[int, EgoVehicle]):
        """ The setter of the ego_vehicles is not implemented yet """
        raise (NotImplementedError('The setter of the ego_vehicles is not implemented yet'))

    # ------------------------- SIMULATION PROPERTIES ---------------------------
    # ---------------------------------------------------------------------------
    # --------------------------- SIMULATION METHODS ----------------------------

    @Decorators.log_call(level=logging.DEBUG)
    def initialize(self, conf: SumoCommonRoadConfig = None) -> None:
        """
        Reads scenario files, starts traci simulation, initializes vehicles, conducts pre-simulation.
        :param conf: configuration object. If None, use default configuration.
        """
        self.request_initialize(conf)

    @Decorators.log_call(level=logging.DEBUG)
    def commonroad_scenario_at_time_step(self, time_step: int, add_ego=False, start_0=True) -> Scenario:
        """
        Creates and returns a commonroad scenario at the given time_step. Initial time_step=0 for all obstacles.
        :param time_step: the scenario will be created according this time step.
        :param add_ego: whether to add ego vehicles to the scenario.
        :param start_0: if set to true, initial time step of vehicles is 0, otherwise, the current time step
        """
        commonroad_scenario = self.request_commonroad_scenario_at_time_step(time_step, add_ego, start_0)
        return commonroad_scenario

    @Decorators.log_call(level=logging.DEBUG)
    def simulate_step(self) -> None:
        """ Executes next simulation step (consisting of delta_steps sub-steps with dt_sumo=dt/delta_steps) in SUMO """
        self.request_simulate_step()

    @Decorators.log_call(level=logging.DEBUG)
    def stop(self) -> None:
        """ Exits SUMO Simulation """
        self.request_stop()

    # --------------------------- SIMULATION METHODS ----------------------------
    # ---------------------------------------------------------------------------
    # ===========================================================================
