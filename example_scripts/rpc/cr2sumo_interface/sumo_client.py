import time
import pickle
import grpc
import logging
from functools import wraps
from functools import partial
from typing import Dict, Union, List, Tuple

from commonroad.scenario.scenario import Scenario, LaneletNetwork
from commonroad.planning.planning_problem import PlanningProblemSet
from commonroad.scenario.obstacle import DynamicObstacle
from commonroad.scenario.trajectory import State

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

        self._request_stop_server = self._create_request_method('stop_server')
        self._request_ping = self._create_request_method('ping')

        # ---------------------------- HELPER REQUESTS ------------------------------
        # ---------------------------------------------------------------------------
        # ---------------------- SIMULATION PROPERTY REQUESTS -----------------------

        self._request_current_time_step = self._create_request_method('current_time_step')
        self._request_ego_vehicles = self._create_request_method('ego_vehicles')

        # ---------------------- SIMULATION PROPERTY REQUESTS -----------------------
        # ---------------------------------------------------------------------------
        # ---------------------- SIMULATION VARIABLE REQUESTS -----------------------

        self._request_dt = self._create_request_method('dt')
        self._request_planning_problem_set = self._create_request_method('planning_problem_set')
        self._request_obstacle_states = self._create_request_method('obstacle_states')
        self._request_simulationdomain = self._create_request_method('simulationdomain')
        self._request_vehicledomain = self._create_request_method('vehicledomain')
        self._request_routedomain = self._create_request_method('routedomain')
        self._request_ids_sumo2cr = self._create_request_method('ids_sumo2cr')
        self._request_ids_cr2sumo = self._create_request_method('ids_cr2sumo')
        self._request_obstacle_shapes = self._create_request_method('obstacle_shapes')
        self._request_obstacle_types = self._create_request_method('obstacle_types')
        self._request_scenarios = self._create_request_method('scenarios')
        self._request_conf = self._create_request_method('conf')
        self._request_lateral_position_buffer = self._create_request_method('lateral_position_buffer')

        # ---------------------- SIMULATION VARIABLE REQUESTS -----------------------
        # ---------------------------------------------------------------------------
        # ----------------------- SIMULATION METHOD REQUESTS ------------------------

        self._request_initialize = self._create_request_method('initialize')
        self._request_init_ego_vehicles_from_planning_problem = self._create_request_method('init_ego_vehicles_from_planning_problem')
        self._request_commonroad_scenario_at_time_step = self._create_request_method('commonroad_scenario_at_time_step')
        self._request_commonroad_scenarios_all_time_steps = self._create_request_method('commonroad_scenarios_all_time_steps')
        self._request_simulate_step = self._create_request_method('simulate_step')
        self._request_get_ego_obstacles = self._create_request_method('get_ego_obstacles')
        self._request_stop = self._create_request_method('stop')
        self._request_check_lanelets_future_change = self._create_request_method('check_lanelets_future_change')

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
        self._request_stop_server()

    @Decorators.log_call(level=logging.NOTSET)
    def ping(self):
        """Check whether the server is alive"""
        self._request_ping()

    # ---------------------------- HELPER METHODS -------------------------------
    # ---------------------------------------------------------------------------
    # ------------------------- SIMULATION PROPERTIES ---------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def current_time_step(self) -> int:
        """ :return: current time step of interface """
        return self._request_current_time_step()

    @current_time_step.setter
    @Decorators.log_call(level=logging.DEBUG)
    def current_time_step(self, current_time_step):
        """ Time step should not be set manually. """
        raise (ValueError('Time step should not be set manually'))

    # ---------------------------------------------------------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def ego_vehicles(self) -> Dict[int, EgoVehicle]:
        """ :return: the ego vehicles of the current simulation. """
        return self._request_ego_vehicles()

    @ego_vehicles.setter
    @Decorators.log_call(level=logging.DEBUG)
    def ego_vehicles(self, ego_vehicles: Dict[int, EgoVehicle]):
        """ The setter of the ego_vehicles is not implemented yet """
        raise (ValueError('Cannot add ego_vehicles manually, use init_ego_vehicles_from_planning_problem()'))

    # ------------------------- SIMULATION PROPERTIES ---------------------------
    # ---------------------------------------------------------------------------
    # ---------------------- SIMULATION VARIABLE REQUESTS -----------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def dt(self):
        """ :return: dt of the simulation """
        return self._request_dt()

    @dt.setter
    @Decorators.log_call(level=logging.DEBUG)
    def dt(self, dt):
        """ The setter of the dt is not implemented yet """
        raise NotImplementedError('Member variable setter is not supported yet')

    # ---------------------------------------------------------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def planning_problem_set(self):
        """ :return: planning_problem_set of the simulation """
        return self._request_planning_problem_set()

    @planning_problem_set.setter
    @Decorators.log_call(level=logging.DEBUG)
    def planning_problem_set(self, planning_problem_set):
        """ The setter of the planning_problem_set is not implemented yet """
        raise NotImplementedError('Member variable setter is not supported yet')

    # ---------------------------------------------------------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def obstacle_states(self):
        """ :return: obstacle_states of the simulation """
        return self._request_obstacle_states()

    @obstacle_states.setter
    @Decorators.log_call(level=logging.DEBUG)
    def obstacle_states(self, obstacle_states):
        """ The setter of the obstacle_states is not implemented yet """
        raise NotImplementedError('Member variable setter is not supported yet')

    # ---------------------------------------------------------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def simulationdomain(self):
        """ :return: simulationdomain of the simulation """
        return self._request_simulationdomain()

    @simulationdomain.setter
    @Decorators.log_call(level=logging.DEBUG)
    def simulationdomain(self, simulationdomain):
        """ The setter of the simulationdomain is not implemented yet """
        raise NotImplementedError('Member variable setter is not supported yet')

    # ---------------------------------------------------------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def vehicledomain(self):
        """ :return: vehicledomain of the simulation """
        return self._request_vehicledomain()

    @vehicledomain.setter
    @Decorators.log_call(level=logging.DEBUG)
    def vehicledomain(self, vehicledomain):
        """ The setter of the vehicledomain is not implemented yet """
        raise NotImplementedError('Member variable setter is not supported yet')

    # ---------------------------------------------------------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def routedomain(self):
        """ :return: routedomain of the simulation """
        return self._request_routedomain()

    @routedomain.setter
    @Decorators.log_call(level=logging.DEBUG)
    def routedomain(self, routedomain):
        """ The setter of the routedomain is not implemented yet """
        raise NotImplementedError('Member variable setter is not supported yet')

    # ---------------------------------------------------------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def ids_sumo2cr(self):
        """ :return: ids_sumo2cr of the simulation """
        return self._request_ids_sumo2cr()

    @ids_sumo2cr.setter
    @Decorators.log_call(level=logging.DEBUG)
    def ids_sumo2cr(self, ids_sumo2cr):
        """ The setter of the ids_sumo2cr is not implemented yet """
        raise NotImplementedError('Member variable setter is not supported yet')

    # ---------------------------------------------------------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def ids_cr2sumo(self):
        """ :return: ids_cr2sumo of the simulation """
        return self._request_ids_cr2sumo()

    @ids_cr2sumo.setter
    @Decorators.log_call(level=logging.DEBUG)
    def ids_cr2sumo(self, ids_cr2sumo):
        """ The setter of the ids_cr2sumo is not implemented yet """
        raise NotImplementedError('Member variable setter is not supported yet')

    # ---------------------------------------------------------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def obstacle_shapes(self):
        """ :return: obstacle_shapes of the simulation """
        return self._request_obstacle_shapes()

    @obstacle_shapes.setter
    @Decorators.log_call(level=logging.DEBUG)
    def obstacle_shapes(self, obstacle_shapes):
        """ The setter of the obstacle_shapes is not implemented yet """
        raise NotImplementedError('Member variable setter is not supported yet')

    # ---------------------------------------------------------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def obstacle_types(self):
        """ :return: obstacle_types of the simulation """
        return self._request_obstacle_types()

    @obstacle_types.setter
    @Decorators.log_call(level=logging.DEBUG)
    def obstacle_types(self, obstacle_types):
        """ The setter of the obstacle_types is not implemented yet """
        raise NotImplementedError('Member variable setter is not supported yet')

    # ---------------------------------------------------------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def scenarios(self):
        """ :return: scenarios of the simulation """
        return self._request_scenarios()

    @scenarios.setter
    @Decorators.log_call(level=logging.DEBUG)
    def scenarios(self, scenarios):
        """ The setter of the scenarios is not implemented yet """
        raise NotImplementedError('Member variable setter is not supported yet')

    # ---------------------------------------------------------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def conf(self):
        """ :return: scenarios of the simulation """
        return self._request_conf()

    @conf.setter
    @Decorators.log_call(level=logging.DEBUG)
    def conf(self, conf):
        """ The setter of the conf is not implemented yet """
        raise NotImplementedError('Member variable setter is not supported yet')

    # ---------------------------------------------------------------------------

    @property
    @Decorators.log_call(level=logging.DEBUG)
    def lateral_position_buffer(self):
        """ :return: scenarios of the simulation """
        return self._request_lateral_position_buffer()

    @lateral_position_buffer.setter
    @Decorators.log_call(level=logging.DEBUG)
    def lateral_position_buffer(self, lateral_position_buffer):
        """ The setter of the lateral_position_buffer is not implemented yet """
        raise NotImplementedError('Member variable setter is not supported yet')

    # ---------------------- SIMULATION VARIABLE REQUESTS -----------------------
    # ---------------------------------------------------------------------------
    # --------------------------- SIMULATION METHODS ----------------------------

    @Decorators.log_call(level=logging.DEBUG)
    def initialize(self, conf: SumoCommonRoadConfig = None) -> None:
        """
        Reads scenario files, starts traci simulation, initializes vehicles, conducts pre-simulation.
        :param conf: configuration object. If None, use default configuration.
        """
        self._request_initialize(conf)

    @Decorators.log_call(level=logging.DEBUG)
    def init_ego_vehicles_from_planning_problem(self, planning_problem_set: PlanningProblemSet) -> None:
        """
        Initializes the ego vehicles according to planning problem set.

        :param planning_problem_set: The planning problem set which defines the ego vehicles.
        """
        self._request_init_ego_vehicles_from_planning_problem(planning_problem_set)

    @Decorators.log_call(level=logging.DEBUG)
    def print_lanelet_net(self, with_lane_id=True, with_succ_pred=False, with_adj=False, with_speed=False):
        """
        Plots commonroad road network without vehicles or obstacles.

        :param with_lane_id: if set to true, the lane id will also be printed.
        :param with_succ_pred: if set to true, the successor and predecessor lanelets will be printed.
        :param with_adj: if set to true, adjacant lanelets will be printed.
        :param with_speed: if set to true, the speed limit will be printed.
        """
        raise NotImplementedError("Plot from Docker is not implemented yet")

    @Decorators.log_call(level=logging.DEBUG)
    def commonroad_scenario_at_time_step(self, time_step: int, add_ego=False, start_0=True) -> Scenario:
        """
        Creates and returns a commonroad scenario at the given time_step. Initial time_step=0 for all obstacles.
        :param time_step: the scenario will be created according this time step.
        :param add_ego: whether to add ego vehicles to the scenario.
        :param start_0: if set to true, initial time step of vehicles is 0, otherwise, the current time step
        """
        return self._request_commonroad_scenario_at_time_step(time_step, add_ego, start_0)

    @Decorators.log_call(level=logging.DEBUG)
    def commonroad_scenarios_all_time_steps(self, lanelet_network: LaneletNetwork = None) -> Scenario:
        """
        Creates and returns a commonroad scenario with all the dynamic obstacles.
        :param lanelet_network:
        :return: list of cr scenarios, list of cr scenarios with ego, list of planning problem sets)
        """
        return self._request_commonroad_scenarios_all_time_steps(lanelet_network)

    @Decorators.log_call(level=logging.DEBUG)
    def simulate_step(self) -> None:
        """ Executes next simulation step (consisting of delta_steps sub-steps with dt_sumo=dt/delta_steps) in SUMO """
        self._request_simulate_step()

    @Decorators.log_call(level=logging.DEBUG)
    def get_ego_obstacles(self, time_step: Union[int, None] = None) -> List[DynamicObstacle]:
        """
        Get list of ego vehicles converted to Dynamic obstacles
        :param time_step: initial time step, if None, get complete driven trajectory
        :return:
        """
        return self._request_get_ego_obstacles(time_step)

    @Decorators.log_call(level=logging.DEBUG)
    def stop(self) -> None:
        """ Exits SUMO Simulation """
        self._request_stop()

    @Decorators.log_call(level=logging.DEBUG)
    def check_lanelets_future_change(self, current_state:State, planned_traj:List[State]) -> Tuple[str, int]:
        """
        Checks the lanelet changes of the ego vehicle in the future time_window.

        :param lanelet_network: object of the lanelet network
        :param time_window: the time of the window to check the lanelet change
        :param traj_index: index of the planner output corresponding to the current time step

        :return: lc_status, lc_duration: lc_status is the status of the lanelet change in the next time_window; lc_duration is the unit of time steps (using sumo dt)

        """
        return self._request_check_lanelets_future_change(current_state, planned_traj)

    # --------------------------- SIMULATION METHODS ----------------------------
    # ---------------------------------------------------------------------------
    # ===========================================================================
