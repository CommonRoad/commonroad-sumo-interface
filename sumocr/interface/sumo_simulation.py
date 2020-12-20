import sys
from functools import lru_cache
from typing import Dict, Union, Type
from collections import defaultdict
import logging
import math
import numpy as np
import copy

import sumocr
from commonroad.planning.planning_problem import PlanningProblemSet
from commonroad.prediction.prediction import TrajectoryPrediction
from commonroad.scenario.trajectory import State, Trajectory
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.obstacle import DynamicObstacle
from commonroad.geometry.shape import Rectangle

from sumocr.interface.ego_vehicle import EgoVehicle
from sumocr.maps.scenario_wrapper import AbstractScenarioWrapper
from sumocr.interface.util import *
from sumocr.sumo_config import DefaultConfig, EGO_ID_START, ID_DICT, TYPE_MAPPING
from sumocr.sumo_config.pathConfig import SUMO_BINARY, SUMO_GUI_BINARY

try:
    import traci
except ModuleNotFoundError as exp:
    warnings.warn("Traci not found, you will be unable to use SUMO directly!")

__author__ = "Moritz Klischat, Mostafa Eissa"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "1.0.0"
__maintainer__ = "Moritz Klischat"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Released"


class SumoSimulation:
    """
    Class for interfacing between the SUMO simulation and CommonRoad.
    """

    def __init__(self):
        """Init empty object"""
        self.dt = None
        self.dt_sumo = None
        self.delta_steps = None
        self.planning_problem_set = None
        # {time_step: {obstacle_id: state}}
        self.obstacle_states: Dict[int,
                                   Dict[int,
                                        State]] = defaultdict(lambda: dict())
        self.simulationdomain = traci._simulation.SimulationDomain()
        self.vehicledomain = traci._vehicle.VehicleDomain()
        self.persondomain = traci._person.PersonDomain()
        self.routedomain = traci._route.RouteDomain()
        self._current_time_step = 0
        self.ids_sumo2cr, self.ids_cr2sumo = initialize_id_dicts(ID_DICT)
        self.obstacle_shapes: Dict[int, Rectangle] = {}
        self.obstacle_types: Dict[int, str] = {}
        self.cached_position = {
        }  # caches position for orientation computation
        self.scenarios: AbstractScenarioWrapper = None
        self.ego_vehicles: Dict[int, EgoVehicle] = dict()
        self.conf = DefaultConfig()
        self._silent = False
        # enables dummy synchronization of ego vehicles without planner for testing
        self.dummy_ego_simulation = False
        # ego sync parameters
        self._lc_duration_max = 10
        self._lc_counter = 0  # Count how many steps are counter for the lane change
        self._lc_inaction = 0  # Flag indicates that SUMO is performing a lane change for the ego
        self.lateral_position_buffer = dict(
        )  # stores lateral position [ego_vehicle_id,float]
        self.logger: logging.Logger = None
        self.initialized = False

    def initialize(self, conf: DefaultConfig,
                   scenario_wrapper: AbstractScenarioWrapper) -> None:
        """
        Reads scenario files, starts traci simulation, initializes vehicles, conducts pre-simulation.

        :param conf: configuration object. If None, use default configuration.
        :param scenario_wrapper: handles all files required for simulation. If None it is initialized with files
        folder conf.scenarios_path + conf.scenario_name
        :param start_logging: if logging was initialized before, set False
        """
        if conf is not None:
            self.conf = conf

        self.logger = self._init_logging()

        # assert isinstance(scenario_wrapper, AbstractScenarioWrapper), \
        #     f'scenario_wrapper expected type AbstractScenarioWrapper or None, but got type {type(scenario_wrapper)}'
        self.scenarios = scenario_wrapper

        self.dt = self.conf.dt
        self.dt_sumo = self.conf.dt / self.conf.delta_steps
        self.delta_steps = self.conf.delta_steps

        if self.conf.with_sumo_gui:
            self.logger.warning(
                'Continuous lane change currently not implemented for sumo-gui.'
            )
            cmd = [
                SUMO_GUI_BINARY, "-c", self.scenarios.sumo_cfg_file,
                "--step-length",
                str(self.dt_sumo), "--ignore-route-errors",
                "--lateral-resolution",
                str(self.conf.lateral_resolution)
            ]
        else:
            cmd = [
                SUMO_BINARY, "-c", self.scenarios.sumo_cfg_file,
                "--step-length",
                str(self.dt_sumo), "--ignore-route-errors",
                "--lateral-resolution",
                str(self.conf.lateral_resolution),
                "--collision.check-junctions"
            ]

        if self.conf.lateral_resolution > 0.0:
            cmd.extend(['--lanechange.duration', '0'])

        if self.conf.random_seed is not None:
            np.random.seed(self.conf.random_seed)
            cmd.extend(['--seed', str(self.conf.random_seed)])

        traci.start(cmd, label=self.conf.scenario_name)
        # simulate until ego_time_start
        self.__presimulation_silent(self.conf.presimulation_steps)

        self.initialized = True

        # initializes vehicle positions (and ego vehicles, if defined in .rou file)
        if self.planning_problem_set is not None:
            if len(self.ego_vehicles) > 0:
                self.logger.warning(
                    '<SumoSimulation/init_ego_vehicles> Ego vehicles are defined through .rou'
                    'file and planning problem. Is that intended?')
            self.init_ego_vehicles_from_planning_problem(
                self.planning_problem_set)
        else:
            self.dummy_ego_simulation = True

    def _init_logging(self):
        # Create a custom logger
        logger = logging.getLogger(self.__class__.__name__)
        logger.setLevel(level=getattr(logging, self.conf.logging_level))
        if not logger.hasHandlers():
            # Create handlers
            c_handler = logging.StreamHandler()

            # Create formatters and add it to handlers
            c_format = logging.Formatter('<%(name)s.%(funcName)s> %(message)s')
            c_handler.setFormatter(c_format)

            # Add handlers to the logger
            logger.addHandler(c_handler)

        return logger

    # only for cr_scenario automatic generation tool
    def _initialize_new(self,
                        conf: Type[DefaultConfig] = None,
                        sumo_scenario_folder: str = None) -> None:
        # only for cr_scenario automatic generation tool
        """
        Read scenario files, start traci simulation, initialize vehicles, conduct pre-simulation.
        :param conf: scenario configuraion
        :param sumo_scenario_folder: scenario_directory of sumo intermediate files
        """
        if conf is not None:
            self.conf = conf
        self.scenarios = AbstractScenarioWrapper.init_from_scenario(
            conf, self.conf.scenario_name)

        self.dt = self.conf.dt
        self.dt_sumo = self.conf.dt / self.conf.delta_steps
        self.delta_steps = self.conf.delta_steps

        if self.conf.with_sumo_gui:
            warnings.warn('Continuous lane change currently not implemented')
            traci.start([
                SUMO_GUI_BINARY, "-c", self.scenarios.sumo_cfg_file,
                "--step-length",
                str(self.dt_sumo), "--ignore-route-errors",
                "--lateral-resolution", self.conf.lateral_resolution
            ])
        else:
            traci.start([
                SUMO_BINARY, "-c", self.scenarios.sumo_cfg_file,
                "--step-length",
                str(self.dt_sumo), "--ignore-route-errors",
                "--lateral-resolution", self.conf.lateral_resolution
            ])

        # simulate until ego_time_start
        self.__presimulation_silent(self.conf.presimulation_steps)

        # initializes vehicle positions (and ego vehicles, if defined in .rou file)
        # TODO: when planning problem is known, init ego_vehicles also from there
        if self.planning_problem_set is not None:
            if len(self.ego_vehicles) > 0:
                warnings.warn(
                    '<SumoSimulation/init_ego_vehicles> Ego vehicles are defined through .rou file and planning problem. Is that intended?'
                )
            self.init_ego_vehicles_from_planning_problem(
                self.planning_problem_set)

    def init_ego_vehicles_from_planning_problem(
            self, planning_problem_set: PlanningProblemSet) -> None:
        """
        Initializes the ego vehicles according to planning problem set.

        :param planning_problem_set: The planning problem set which defines the ego vehicles.
        """
        assert self.initialized, 'Initialize the SumoSimulation first!'

        self.dummy_ego_simulation = False

        # retrieve arbitrary route id for initialization (will not be used by interface)
        generic_route_id = self.routedomain.getIDList()[0]

        width = self.conf.ego_veh_width
        length = self.conf.ego_veh_length

        # create ego vehicles if planning problem is given
        if planning_problem_set is not None:
            for planning_problem in planning_problem_set.planning_problem_dict.values(
            ):
                sumo_id = EGO_ID_START + self._create_sumo_id()
                cr_id = self._create_cr_id(type='egoVehicle', sumo_id=sumo_id)
                self.vehicledomain.add(sumo_id, generic_route_id, typeID="DEFAULT_VEHTYPE",
                                       depart=None,
                                       departLane='first', departPos="base",
                                       departSpeed=planning_problem.initial_state.velocity,
                                       arrivalLane="current", arrivalPos="max",
                                       arrivalSpeed="current",
                                       fromTaz="", toTaz="", line="", personCapacity=0,
                                       personNumber=0)
                sumo_angle = 90.0 - math.degrees(planning_problem.initial_state.orientation)

                self.vehicledomain.moveToXY(vehID=sumo_id, edgeID='dummy', lane=-1,
                                            x=planning_problem.initial_state.position[0],
                                            y=planning_problem.initial_state.position[1],
                                            angle=sumo_angle, keepRoute=2)
                self.__presimulation_silent(1)

                self.ids_sumo2cr[
                    EGO_ID_START][sumo_id] = cr_id
                self.ids_sumo2cr['vehicle'][sumo_id] = cr_id
                self.ids_cr2sumo[
                    EGO_ID_START][cr_id] = sumo_id
                self.ids_cr2sumo['vehicle'][cr_id] = sumo_id
                self._add_ego_vehicle(
                    EgoVehicle(cr_id, planning_problem.initial_state,
                               self.conf.delta_steps, width, length,
                               planning_problem))

    def _add_ego_vehicle(self, ego_vehicle: EgoVehicle):
        """
        Adds a ego vehicle to the current ego vehicle set.

        :param ego_vehicle: the ego vehicle to be added.
        """
        if ego_vehicle.id in self._ego_vehicles:
            self.logger.error(
                f'Ego vehicle with id {ego_vehicle.id} already exists!',
                exc_info=True)

        self._ego_vehicles[ego_vehicle.id] = ego_vehicle

    @property
    def ego_vehicles(self) -> Dict[int, EgoVehicle]:
        """
        Returns the ego vehicles of the current simulation.

        """
        return self._ego_vehicles

    @ego_vehicles.setter
    def ego_vehicles(self, ego_vehicles: Dict[int, EgoVehicle]):
        """
        Sets the ego vehicles of the current simulation.

        :param ego_vehicles: ego vehicles used to set up the current simulation.
        """
        self._ego_vehicles = ego_vehicles

    @property
    def current_time_step(self) -> int:
        """
        :return: current time step of interface
        """
        return self._current_time_step

    @current_time_step.setter
    def current_time_step(self, current_time_step):
        """
        Time step should not be set manually.
        """
        raise (ValueError('Time step should not be set manually'))

    def print_lanelet_net(self,
                          with_lane_id=True,
                          with_succ_pred=False,
                          with_adj=False,
                          with_speed=False):
        """
        Plots commonroad road network without vehicles or obstacles.

        :param with_lane_id: if set to true, the lane id will also be printed.
        :param with_succ_pred: if set to true, the successor and predecessor lanelets will be printed.
        :param with_adj: if set to true, adjacant lanelets will be printed.
        :param with_speed: if set to true, the speed limit will be printed.
        """
        self.scenarios.print_lanelet_net(with_lane_id=with_lane_id,
                                         with_succ_pred=with_succ_pred,
                                         with_adj=with_adj,
                                         with_speed=with_speed)

    def commonroad_scenario_at_time_step(self,
                                         time_step: int,
                                         add_ego=False,
                                         start_0=True) -> Scenario:
        """
        Creates and returns a commonroad scenario at the given time_step. Initial time_step=0 for all obstacles.

        :param time_step: the scenario will be created according this time step.
        :param add_ego: whether to add ego vehicles to the scenario.
        :param start_0: if set to true, initial time step of vehicles is 0, otherwise, the current time step


        """
        self.cr_scenario = Scenario(self.dt, self.conf.scenario_name)
        self.cr_scenario.lanelet_network = self.scenarios.lanelet_network
        self.cr_scenario.add_objects(
            self._get_cr_obstacles(time_step, add_ego=add_ego,
                                   start_0=start_0))
        return self.cr_scenario

    def commonroad_scenarios_all_time_steps(self) -> Scenario:
        """
        Creates and returns a commonroad scenario with all the dynamic obstacles.
        :param lanelet_network:
        :return: list of cr scenarios, list of cr scenarios with ego, list of planning problem sets)
        """
        self.cr_scenario = Scenario(self.dt, self.conf.scenario_name)
        self.cr_scenario.lanelet_network = self.scenarios.lanelet_network

        self.cr_scenario.add_objects(self._get_all_cr_obstacles())
        return self.cr_scenario

    def simulate_step(self) -> None:
        """
        Executes next simulation step (consisting of delta_steps sub-steps with dt_sumo=dt/delta_steps) in SUMO

        """

        # simulate sumo scenario for delta_steps time steps
        for i in range(self.delta_steps):
            # send ego vehicles to SUMO
            if not self.dummy_ego_simulation and len(self.ego_vehicles) > 0:
                self._send_ego_vehicles(self.ego_vehicles, i)

            # execute SUMO simulation step
            traci.simulationStep()
            for ego_veh in list(self.ego_vehicles.values()):
                ego_veh._current_time_step += 1

        # get updated obstacles from sumo
        self._current_time_step += 1
        self._fetch_sumo_vehicles()
        self._fetch_sumo_pedestrians()

    def __presimulation_silent(self, presimulation_steps: int):
        """
        Simulate SUMO without synchronization of interface. Used before starting interface simulation.

        :param presimulation_steps: the steps of simulation which are executed before checking the existence of ego vehicles and configured simulation step.

        """
        assert self.current_time_step == 0
        assert presimulation_steps >= 0, \
            'ego_time_start={} must be >0'.format(self.conf.presimulation_steps)

        if presimulation_steps == 0:
            return

        self._silent = True
        for i in range(presimulation_steps * self.delta_steps):
            traci.simulationStep()

        self._fetch_sumo_vehicles()
        self._fetch_sumo_pedestrians()
        self._silent = False

# <<<<<<< HEAD
#         # when ego vehicles has not entered simulation: continue simulation
#         j = 0
#         while len(
#                 self.ego_vehicles
#         ) == 0 and j <= self.conf.simulation_steps * self.conf.delta_steps:
#             j += 1
#             traci.simulationStep()
#
#             self._fetch_sumo_vehicles()
#             self._fetch_sumo_pedestrians()
#
#         if len(self.ego_vehicles) == 0:
#             self.logger.warning('No ego vehicles entered simulation.')
#         elif j > 1:
#             self.logger.warning(
#                 f'Simulated {(j - 1) / self.conf.delta_steps} more steps until ego vehicle entered simulation.'
#             )
#
# =======
# >>>>>>> develop

    def _fetch_sumo_vehicles(self):
        """
        Gets and stores all vehicle states from SUMO. Initializes ego vehicles when they enter simulation.

        """
        step = self.current_time_step
        vehicle_ids = self.vehicledomain.getIDList()

        if vehicle_ids:
            for veh_id in vehicle_ids:
                state = self._get_current_state_from_sumo(
                    self.vehicledomain, str(veh_id), SUMO_VEHICLE_PREFIX)
                if veh_id not in self.ids_sumo2cr[SUMO_VEHICLE_PREFIX]:
                    # initializes new vehicle
                    if veh_id.startswith(EGO_ID_START) and not self._silent:
                        # new ego vehicle
                        cr_id = self._create_cr_id(EGO_ID_START, veh_id)
                        if self.dummy_ego_simulation:
                            state.time_step = step - 1
                        else:
                            state.time_step = step
                        self._add_ego_vehicle(
                            EgoVehicle(cr_id, state, self.conf.delta_steps,
                                       self.conf.ego_veh_width,
                                       self.conf.ego_veh_length))
                    elif not self._silent:
                        # new obstacle vehicle
                        cr_id = self._create_cr_id('obstacleVehicle', veh_id,
                                                   SUMO_VEHICLE_PREFIX)
                        # read vehicle classes in sumo
                        vehicle_class = self.vehicledomain.getVehicleClass(
                            str(veh_id))
                        self.obstacle_types[cr_id] = vehicle_class
                        # sample dimensions from bounds
                        vehicle_length_max = self.conf.veh_params['length'][
                            vehicle_class]
                        vehicle_width_max = self.conf.veh_params['width'][
                            vehicle_class]
                        rand_l = vehicle_length_max - self.conf.vehicle_length_interval + \
                                 np.random.randn(
                                     1)[0] * 0.5
                        rand_l = min(vehicle_length_max, rand_l)
                        rand_l = max(
                            vehicle_length_max -
                            2 * self.conf.vehicle_length_interval, rand_l)
                        rand_w = vehicle_width_max - self.conf.vehicle_width_interval + \
                                 np.random.randn(
                                     1)[0] * 0.1
                        rand_w = min(vehicle_width_max, rand_w)
                        rand_w = max(
                            vehicle_width_max -
                            2 * self.conf.vehicle_width_interval, rand_w)

                        if cr_id == 39:
                            vehicle_ids = self.vehicledomain.getIDList()
                            person_ids = self.persondomain.getIDList()
                            pos = self.vehicledomain.getPosition(str(veh_id))
                            print('error', vehicle_class)

                        # set the sampled dimensions via traci
                        self.vehicledomain.setLength(str(veh_id), rand_l)
                        self.vehicledomain.setWidth(str(veh_id), rand_w)

                        self.obstacle_shapes[cr_id] = Rectangle(rand_l, rand_w)
                        self.obstacle_states[step][self.ids_sumo2cr[
                            'obstacleVehicle'][veh_id]] = state
                elif veh_id in self.ids_sumo2cr['obstacleVehicle']:
                    # get obstacle vehicle state
                    self.obstacle_states[step][
                        self.ids_sumo2cr['obstacleVehicle'][veh_id]] = state
                elif not self._silent and not veh_id in self.ids_sumo2cr[
                    'egoVehicle']:
                    raise NotImplemented
                """For testing with dummy_ego_simulation"""
                if not self._silent and self.dummy_ego_simulation and veh_id in self.ids_sumo2cr[
                    'egoVehicle']:
                    ego_veh = self.ego_vehicles[self.ids_sumo2cr['egoVehicle']
                    [veh_id]]
                    ori = state.orientation
                    state_list = []
                    for t in range(0, self.conf.delta_steps):
                        state_tmp = copy.deepcopy(state)
                        state_tmp.position = state.position + (
                                t + 1) * state.velocity * self.dt * np.array(
                            [np.cos(ori), np.sin(ori)])
                        state_tmp.time_step = t + 1
                        state_list.append(state_tmp)

                    ego_veh.set_planned_trajectory(state_list)

    def _fetch_sumo_pedestrians(self):
        """
        Gets and stores all vehicle states from SUMO. Initializes ego vehicles when they enter simulation.

        """
        step = self.current_time_step
        person_ids = self.persondomain.getIDList()

        if not person_ids:
            return

        for ped_id in person_ids:
            state = self._get_current_state_from_sumo(self.persondomain,
                                                      str(ped_id),
                                                      SUMO_PEDESTRIAN_PREFIX)
            if ped_id not in self.ids_sumo2cr[SUMO_PEDESTRIAN_PREFIX]:
                # initializes new vehicle
                # new obstacle vehicle
                cr_id = self._create_cr_id('obstaclePedestrian', ped_id,
                                           SUMO_PEDESTRIAN_PREFIX)
                # read vehicle classes in sumo
                vehicle_class = 'pedestrian'

                self.obstacle_types[cr_id] = vehicle_class
                width = vehicle_width_max = self.conf.veh_params['width'][
                    vehicle_class]
                length = vehicle_width_max = self.conf.veh_params['length'][
                    vehicle_class]
                self.persondomain.setWidth(str(ped_id), width)
                self.persondomain.setLength(str(ped_id), length)

                self.obstacle_shapes[cr_id] = Rectangle(width, length)
                self.obstacle_states[step][
                    self.ids_sumo2cr['obstaclePedestrian'][ped_id]] = state
            elif ped_id in self.ids_sumo2cr['obstaclePedestrian']:
                # get obstacle vehicle state
                self.obstacle_states[step][
                    self.ids_sumo2cr['obstaclePedestrian'][ped_id]] = state

    def _get_current_state_from_sumo(self, domain, veh_id: str,
                                     sumo_prefix: str) -> State:
        """
        Gets the current state from sumo.

        :param veh_id: the id of the vehicle, whose state will be returned from SUMO.

        :return: the state of the given vehicle
        """
        veh_id = str(veh_id)
        unique_id = sumo_prefix + veh_id
        position = np.array(domain.getPosition(veh_id))
        velocity = domain.getSpeed(veh_id)

        cr_id = sumo2cr(veh_id, self.ids_sumo2cr)
        if cr_id and cr_id in self.obstacle_shapes:
            length = self.obstacle_shapes[cr_id].length
        else:
            length = domain.getLength(veh_id)

        if self.conf.compute_orientation and self.current_time_step > 1 and velocity > 0.5\
                and unique_id in self.cached_position:
            delta_pos = position - self.cached_position[unique_id]
            orientation = math.atan2(delta_pos[1], delta_pos[0])
        else:
            orientation = math.radians(-domain.getAngle(veh_id) + 90)

        self.cached_position[unique_id] = position
        len_half = 0.5 * length
        position[0] = position[0] - len_half * math.cos(orientation)
        position[1] = position[1] - len_half * math.sin(orientation)

        try:
            acceleration = domain.getAcceleration(veh_id)
        except AttributeError:
            acceleration = 0

        state = State(position=position,
                      orientation=orientation,
                      velocity=velocity,
                      acceleration=acceleration,
                      time_step=0)
        return state

    def _get_cr_obstacles(self,
                          time_step: int,
                          add_ego: bool = False,
                          start_0: bool = False) -> List[DynamicObstacle]:
        """
        Gets current state of all vehicles in commonroad format from recorded simulation.

        :param time_step: time step of scenario
        :param add_ego: if True, add ego vehicles as well
        :param start_0: if True, initial time step of vehicles is 0, otherwise, the current time step

        """
        vehicle_dict: Dict[int, State] = self.obstacle_states[time_step]
        obstacles = []
        for veh_id, state in vehicle_dict.items():
            if start_0:
                state.time_step = 0
            else:
                state.time_step = time_step

            center_lanelets = None
            shape_lanelets = None
            if self.conf.add_lanelets_to_dyn_obstacles:
                center_lanelets = self.cr_scenario.lanelet_network.find_lanelet_by_position(
                    [state.position])
                center_lanelets = set(center_lanelets[0]) if len(center_lanelets) > 0 else None
                shape_lanelets = self.cr_scenario.lanelet_network.find_lanelet_by_position(
                    [state.position + point for point in self.obstacle_shapes[veh_id].vertices])
                shape_lanelets = set(l_id for sublist in shape_lanelets for l_id in sublist)

            obstacle_type = TYPE_MAPPING[self.obstacle_types[veh_id]]
            dynamic_obstacle = DynamicObstacle(
                obstacle_id=veh_id,
                obstacle_type=obstacle_type,
                initial_state=state,
                obstacle_shape=self.obstacle_shapes[veh_id],
                initial_center_lanelet_ids=center_lanelets,
                initial_shape_lanelet_ids=shape_lanelets)
            obstacles.append(dynamic_obstacle)

        if add_ego:
            obstacles.extend(self.get_ego_obstacles(time_step))

        return obstacles

    def _get_all_cr_obstacles(self) -> List[DynamicObstacle]:
        """
        For all recorded time steps, get states of all obstacles and convert them into commonroad dynamic obstacles.
        :return: list of dynamic obstacles
        """
        # transform self.obstacle_states:Dict[time_step:[veh_id:State]] to veh_state:Dict[veh_id:[time_step:State]]
        veh_state = {}
        for time_step, veh_dicts in self.obstacle_states.items():
            for veh_id, state in veh_dicts.items():
                veh_state[veh_id] = {}

        for time_step, veh_dicts in self.obstacle_states.items():
            for veh_id, state in veh_dicts.items():
                state.time_step = time_step
                veh_state[veh_id][time_step] = state

        # get all vehicles' ids for id conflict check between lanelet_id and veh_id
        self.veh_ids: List = [*veh_state]

        # create cr obstacles
        obstacles = []
        for veh_id, time_dict in veh_state.items():
            state_list = list(time_dict.values())
            # coordinate transformation for all positions from sumo format to commonroad format
            obstacle_shape = self.obstacle_shapes[veh_id]
            obstacle_type = TYPE_MAPPING[self.obstacle_types[veh_id]]
            initial_state = state_list[0]

            assert self.conf.video_start != self.conf.video_end, \
                "Simulation start time and end time are the same. Please set simulation interval."

            if len(state_list) > 4:
                obstacle_trajectory = Trajectory(state_list[0].time_step,
                                                 state_list[0:])
                obstacle_prediction = TrajectoryPrediction(
                    obstacle_trajectory, obstacle_shape)

                center_lanelets = None
                shape_lanelets = None
                if self.conf.add_lanelets_to_dyn_obstacles:
                    center_lanelets = self.cr_scenario.lanelet_network.find_lanelet_by_position(
                        [initial_state.position])
                    center_lanelets = set(center_lanelets[0]) if len(center_lanelets) > 0 else None
                    shape_lanelets = self.cr_scenario.lanelet_network.find_lanelet_by_position(
                        [initial_state.position + point for point in
                         self.obstacle_shapes[veh_id].vertices])
                    shape_lanelets = set(l_id for sublist in shape_lanelets for l_id in sublist)
                dynamic_obstacle = DynamicObstacle(
                    obstacle_id=veh_id,
                    obstacle_type=obstacle_type,
                    initial_state=initial_state,
                    obstacle_shape=obstacle_shape,
                    prediction=obstacle_prediction,
                    initial_center_lanelet_ids=center_lanelets,
                    initial_shape_lanelet_ids=shape_lanelets)  # add a trajectory element
                obstacles.append(dynamic_obstacle)
            else:
                self.logger.debug(
                    f'Vehicle {veh_id} has been simulated less than 5 time steps. Not converted to cr obstacle.'
                )
        return obstacles

    @lru_cache()
    def _get_ids_of_map(self) -> Set[int]:
        """
        Get a list of ids of all the lanelets from the cr map which is converted from a osm map.
        :return: list of lanelets' ids
        """
        ids = set()
        for lanelet in self.scenarios.lanelet_network.lanelets:
            ids.add(lanelet.lanelet_id)
        for ts in self.scenarios.lanelet_network.traffic_signs:
            ids.add(ts.traffic_sign_id)
        for ts in self.scenarios.lanelet_network.traffic_lights:
            ids.add(ts.traffic_light_id)
        for ts in self.scenarios.lanelet_network.intersections:
            ids.add(ts.intersection_id)
            for inc in ts.incomings:
                ids.add(inc.incoming_id)
        return ids

    def get_ego_obstacles(self,
                          time_step: Union[int, None] = None
                          ) -> List[DynamicObstacle]:
        """
        Get list of ego vehicles converted to Dynamic obstacles
        :param time_step: initial time step, if None, get complete driven trajectory
        :return:
        """
        obstacles = []
        for veh_id, ego_veh in self.ego_vehicles.items():
            obs = ego_veh.get_dynamic_obstacle(time_step)
            if obs is not None:
                obstacles.append(obs)

        return obstacles

    def _send_ego_vehicles(self,
                           ego_vehicles: Dict[int, EgoVehicle],
                           delta_step: int = 0) -> None:
        """
        Sends the information of ego vehicles to SUMO.

        :param ego_vehicles: list of dictionaries.
            For each ego_vehicle, write tuple (cr_ego_id, cr_position, cr_lanelet_id, cr_orientation, cr_lanelet_id)
            cr_lanelet_id can be omitted but this is not recommended, if the lanelet is known for sure.
        :param delta_step: which time step of the planned trajectory should be sent

        """
        for id_cr, ego_vehicle in ego_vehicles.items():
            assert ego_vehicle.current_time_step == self.current_time_step, \
                f'Trajectory of ego vehicle has not been updated. Still at time_step {ego_vehicle.current_time_step},' \
                f'while simulation step {self.current_time_step + 1} should be simulated.'

            # Check if there is a lanelet change in the configured time window
            lc_future_status, lc_duration = self.check_lanelets_future_change(
                ego_vehicle.current_state, ego_vehicle.get_planned_trajectory)
            # If there is a lanelet change, check whether the change is just started
            lc_status = self._check_lc_start(id_cr, lc_future_status)
            # Calculate the sync mechanism based on the future information
            sync_mechanism = self._check_sync_mechanism(
                lc_status, id_cr, ego_vehicle.current_state)
            # Execute MoveXY or SUMO lane change according to the sync mechanism
            planned_state = ego_vehicle.get_planned_state(delta_step)
            self._forward_info2sumo(planned_state, sync_mechanism, lc_duration,
                                    id_cr)

    def _get_ego_ids(self) -> Dict[int, str]:
        """
        Returns a dictionary with all current ego vehicle ids and corresponding sumo ids
        """
        return self.ids_cr2sumo[EGO_ID_START]

    def _create_sumo_id(self) -> str:
        """
        Generates a new unused id for SUMO
        :return:
        """
        id_list = self.vehicledomain.getIDList()
        id = int(len(id_list))
        i = 0
        while i < 1000:
            if str(id) not in id_list:
                return str(id)
            else:
                id += 1
                i += 1

    def _create_cr_id(self, type: str, sumo_id: str, sumo_prefix: str) -> int:
        """
        Generates a new cr ID and adds it to ID dictionaries

        :param type: one of the keys in params.id_convention; the type defines the first digit of the cr_id
        :param sumo_id: id in sumo simulation
        :param sumo_prefix: str giving what set of sumo ids to use

        :return: cr_id as int
        """
        cr_id = generate_cr_id(type, sumo_id, sumo_prefix, self.ids_sumo2cr,
                               self._get_all_cr_ids())
        self.ids_sumo2cr[type][sumo_id] = cr_id
        self.ids_sumo2cr[sumo_prefix][sumo_id] = cr_id
        self.ids_cr2sumo[type][cr_id] = sumo_id
        self.ids_cr2sumo[sumo_prefix][cr_id] = sumo_id

        return cr_id

    @property
    def _silent(self):
        """Ego vehicle is not synced in this mode."""
        return self.__silent

    @_silent.setter
    def _silent(self, silent):
        assert self.current_time_step == 0
        self.__silent = silent

    def stop(self):
        """ Exits SUMO Simulation"""
        traci.close()
        sys.stdout.flush()

    # Ego sync functions
    def check_lanelets_future_change(
            self, current_state: State,
            planned_traj: List[State]) -> Tuple[str, int]:
        """
        Checks the lanelet changes of the ego vehicle in the future time_window.

        :param lanelet_network: object of the lanelet network
        :param time_window: the time of the window to check the lanelet change
        :param traj_index: index of the planner output corresponding to the current time step

        :return: lc_status, lc_duration: lc_status is the status of the lanelet change in the next time_window; lc_duration is the unit of time steps (using sumo dt)

        """
        lc_duration_max = min(self.conf.lanelet_check_time_window,
                              len(planned_traj))
        lanelet_network = self.scenarios.lanelet_network
        lc_status = 'NO_LC'
        lc_duration = 0

        # find current lanelets
        current_position = current_state.position
        current_lanelets_ids = lanelet_network.find_lanelet_by_position(
            [current_position])[0]
        current_lanelets = [
            lanelet_network.find_lanelet_by_id(id)
            for id in current_lanelets_ids
        ]

        # check for lane change
        for current_lanelet in current_lanelets:
            for t in range(lc_duration_max):
                future_lanelet_ids = lanelet_network.find_lanelet_by_position(
                    [planned_traj[t].position])[0]
                if current_lanelet.adj_right in future_lanelet_ids:
                    lc_status = 'RIGHT_LC'
                    lc_duration = 2 * t * self.conf.delta_steps
                    break
                elif current_lanelet.adj_left in future_lanelet_ids:
                    lc_status = 'LEFT_LC'
                    lc_duration = 2 * t * self.conf.delta_steps
                    break
                else:
                    pass

        self.logger.debug('current lanelets: ' + str(current_lanelets))
        self.logger.debug('lc_status=' + lc_status)
        self.logger.debug('lc_duration=' + str(lc_duration))
        return lc_status, lc_duration

    def _check_lc_start(self, ego_id: str, lc_future_status: str) -> str:
        """
        This function checks if a lane change is started according to the change in the lateral position and the lanelet
        change prediction. Note that checking the change of lateral position only is sensitive to the tiny changes, also
        at the boundaries of the lanes the lateral position sign is changed because it will be calculated relative to
        the new lane. So we check the future lanelet change to avoid these issues.

        :param ego_id: id of the ego vehicle
        :param lc_future_status: status of the future lanelet changes

        :return: lc_status: the status whether the ego vehicle starts a lane change or no
        """
        lateral_position = self.vehicledomain.getLateralLanePosition(
            cr2sumo(ego_id, self.ids_cr2sumo))

        if lc_future_status == 'NO_LC' or not id in self.lateral_position_buffer:
            lc_status = 'NO_LC'
        elif lc_future_status == 'RIGHT_LC' and self.lateral_position_buffer[
            id] > self.conf.lane_change_tol + lateral_position:
            lc_status = 'RIGHT_LC_STARTED'
        elif lc_future_status == 'LEFT_LC' and self.lateral_position_buffer[
            id] < -self.conf.lane_change_tol + lateral_position:
            lc_status = 'LEFT_LC_STARTED'
        else:
            lc_status = 'NO_LC'

        self.logger.debug('LC current status: ' + lc_status)

        self.lateral_position_buffer[id] = lateral_position

        return lc_status

    def _consistency_protection(self, ego_id: str,
                                current_state: State) -> str:
        """
        Checks the L2 distance between SUMO position and the planner position and returns CONSISTENCY_ERROR if it is
        above the configured margin.

        :param ego_id: id of the ego vehicle (string)
        :param current_state: the current state read from the commonroad motion planner

        :return: retval: the status whether there is a consistency error between sumo and planner positions or not
        """
        cons_error = 'CONSISTENCY_NO_ERROR'

        pos_sumo = self.vehicledomain.getPosition(
            cr2sumo(ego_id, self.ids_cr2sumo))
        pos_cr = current_state.position
        dist_error = np.linalg.norm(pos_cr - pos_sumo)
        if dist_error > self.conf.protection_margin:
            cons_error = 'CONSISTENCY_ERROR'

        self.logger.debug('SUMO X: ' + str(pos_sumo[0]) + ' **** SUMO Y: ' +
                          str(pos_sumo[1]))
        self.logger.debug('TRAJ X: ' + str(pos_cr[0]) + ' **** TRAJ Y: ' +
                          str(pos_cr[1]))
        self.logger.debug('Error Value: ' + str(dist_error))
        self.logger.debug('Error Status: ' + cons_error)

        if self._lc_inaction == 0:
            cons_error = 'CONSISTENCY_NO_ERROR'
        return cons_error

    def _check_sync_mechanism(self, lc_status: str, ego_id: int,
                              current_state: State) -> str:
        """
        Defines the sync mechanism type that should be executed according to the ego vehicle motion.

        :param lc_status: status of the lanelet change in the next time_window
        :param ego_id: id of the ego vehicle (string)
        :param current_state: the current state read from the commonroad motion planner

        :return: retval: the sync mechanism that should be followed while communicating from the interface to sumo
        """
        if self.conf.lane_change_sync == True:
            # Check the error between SUMO and CR positions
            cons_error = self._consistency_protection(ego_id, current_state)
            if cons_error == 'CONSISTENCY_NO_ERROR':  # CONSISTENCY_NO_ERROR means error below the configured margin
                if self._lc_inaction == 0:
                    if lc_status == 'RIGHT_LC_STARTED':
                        self._lc_inaction = 1
                        retval = 'SYNC_SUMO_R_LC'
                    elif lc_status == 'LEFT_LC_STARTED':
                        self._lc_inaction = 1
                        retval = 'SYNC_SUMO_L_LC'
                    else:
                        retval = 'SYNC_MOVE_XY'
                else:  # There is a lane change currently in action so do nothing and just increament the counter
                    self._lc_counter += 1
                    if self._lc_counter >= self._lc_duration_max:
                        self._lc_counter = 0
                        self._lc_inaction = 0
                    retval = 'SYNC_DO_NOTHING'
            else:  # There is a consistency error so force the sync mechanism to moveToXY to return back to zero error
                retval = 'SYNC_MOVE_XY'
                self._lc_counter = 0
                self._lc_inaction = 0
        else:
            retval = 'SYNC_MOVE_XY'

        self.logger.debug('Sync Mechanism is: ' + retval)
        self.logger.debug('Lane change performed since ' +
                          str(self._lc_counter))
        return retval

    def _forward_info2sumo(self, planned_state: State, sync_mechanism: str,
                           lc_duration: int, ego_id: int):
        """
        Forwards the information to sumo (either initiate moveToXY or changeLane) according to the sync mechanism.

        :param planned_state: the planned state from commonroad motion planner
        :param sync_mechanism: the sync mechanism that should be followed while communicating from the interface to sumo
        :param lc_duration: lane change duration, expressed in number of time steps
        :param ego_id: id of the ego vehicle
        """
        id_sumo = cr2sumo(ego_id, self.ids_cr2sumo)

        if sync_mechanism == 'SYNC_MOVE_XY':
            len_half = 0.5 * self.ego_vehicles[ego_id].length
            position_sumo = [0, 0]
            position_sumo[0] = planned_state.position[0] + len_half * math.cos(
                planned_state.orientation)
            position_sumo[1] = planned_state.position[1] + len_half * math.sin(
                planned_state.orientation)
            sumo_angle = 90 - math.degrees(planned_state.orientation)

            self.vehicledomain.moveToXY(vehID=id_sumo,
                                        edgeID='dummy',
                                        lane=-1,
                                        x=position_sumo[0],
                                        y=position_sumo[1],
                                        angle=sumo_angle,
                                        keepRoute=2)

            self.vehicledomain.setSpeedMode(id_sumo, 0)
            self.vehicledomain.setSpeed(id_sumo, planned_state.velocity)

        elif sync_mechanism == 'SYNC_SUMO_R_LC':
            # A lane change (right lane change) is just started, so we will initiate lane change request by traci
            # self.vehicledomain.setLaneChangeDuration(cr2sumo(default_ego_id, self.ids_cr2sumo), lc_duration)
            self.vehicledomain.setLaneChangeMode(id_sumo, 512)
            targetlane = self.vehicledomain.getLaneIndex(id_sumo) - 1
            self.vehicledomain.changeLane(id_sumo, targetlane, 0.1)
        elif sync_mechanism == 'SYNC_SUMO_L_LC':
            # A lane change (left lane change) is just started, so we will initiate lane change request by traci
            # self.vehicledomain.setLaneChangeDuration(cr2sumo(default_ego_id, self.ids_cr2sumo), lc_duration)
            self.vehicledomain.setLaneChangeMode(id_sumo, 512)
            targetlane = self.vehicledomain.getLaneIndex(id_sumo) + 1
            self.vehicledomain.changeLane(id_sumo, targetlane, 0.1)
        elif sync_mechanism == 'SYNC_DO_NOTHING':
            pass
        else:
            pass
