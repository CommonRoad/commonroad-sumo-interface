from collections import defaultdict
import logging
import math
import sys
import traci

from commonroad.scenario.trajectory import State
from commonroad.planning.planning_problem import PlanningProblemSet
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.obstacle import ObstacleType, DynamicObstacle
from commonroad.geometry.shape import Rectangle
from sumo2cr.interface.ego_vehicle import EgoVehicle
from sumo2cr.maps.sumo_scenario import SumoScenario
from sumo_roadnet import RoadConverter
from sumo2cr.interface.util import *
from pathConfig import *
import params
from config import SumoCRconfig
from sumo2cr.interface.util import initialize_id_dicts
from typing import Dict, List, Union

logging.basicConfig(stream=sys.stderr, level=logging.CRITICAL)


class SumoSimulation:
    """
    Class for all SUMO simulation related tasks
    """
    def __init__(self):
        self.dt_ = """
        :param simulation_file: SUMO config file (.sumocfg)
        :param planning_task: planning task for the specified SUMO scenario
        :param obstacles:
        :param dt: customized dt
        """
        # self.simulation_file = simulation_file
        # self.dt = dt
        self.lanelet_network = None
        self.planning_problem_set = None
        self.road_converter = None
        self.obstacle_states: Dict[int,Dict[int,State]] = defaultdict(lambda: dict()) # obstacle_states[time_steps[cr_id]
        self.simulationdomain = traci._simulation.SimulationDomain()
        self.vehicledomain = traci._vehicle.VehicleDomain()
        self.routedomain = traci._route.RouteDomain()
        self._current_time_step = 0
        self.ids_sumo2cr, self.ids_cr2sumo = initialize_id_dicts(params.id_convention)
        self.obstacle_shapes: Dict[int,Rectangle] = {}
        self.simulation_file = None
        self.sumo_scenario.net_file = None
        self.ego_vehicles: Dict[int, EgoVehicle] = dict()


    def initialize(self, conf:SumoCRconfig):
        """ create commonroad roadnetwork, scenario and start traci simulation"""
    
        #Folder name and sumo.cfg file name should be consistent(e.g. folder: bologna_ringway sumo.cfg: bolognaringway.sumo.cfg) 
        sumo_config_file = os.path.join(PROJECT_DIR, "sumo-interface/scenarios/", str(conf.scenario_name),str(conf.scenario_name)+".sumo.cfg")
        self.sumo_scenario = SumoScenario(sumo_config_file)
        file_path = os.path.join(os.getcwd(), PROJECT_DIR, "sumo-interface/scenarios/", str(conf.scenario_name),str(conf.scenario_name)+".xml")
        # self.scenario, self.planning_problem_set = CommonRoadFileReader(file_path).open()

        #if commonroad_lanelet_network is None:
        self.road_converter = RoadConverter(self.sumo_scenario.net_file)
        self.lanelet_network = self.road_converter.get_lanelet_net()
        self.ids_sumo2cr, self.ids_cr2sumo = self.road_converter.get_id_dictionaries()
        self.dt = conf.dt
        self.dt_sumo = conf.dt / conf.delta_steps
        self.delta_steps = conf.delta_steps
        self.conf = conf

        if conf.with_gui:
            warnings.warn('Continuous lane change currently not implemented')
            traci.start([SUMO_GUI_BINARY, "-c", self.simulation_file, "--step-length", str(self.dt_sumo)])
        else:
            traci.start([SUMO_BINARY, "-c", self.simulation_file, "--step-length", str(self.dt_sumo)])

        # initializes vehicle positions (and ego vehicles, if defined in .rou file)
        self.next_steps()
        if self.planning_problem_set is not None:
            if len(self.ego_vehicles) > 0:
                warnings.warn('<SumoSimulation/init_ego_vehicles> Ego vehicles are defined through .rou file and planning problem. Is that intended?')
            self.init_ego_vehicles(self.planning_problem_set)

    def init_ego_vehicles(self, planning_problem_set: PlanningProblemSet):
        # retrieve arbitrary route id for initialization (will not be used by interface)
        generic_route_id = self.routedomain.getIDList()[0]

        width = self.conf.ego_veh_width
        length = self.conf.ego_veh_length

        # create ego vehicles if plannning problem is given
        if planning_problem_set is not None:
            for planning_problem in planning_problem_set.planning_problem_dict.values():
                cr_id = self.scenario.generate_object_id()
                sumo_id = self._create_sumo_id()
                self.vehicledomain.add(sumo_id,generic_route_id)
                self.ids_sumo2cr[params.ego_id_start][sumo_id] = cr_id
                self.ids_sumo2cr['all_ids'][sumo_id] = cr_id
                self.ids_cr2sumo[params.ego_id_start][cr_id] = sumo_id
                self.ids_cr2sumo['all_ids'][cr_id] = sumo_id
                self._add_ego_vehicle(
                    EgoVehicle(cr_id, planning_problem.initial_state, width, length, planning_problem))

    def _add_ego_vehicle(self, ego_vehicle: EgoVehicle):
        self._ego_vehicles[ego_vehicle.id] = ego_vehicle

    def get_lanelet_net(self):
        """
        :return: commonroad lanelet_network
        """
        return self.lanelet_network

    def get_dt(self):
        """
        :return: simulation timestep dt
        """
        return self.dt
    @property
    def ego_vehicles(self) -> Dict[int, EgoVehicle]:
        return self._ego_vehicles

    @ego_vehicles.setter
    def ego_vehicles(self, ego_vehicles: Dict[int, EgoVehicle]):
        if hasattr(self, '_ego_vehicles'):
            raise ValueError('Cannot set ego_vehicles, use SumoSimlation.forward_ego_vehicles() or ._add_ego_vehicle()')
        else:
            self._ego_vehicles = ego_vehicles

    @property
    def current_time_step(self):
        """
        :return: actual step number
        """
        return self._current_time_step

    @current_time_step.setter
    def current_time_step(self,current_time_step):
        """
        :return: actual step number
        """
        warnings.warn('Time step should not be set manually')
        self._current_time_step = current_time_step

    def print_lanelet_net(self, with_lane_id=True, with_succ_pred=False, with_adj=False, with_speed=False):
        """ Plot commonroad road network without vehicles or obstacles."""
        self.road_converter.print_lanelet_net(with_lane_id=with_lane_id, with_succ_pred=with_succ_pred,
                                              with_adj=with_adj, with_speed=with_speed)

    def commonroad_scenario_at_time_step(self, time_step, add_ego=False):
        """ creates a commonroad scenario """
        self.scenario = Scenario(self.dt, '1')
        self.scenario.lanelet_network = self.lanelet_network
        self.scenario.add_objects(self._get_cr_obstacles(time_step, add_ego=add_ego))
        return self.scenario

    def next_steps(self):
        """ execute next simulation step in SUMO"""
        for i in range(self.delta_steps):
            traci.simulationStep()

        self._current_time_step += 1
        self._get_sumo_update()

    def stop(self):
        """ exit Simulation """
        traci.close()
        sys.stdout.flush()

    def _get_sumo_update(self):
        """ get information about SUMO vehicles and store it in vehicle_pos"""
        step = self.current_time_step
        vehicle_ids = self.vehicledomain.getIDList()

        if vehicle_ids:
            for veh_id in vehicle_ids:
                state = self._get_vehicle_state_from_sumo(veh_id)
                if veh_id not in self.ids_sumo2cr['all_ids']:
                    if veh_id.startswith(params.ego_id_start):
                        cr_id = self._create_cr_id(params.ego_id_start, veh_id)
                        state.time_step = step
                        self._add_ego_vehicle(
                            EgoVehicle(cr_id, state, self.conf.ego_veh_width, self.conf.ego_veh_length))
                    else:
                        cr_id = self._create_cr_id('obstacleVehicle', veh_id)
                        self.obstacle_shapes[cr_id] = Rectangle(self.vehicledomain.getLength(veh_id),
                                                                self.vehicledomain.getWidth(veh_id))
                        self.obstacle_states[step][self.ids_sumo2cr['obstacleVehicle'][veh_id]] = state
                elif veh_id in self.ids_sumo2cr['obstacleVehicle']:
                    self.obstacle_states[step][self.ids_sumo2cr['obstacleVehicle'][veh_id]] = state


    def _get_vehicle_state_from_sumo(self, veh_id: str) -> State:
        state = State(position=np.array(self.vehicledomain.getPosition(veh_id)),
                      orientation=math.radians(-self.vehicledomain.getAngle(veh_id) + 90),
                      velocity=self.vehicledomain.getSpeed(veh_id),
                      acceleration=self.vehicledomain.getAccel(veh_id),
                      time_step=0)
        return state

    def _get_cr_obstacles(self, time_step: int, add_ego=False) -> List[DynamicObstacle]:
        """
        Get all vehicles in commonroad format
        :param scenario:
        :param time_step:
        :param add_ego:
        :return:
        """
        vehicle_dict: Dict[int,State] = self.obstacle_states[time_step]
        obstacles = []
        for veh_id, state in vehicle_dict.items():
            state.time_step = time_step
            dynamic_obstacle = DynamicObstacle(obstacle_id=veh_id, obstacle_type=ObstacleType.CAR,
                                               initial_state=state, obstacle_shape=self.obstacle_shapes[veh_id])
            obstacles.append(dynamic_obstacle)

        if add_ego:
            obstacles.extend(self.get_ego_obstacles(time_step))

        return obstacles

    def get_ego_obstacles(self, time_step: Union[int, None]=None) -> List[DynamicObstacle]:
        """
        Get list of ego vehicles converted to Dynamic obstacles
        :param time_step: initial time step, if None, get complete driven trajectory
        :return:
        """
        obstacles = []
        for veh_id, ego_veh in self.ego_vehicles.items():
            obstacles.append(ego_veh.get_dynamic_obstacle(time_step))

        return  obstacles

    def forward_ego_vehicles(self, ego_vehicles: Dict[int, EgoVehicle]):
        """
        :param ego_vehicles: list of dictionaries.
            For each ego_vehicle, write tuple (cr_ego_id, cr_position, cr_lanelet_id, cr_orientation, cr_lanelet_id)
            cr_lanelet_id can be omitted but this is not recommended, if the lanelet is known for sure.
        """
        for id, ego_vehicle in ego_vehicles.items():
            assert ego_vehicle.current_time_step == self.current_time_step+1,\
                'Trajectory of ego vehicle has not been updated. Still at time_step {}, while simulation step {} should be simulated.'.format(ego_vehicle.current_time_step,self.current_time_step+1)
            current_state = ego_vehicle.current_state
            position = current_state.position
            cr_lanelet_id = self.scenario.lanelet_network.find_lanelet_by_position([position])[0]
            if len(cr_lanelet_id) == 0:
                raise OutOfLanelet(position)

            ego_id = cr2sumo(id, self.ids_cr2sumo)
            sumo_lane_id = cr2sumo(cr_lanelet_id[0], self.ids_cr2sumo)
            sumo_lane = self.road_converter.sumo_net.getLane(sumo_lane_id)
            sumo_edge = sumo_lane._edge._id
            sumo_lane_index = sumo_lane.getIndex()
            sumo_angle = 90 - math.degrees(current_state.orientation)
            self.vehicledomain.moveToXY(vehID=ego_id, edgeID=sumo_edge, lane=sumo_lane_index, x=position[0], y=position[1],
                                        angle=sumo_angle, keepRoute=2)

            self.vehicledomain.setSpeed(ego_id, current_state.velocity)

    def get_ego_ids(self):
        """
        :return: dictionary with all current ego vehicle ids and corresponding sumo ids
        """
        return self.ids_cr2sumo[params.ego_id_start]

    def _create_sumo_id(self)->int:
        """
        Generate a new unused id for SUMO
        :return:
        """
        id_list = self.vehicledomain.getIDList()
        id = int(len(id_list))
        i = 0
        while i<1000:
            if id not in id_list:
                return id
            else:
                id += 1
                i+=1

    def _create_cr_id(self, type, sumo_id):
        """
        Generates a new cr ID and adds it to ID dictionaries
        :param type: one of the keys in params.id_convention; the type defines the first digit of the cr_id
        :param sumo_id:
        :return: cr_id as int
        """
        cr_id = generate_cr_id(type, sumo_id, self.ids_sumo2cr)
        self.ids_sumo2cr[type][sumo_id] = cr_id
        self.ids_sumo2cr['all_ids'][sumo_id] = cr_id
        self.ids_cr2sumo[type][cr_id] = sumo_id
        self.ids_cr2sumo['all_ids'][cr_id] = sumo_id

        return cr_id






