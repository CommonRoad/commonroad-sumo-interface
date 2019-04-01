from collections import defaultdict
import logging
import math
import sys

import traci

from commonroad.scenario.trajectory import Trajectory, State
from commonroad.planning.planning_problem import PlanningProblem,PlanningProblemSet
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.lanelet import LaneletNetwork
from commonroad.scenario.obstacle import ObstacleType, DynamicObstacle
from commonroad.geometry.shape import Rectangle
from commonroad.prediction.prediction import TrajectoryPrediction
from sumo_roadnet import RoadConverter
from sumo_simulation_helper import *
from pathConfig import SUMO_BINARY, SUMO_GUI_BINARY
import params

from sumo_simulation_helper import initialize_id_dicts
from typing import Dict, List

logging.basicConfig(stream=sys.stderr, level=logging.CRITICAL)

class EgoVehicle:
    """
    Interface object for ego vehicle. Get current state with EgoVehicle.current_state() and set planned trajectory with
    EgoVehicle.set_planned_trajectory(planned_trajectory).
    """
    def __init__(self, id, initial_state:State, width:float=2.0, length:float=5.0, planning_problem:PlanningProblem=None):
        self.id = id
        self._width = width
        self._length = length
        self._initial_state = initial_state
        self._state_list = dict()
        self.shape = Rectangle(self.length,self.width,center=np.array([0,0]),orientation=0.0)
        self._trajectory = TrajectoryPrediction(Trajectory(0,[]),self.shape)
        self._planned_trajectories: Dict[List[State]] = defaultdict([])
        self._current_time_step = initial_state.time_step

        if planning_problem is not None:
            assert self.initial_state == planning_problem.initial_state, '<sumo_simulation/ego_vehicle> planning problem\' initial_state must equal initial_state'
            self.planning_problem = planning_problem

    def set_planned_trajectory(self, planned_trajectory:List[State], init_time_step:int):
        """
        Set planned trajectory beginning with next time step.
        :param planned_trajectory:
        :param init_time_step:
        :return:
        """
        assert len(planned_trajectory),\
            'planned_trajectory must contain at least 1 State, but contains {}'.format(len(planned_trajectory))
        assert self.current_time_step == init_time_step -1,\
            'planned_trajectory must start at time_step {} but starts at {}'.format(self.current_time_step+1,init_time_step)
        self._planned_trajectories[init_time_step] = planned_trajectory
        self.add_state(planned_trajectory[0], init_time_step)

    @property
    def current_state(self):
        return self._state_list[self.current_time_step]

    @current_state.setter
    def current_state(self,current_state):
        raise PermissionError('current_state cannot be set manually, use set_planned_trajectory()')

    @property
    def current_time_step(self):
        return self._current_time_step

    @current_time_step.setter
    def current_time_step(self, current_time_step):
        raise PermissionError('current_state cannot be set manually, use set_planned_trajectory()')

    @property
    def goal(self):
        return self.planning_problem.goal

    def add_state(self,state,time_step):
        assert not time_step in self._state_list, '<sumo_simulation/ego_vehicle> state already contanied in self._state_list'
        self._state_list[time_step] = state
        self._current_time_step += 1

    @property
    def trajectory(self):
        self._trajectory._statelist = self._state_list
        return self._trajectory

    @trajectory.setter
    def trajectory(self,trajectory):
        if hasattr(self, '_trajectory'):
            warnings.warn('trajectory of vehicle cannot be changed')
            return

    @property
    def width(self):
        return self._width

    @width.setter
    def width(self,width):
        if hasattr(self, '_width'):
            warnings.warn('width of vehicle cannot be changed')
            return

    @property
    def length(self):
        return self._length

    @length.setter
    def length(self, length):
        if hasattr(self, '_length'):
            warnings.warn('length of vehicle cannot be changed')
            return

    @property
    def initial_state(self):
        return self._initial_state

    @initial_state.setter
    def initial_state(self, initial_state):
        if hasattr(self, '_initial_state'):
            warnings.warn('initial_state of vehicle cannot be changed')
            return

class SumoSimulation:
    """
    Class for all SUMO simulation related tasks
    """
    def __init__(self, simulation_file, dt):
        """
        :param simulation_file: SUMO config file (.sumocfg)
        :param planning_task: planning task for the specified SUMO scenario
        :param obstacles:
        :param dt: customized dt
        """
        self.simulation_file = simulation_file
        self.dt = dt
        self.lanelet_network = None
        self.road_converter = None
        self.vehicle_pos = defaultdict(lambda: defaultdict(list))
        self.state_list = defaultdict(list)
        self.simulationdomain = traci._simulation.SimulationDomain()
        self.vehicledomain = traci._vehicle.VehicleDomain()
        self.routedomain = traci._route.RouteDomain()
        self._current_time_step = 0
        self.ids_sumo2cr, self.ids_cr2sumo = initialize_id_dicts(params.id_convention)
        self.net_file = get_net_file(self.simulation_file)
        self.ego_vehicles: Dict[int,EgoVehicle] = dict()


    def initialize(self, config:dict, commonroad_lanelet_network: [LaneletNetwork, None] = None, with_gui = False, planning_problem_set:PlanningProblemSet=None):
        """ create commonroad roadnetwork, scenario and start traci simulation"""
        #if commonroad_lanelet_network is None:
        self.road_converter = RoadConverter(self.net_file)
        self.lanelet_network = self.road_converter.get_lanelet_net()
        self.ids_sumo2cr, self.ids_cr2sumo = self.road_converter.get_id_dictionaries()

        if with_gui:
            traci.start([SUMO_GUI_BINARY, "-c", self.simulation_file, "--step-length", str(self.dt)])
        else:
            traci.start([SUMO_BINARY, "-c", self.simulation_file, "--step-length", str(self.dt)])

        #TODO: init ego_vehicle list when only a SUMO file is defined (and no planning_problem_set is given)
        if planning_problem_set is not None:
            self.init_ego_vehicles_from_planning_problem_set(config, planning_problem_set)
        else:
            raise NotImplementedError('#TODO: init ego_vehicle list when only a SUMO file is defined (and no planning_problem_set is given)')

        traci.simulationStep()

        self._get_sumo_update(self.current_time_step) ##this function updates the list for every vehicle pos, vel,acc.

    def init_ego_vehicles_from_planning_problem_set(self, config:dict, planning_problem_set: PlanningProblemSet):
        if len(self.routedomain.getIDList()) == 0:
            raise ValueError('No routes defined in SUMO\'s .rou.xml')
        else:
            # retrieve arbitrary route id for initialization (will not be used by interface)
            generic_route_id = self.routedomain.getIDList()[0]

        if not 'default_width' in config:
            width = 2.0
        else:
            width = config['default_width']

        if not 'default_length' in config:
            length = 5.0
        else:
            length = config['default_length']

        # create ego vehicle for each plannning problem
        for planning_problem in planning_problem_set.planning_problem_dict.values():
            cr_id = self.scenario.generate_object_id()
            sumo_id = self._create_sumo_id()
            self.vehicledomain.add(sumo_id,generic_route_id)
            self.ids_sumo2cr['ego_vehicle'][sumo_id] = cr_id
            self.ids_sumo2cr['all_ids'][sumo_id] = cr_id
            self.ids_cr2sumo['ego_vehicle'][cr_id] = sumo_id
            self.ids_cr2sumo['all_ids'][cr_id] = sumo_id

            self.add_ego_vehicle(EgoVehicle(cr_id,planning_problem.initial_state,width,length,planning_problem))

    def add_ego_vehicle(self, ego_vehicle):
        self.ego_vehicles[ego_vehicle.id] = ego_vehicle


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

    def commonroad_scenario_at_time_step(self, time_step):##Andong: all scenario replaced by self.scenario
        """ creates a commonroad scenario """
        ###ANdong: moved to initialisation()
        self.scenario = Scenario(self.dt, '1')
        self.scenario.lanelet_network = self.lanelet_network
        ###change_end
        self._update_obstacles(self.scenario, time_step)
        return self.scenario

    def next_step(self):
        """ execute next simulation step in SUMO"""
        traci.simulationStep()
        self._current_time_step += 1
        self._get_sumo_update(self.current_time_step)

    def stop(self):
        """ exit Simulation """
        traci.close()
        sys.stdout.flush()

    def _get_sumo_update(self, step):
        """ get information about SUMO vehicles and store it in vehicle_pos"""
        vehicle_ids = self.vehicledomain.getIDList()
        #print(vehicle_ids

        if vehicle_ids:
            for veh in vehicle_ids:
                if veh not in self.ids_sumo2cr['all_ids']:
                    if veh.startswith(params.ego_id_start):
                        self._create_cr_id('ego_vehicle', veh)
                    else:
                        self._create_cr_id('obstacle_vehicle', veh)
                #else:###Andong:test   
                    #print("veh in self.ids_sumo2cr[]")

                self.vehicle_pos[step][veh].append(self.vehicledomain.getPosition(veh))
                self.vehicle_pos[step][veh].append(self.vehicledomain.getSpeed(veh))
                self.vehicle_pos[step][veh].append(self.vehicledomain.getAccel(veh))
                self.vehicle_pos[step][veh].append(self.vehicledomain.getAngle(veh))
                
        return 0

    def _update_obstacles(self, scenario, time_step):
        """ updates vehicles (position, orientation, velocity, acceleration) in commonroad scenario """
        
        """
        ###Andong: delete the old obstacles 
        dynamic_obstacle = self.scenario.dynamic_obstacles
        if dynamic_obstacle != []:  
            for i in range(len(dynamic_obstacle)):
                #obstacle = scenario.obstacle_by_id(dynamic_obstacle_index[i])
                self.scenario.remove_obstacle(dynamic_obstacle[1])
        ###change_end
        """
        
        vehicle_dict = self.vehicle_pos[time_step]

        for key, v in vehicle_dict.items():
            k = sumo2cr(key, self.ids_sumo2cr)
            # k: cr vehicle id, v: position, velocity, ...
            state = State(position=np.array(v[0]),###ANdong: changed from List(v[0])
                          orientation=math.radians(-v[3] + 90),
                          velocity=v[1],
                          acceleration=v[2],
                          time_step=0)

            car_shape = Rectangle(self.vehicledomain.getLength(key), self.vehicledomain.getWidth(key))
            dynamic_obstacle = DynamicObstacle(obstacle_id=k, obstacle_type=ObstacleType.CAR,
                                               initial_state=state, obstacle_shape=car_shape)
            #print("add obstacle")
            scenario.add_objects(dynamic_obstacle)
            #print(scenario.dynamic_obstacles)

    @property
    def get_all_traffic_participants(self):
        """
        :return: all active traffic participants in the scenario for the ego trajectory planning;
                List with elements of type fvks.scenario.traffic.SimulatedCar
        """
        return self.scenario.dynamic_obstacles

    def get_ego_vehicles(self,time_step) -> Dict[int,EgoVehicle]:
        """
        :return: List with elements of type EgoVehicle
        """
        return self.ego_vehicles

    def forward_ego(self, ego_vehicles: Dict[int,EgoVehicle]):
        """
        :param ego_information: list of tuples.
            For each ego_vehicle, write tuple (cr_ego_id, cr_position, cr_lanelet_id, cr_orientation, cr_lanelet_id)
            cr_lanelet_id can be omitted but this is not recommended, if the lanelet is known for sure.
        """
        for id, ego_vehicle in ego_vehicles.items():
            assert ego_vehicle.current_time_step == self.current_time_step+1,\
                'Trajectory of ego vehicle has not been updated. Still at time_step {}'.format(ego_vehicle.current_time_step)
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
        return self.ids_cr2sumo['ego_vehicle']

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






