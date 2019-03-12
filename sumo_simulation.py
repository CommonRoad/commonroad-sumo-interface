from collections import defaultdict
import logging
import math
import sys

import traci

from commonroad.scenario.trajectory import Trajectory, State
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.lanelet import LaneletNetwork
from commonroad.scenario.obstacle import ObstacleType, DynamicObstacle
from commonroad.geometry.shape import Rectangle
from commonroad.prediction.prediction import TrajectoryPrediction
from sumo_roadnet import RoadConverter
from sumo_simulation_helper import *
from var_dict import SUMO_BINARY, SUMO_GUI_BINARY
import params

from sumo_simulation_helper import initialize_id_dicts


logging.basicConfig(stream=sys.stderr, level=logging.CRITICAL)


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
        self.trajectory = defaultdict(list)
        self.car = defaultdict(dict)
        self.simulationdomain = traci._simulation.SimulationDomain()
        self.vehicledomain = traci._vehicle.VehicleDomain()
        self.current_time_step = 0
        self.ids_sumo2cr, self.ids_cr2sumo = initialize_id_dicts(params.id_convention)
        self.net_file = get_net_file(self.simulation_file)

    def initialize(self, commonroad_lanelet_network: [LaneletNetwork, None] = None, with_gui = False):
        """ create commonroad roadnetwork, scenario and start traci simulation"""
        ###ANdong: No lanelet should be explicitly given
        #if commonroad_lanelet_network is None:
        self.road_converter = RoadConverter(self.net_file)
        self.lanelet_network = self.road_converter.get_lanelet_net()
        self.ids_sumo2cr, self.ids_cr2sumo = self.road_converter.get_id_dictionaries()
        ###change_end

        if with_gui:
            traci.start([SUMO_GUI_BINARY, "-c", self.simulation_file, "--step-length", str(self.dt)])
        else:
            traci.start([SUMO_BINARY, "-c", self.simulation_file, "--step-length", str(self.dt)])

        traci.simulationStep()
        self._get_sumo_update(self.current_time_step) ##this function updates the list for every vehicle pos, vel,acc.

        ###ANdong:
        #self.scenario = Scenario(self.dt, '1')
        #self.scenario.lanelet_network = self.lanelet_network
        ###change_end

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

    def get_current_step(self):
        """
        :return: actual step number
        """
        return self.current_time_step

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
        self.current_time_step += 1
        self._get_sumo_update(self.current_time_step)

    def stop(self):
        """ exit Simulation """
        traci.close()
        sys.stdout.flush()

    def _get_sumo_update(self, step):
        """ get information about SUMO vehicles and store it in vehicle_pos"""
        vehicle_ids = self.vehicledomain.getIDList()
        #print(vehicle_ids)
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
            dynamic_obstacle = DynamicObstacle(obstacle_id=k, obstacle_type=ObstacleType.UNKNOWN,
                                               initial_state=state, obstacle_shape=car_shape)
            #print("add obstacle")
            scenario.add_objects(dynamic_obstacle)
            #print(scenario.dynamic_obstacles)

    def get_all_traffic_participants(self):
        """
        :return: all active traffic participants in the scenario for the ego trajectory planning;
                List with elements of type fvks.scenario.traffic.SimulatedCar
        """
        return self.scenario.dynamic_obstacles

    def get_all_ego_vehicles(self):
        """
        :return: List with elements of type fvks.scenario.traffic.SimulatedCar
        """
        all_participants = self.get_all_traffic_participants()
        egos = []
        for veh in all_participants:
            if str(veh.obstacle_id)[0] == str(params.id_convention['ego_vehicle']):
                egos.append(veh)
        return egos

    def forward_ego(self, ego_information):
        """
        :param ego_information: list of tuples.
            For each ego_vehicle, write tuple (cr_ego_id, cr_position, cr_lanelet_id, cr_orientation, cr_lanelet_id)
            cr_lanelet_id can be omitted but this is not recommended, if the lanelet is known for sure.
        """
        for ego in ego_information:
            if len(ego) == 6:
                (ego_id_cr, position, speed, acc, orientation, cr_lanelet_id) = ego
            elif len(ego) == 5:
                warnings.warn("Trying to forward ego trajectory without lanelet. Random matching lanelet is picked."
                              "This can lead to unexpected replacement of ego vehicle. ")

                (ego_id_cr, position, speed, acc, orientation) = ego

                ###Andong: original code is wrong as the method take a list of np arrays as input
                cr_lanelet_id = self.scenario.lanelet_network.find_lanelet_by_position([np.array(position)])[0][0]   
                #cr_lanelet_id = self.scenario.lanelet_network.find_lanelet_by_position(np.array([position]))[0][0]
                if cr_lanelet_id == -1:
                    raise OutOfLanelet(position)
            else:
                raise EgoForwardingArgumentError(len(ego))
            ###Andong: argument missing    
            ego_id = cr2sumo(ego_id_cr, self.ids_cr2sumo)
            sumo_lane_id = cr2sumo(cr_lanelet_id, self.ids_cr2sumo)
            sumo_lane = self.road_converter.sumo_net.getLane(sumo_lane_id)
            sumo_edge = sumo_lane._edge._id
            sumo_lane_index = sumo_lane.getIndex()
            sumo_angle = 90 - math.degrees(orientation)
            self.vehicledomain.moveToXY(vehID=ego_id, edgeID=sumo_edge, lane=sumo_lane_index, x=position[0], y=position[1],
                                        angle=sumo_angle, keepRoute=2)
            ###change_end
            self.vehicledomain.setSpeed(ego_id, speed)
            self.vehicledomain.setAccel(ego_id, acc)

    def get_ego_ids(self):
        """
        :return: dictionary with all current ego vehicle ids and corresponding sumo ids
        """
        return self.ids_cr2sumo['ego_vehicle']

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






