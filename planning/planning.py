import matplotlib
matplotlib.use('TkAgg')
from sumo2cr.interface.sumo_simulation import SumoSimulation
from sumo2cr.visualization.video import create_video, create_plot
from spot_prediction import SpotPrediction
from commonroad.scenario.scenario import Scenario
from commonroad.common.util import AngleInterval, Interval
from commonroad.geometry.shape import Rectangle
from commonroad.planning.planning_problem import PlanningProblem, GoalRegion, State
from config.default import SumoCommonRoadConfig
from typing import Dict, Type
from commonroad.visualization.draw_dispatch_cr import *
from commonroad_ccosy.visualization.draw_dispatch import draw_object as draw_cosy
import numpy as np
import copy as cp
from collections import defaultdict
from config.plot_params import draw_params_obstacle
from reactive_planner import ReactivePlanner
from commonroad_cc.collision_detection.pycrcc_collision_dispatch import create_collision_checker

# from scenarios.a9.scenario_config import Conf as conf
from scenarios.a9.scenario_config import Conf as conf
planning_horizon = 25#20
planning_horizon_spot=planning_horizon
a_min_ego = -5
a_max_ego = 5

dummy_ego_simulation=False
DEBUG=False
plt.ion()

class SumoSimulationPrediction(SumoSimulation):
    def __init__(self):
        super(SumoSimulationPrediction, self).__init__()
        self.scenario_dict: Dict[int,Scenario] = {}
        dummy_state = State(position=Rectangle(length=0.1,width=0.1,center=np.array([540,930])), velocity=Interval(0,0), orientation=AngleInterval(0,0), time_step=Interval(planning_horizon,planning_horizon))
        self.__dummy_goal = GoalRegion([dummy_state])

    def initialize(self, conf: Type[SumoCommonRoadConfig] = None) -> None:
        super(SumoSimulationPrediction, self).initialize(conf)
        self.spot = SpotPrediction(0,planning_horizon_spot,self.dt)
        # self.spot.setAmaxLongOfVehicles(0.05)
        # self.spot.setAminLongOfVehicles(-0.05)
        # self.spot.setAmaxOfVehicles(5)
        for id,lane in sumo_sim.scenarios.lanelet_network._lanelets.items():
            lane._speed_limit= 100
        self.spot.createRoadNetwork(sumo_sim.scenarios.lanelet_network.lanelets)

    def commonroad_scenario_at_time_step(self, time_step, add_ego=False, start_0=False, predict_spot = False) -> Scenario:
        """ creates a commonroad scenario at time_step. Initial time_step=0 for all obstacles."""
        assert not(add_ego is True and predict_spot is True)

        if time_step in self.scenario_dict:
            return self.scenario_dict[time_step]
        else:
            super(SumoSimulationPrediction, self).commonroad_scenario_at_time_step(time_step, add_ego=add_ego, start_0=start_0)
            # self.spot = SpotPrediction(0, planning_horizon, self.dt)


            if predict_spot is True:
                # plt.figure()
                # draw_object(self.cr_scenario,draw_params=draw_params_obstacle)
                # plt.autoscale()
                # plt.draw()
                if time_step != self.current_time_step:
                    raise ValueError('can only predict current time step')

                self.predict_spot()

                # plt.figure()
                # draw_object(self.cr_scenario,draw_params=draw_params_obstacle)
                # plt.autoscale()
                # plt.draw()
                # plt.close('all')

            self.scenario_dict[time_step] = cp.deepcopy(self.cr_scenario)
            return self.scenario_dict[time_step]

    def predict_spot(self):
        state = cp.deepcopy(list(self.ego_vehicles.values())[0].current_state)
        # state.position=np.array([504,944])
        state.orientation = -1.54
        state.acceleration = 0
        state.yaw_rate = 0
        state.slip_angle = 0
        if not hasattr(state,'acceleration'):
            state.acceleration = 0

        planning_problem = PlanningProblem(0, state, self.__dummy_goal)
        self.spot.setEgoVehicle(planning_problem,a_min=a_min_ego,a_max=a_max_ego,
                                rect_length=self.conf.ego_veh_length, rect_width=self.conf.ego_veh_width)
        self.spot.setObstacles(self.cr_scenario)
        self.spot.setAmaxOfVehicles(5)
        self.spot.setAmaxLongOfVehicles(0.02)
        self.spot.setAminLongOfVehicles(-0.02)
        self.spot.setComputeM1(True)
        self.spot.setComputeM2(True)
        self.spot.setComputeM3(True)
        self.spot.setOnlyInLaneOfVehicles(True)

        self.spot.calcOccupancies(num_threads=4,verbose=0)

def constant_vel_trajectory(x0:State, planning_horizon:int):
    state_list = []
    ori = x0.orientation
    state_list = []
    for t in range(0, planning_horizon):
        state_tmp = cp.deepcopy(x0)
        state_tmp.position = x0.position + (t + 1) * x0.velocity * conf.dt * np.array([np.cos(ori), np.sin(ori)])
        state_tmp.time_step = t + 1
        state_list.append(state_tmp)

    return state_list

sumo_sim = SumoSimulationPrediction()
sumo_sim.initialize(conf)

sumo_sim._dummy_ego_simulation = dummy_ego_simulation

# dict containing planning objects for every vehicle
ego_vehicle_planners:Dict[int,ReactivePlanner] = {}
# collect feasible samples
traj_samples = defaultdict(list)

# main planning cycle
for t in range(conf.simulation_steps):
    print('\n########\nTIMESTEP:',t)
    ego_vehicles = sumo_sim.ego_vehicles
    commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(sumo_sim.current_time_step,start_0=True,predict_spot=True)
    cc = create_collision_checker(commonroad_scenario)
    # plan trajectories for all ego vehicles
    if not dummy_ego_simulation:
        for id, ego_vehicle in ego_vehicles.items():
            current_state = ego_vehicle.current_state
            # check for states
            if not hasattr(current_state, 'yaw_rate'):
                current_state.yaw_rate = 0

            if id not in ego_vehicle_planners:
                ego_vehicle_planners[id] = ReactivePlanner(conf.dt,conf.dt*planning_horizon,planning_horizon,conf.ego_veh_width, conf.ego_veh_length,v_desired=1,lanelet_network=commonroad_scenario.lanelet_network)
                ego_vehicle_planners[id].x_0 = current_state
                ego_vehicle_planners[id].set_reference_lane(0)
                ego_vehicle_planners[id].set_desired_speed(current_state.velocity)
                # ego_vehicle_planners[id].set_desired_speed(5)

            if t==20:
                direction=-1
                ego_vehicle_planners[id].set_reference_lane(direction)
            elif t==52:
                direction=1
                ego_vehicle_planners[id].set_reference_lane(direction)
            # else:
            #     ego_vehicle_planners[id].set_reference_lane(0)
            # elif t==35:
            #     direction=1
            #     ego_vehicle_planners[id].set_reference_lane(direction)
            # elif t == 60:
            #     direction = -1
            #     ego_vehicle_planners[id].set_reference_lane(direction)

            ego_traj: Tuple = ego_vehicle_planners[id].plan(current_state, cc)
            if ego_traj is None:
                warnings.warn('no trajectory found, use constant velocity')
                # raise ValueError
                ego_trajectory = constant_vel_trajectory(current_state,planning_horizon)
            else:
                traj_samples[t].extend([traj.cartesian for traj in ego_vehicle_planners[id]._feasible_trajectories])
                ego_trajectory =  ego_traj[0].state_list[1:]

            if DEBUG is True and t>=43:
                plt.close('all')
                plt.figure()
                create_plot(sumo_sim)
                draw_cosy(ego_vehicle_planners[id]._cosy.get_segment_list())

            ego_vehicle.set_planned_trajectory(ego_trajectory)

    sumo_sim.simulate_step()

sumo_sim.stop()

create_video(sumo_sim, conf.video_start, conf.video_end, traj_samples=traj_samples)
