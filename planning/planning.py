import matplotlib
matplotlib.use('TkAgg')
from sumo2cr.interface.sumo_simulation import SumoSimulation
from sumo2cr.visualization.video import create_video
from commonroad.prediction.spot_prediction import SpotPrediction
from commonroad.scenario.scenario import Scenario
from commonroad.common.util import AngleInterval, Interval
from commonroad.geometry.shape import Rectangle
from commonroad.planning.planning_problem import PlanningProblem, GoalRegion, State
from config.default import SumoCommonRoadConfig
from typing import Dict, Type
from commonroad.visualization.draw_dispatch_cr import *
import numpy as np
import copy as cp
from config.plot_params import draw_params_obstacle
#reactive planner


from scenarios.a9.scenario_config import Conf as conf
planning_horizon = 5
a_min_ego = -1
a_max_ego = 5

dummy_ego_simulation=True
plt.ion()

class SumoSimulationPrediction(SumoSimulation):
    def __init__(self):
        super(SumoSimulationPrediction, self).__init__()
        self.scenario_dict: Dict[int,Scenario] = {}
        dummy_state = State(position=Rectangle(length=0.1,width=0.1,center=np.array([540,930])), velocity=Interval(0,0), orientation=AngleInterval(0,0), time_step=Interval(planning_horizon,planning_horizon))
        self.__dummy_goal = GoalRegion([dummy_state])

    def initialize(self, conf: Type[SumoCommonRoadConfig] = None) -> None:
        super(SumoSimulationPrediction, self).initialize(conf)
        self.spot = SpotPrediction(0,planning_horizon,self.dt)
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
        state = State(time_step=0, velocity=0)#cp.deepcopy(list(self.ego_vehicles.values())[0].current_state)
        state.position=np.array([504,944])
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
        self.spot.setAmaxLongOfVehicles(0.05)
        self.spot.setAminLongOfVehicles(-0.05)
        self.spot.setComputeM1(True)
        self.spot.setComputeM2(True)
        self.spot.setComputeM3(True)
        self.spot.setOnlyInLaneOfVehicles(True)

        self.spot.calcOccupancies(num_threads=4,verbose=0)

sumo_sim = SumoSimulationPrediction()
sumo_sim.initialize(conf)

sumo_sim._dummy_ego_simulation = dummy_ego_simulation

for t in range(conf.simulation_steps):
    ego_vehicles = sumo_sim.ego_vehicles
    commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(sumo_sim.current_time_step,start_0=True,predict_spot=True)
    # plan trajectories for all ego vehicles
    # for id, ego_vehicle in ego_vehicles.items():
    #     current_state = ego_vehicle.current_state
    #
    #     ego_trajectory =  # trajectory_planner(current_state) # provide trajectory as List[State]
    #     ego_vehicle.add_planned_trajectory(ego_trajectory)

    sumo_sim.simulate_step()

sumo_sim.stop()
create_video(sumo_sim, conf.video_start, conf.video_end)
