from sumo2cr.interface.sumo_simulation import SumoSimulation
from sumo2cr.visualization.video import create_video
from scenarios.planner_integration.scenario_config import Conf as conf
from commonroad.prediction.spot_prediction import SpotPrediction
from commonroad.scenario.scenario import Scenario
from commonroad.common.util import AngleInterval, Interval
from commonroad.geometry.shape import Rectangle
from commonroad.planning.planning_problem import PlanningProblem, GoalRegion, State
from config.default import SumoCommonRoadConfig
from typing import Dict, Type
from commonroad.visualization.draw_dispatch_cr import draw_object
import numpy as np
import copy as cp
#reactive planner


planning_horizon = 20
a_min_ego = -5
a_max_ego = 5

dummy_ego_simulation=True


class SumoSimulationPrediction(SumoSimulation):
    def __init__(self):
        super(SumoSimulationPrediction, self).__init__()
        self.scenario_dict: Dict[int,Scenario] = {}
        dummy_state = State(position=Rectangle(length=0.1,width=0.1,center=np.array([0,0])), velocity=Interval(0,0), orientation=AngleInterval(0,0), time_step=Interval(planning_horizon,planning_horizon))
        self.__dummy_goal = GoalRegion([dummy_state])

    def initialize(self, conf: Type[SumoCommonRoadConfig] = None) -> None:
        super(SumoSimulationPrediction, self).initialize(conf)
        self.spot = SpotPrediction(0,planning_horizon,self.dt)
        # self.spot.setAmaxLongOfVehicles(0.05)
        # self.spot.setAminLongOfVehicles(-0.05)
        # self.spot.setAmaxOfVehicles(5)
        self.spot.createRoadNetwork(sumo_sim.scenarios.lanelet_network.lanelets)

    def commonroad_scenario_at_time_step(self, time_step, add_ego=False, predict_spot = False) -> Scenario:
        """ creates a commonroad scenario at time_step. Initial time_step=0 for all obstacles."""
        assert not(add_ego is True and predict_spot is True)

        if time_step in self.scenario_dict:
            return self.scenario_dict[time_step]
        else:
            super(SumoSimulationPrediction, self).commonroad_scenario_at_time_step(time_step, add_ego=add_ego)
            if predict_spot is True:
                if time_step != self.current_time_step:
                    raise ValueError('can only predict current time step')
                self.predict_spot()

            self.scenario_dict[time_step] = cp.deepcopy(self.cr_scenario)
            return self.scenario_dict[time_step]

    def predict_spot(self):
        state = cp.deepcopy(list(self.ego_vehicles.values())[0].current_state)
        state.yaw_rate = 0
        state.slip_angle = 0
        if not hasattr(state,'acceleration'):
            state.acceleration = 0

        planning_problem = PlanningProblem(0, state, self.__dummy_goal)
        self.spot.setEgoVehicle(planning_problem,a_min=a_min_ego,a_max=a_max_ego)
        self.spot.setObstacles(self.cr_scenario)
        self.spot.calcOccupancies(1)

sumo_sim = SumoSimulationPrediction()
sumo_sim.initialize(conf)

sumo_sim._dummy_ego_simulation = dummy_ego_simulation

for t in range(conf.simulation_steps):
    ego_vehicles = sumo_sim.ego_vehicles
    commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(sumo_sim.current_time_step,predict_spot=True)
    sumo_sim.scenario_dict[sumo_sim.current_time_step] = commonroad_scenario
    # plan trajectories for all ego vehicles
    # for id, ego_vehicle in ego_vehicles.items():
    #     current_state = ego_vehicle.current_state
    #
    #     ego_trajectory =  # trajectory_planner(current_state) # provide trajectory as List[State]
    #     ego_vehicle.add_planned_trajectory(ego_trajectory)

    sumo_sim.simulate_step()

sumo_sim.stop()
create_video(sumo_sim, conf.video_start, conf.video_end)
