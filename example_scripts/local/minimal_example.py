from copy import deepcopy
import matplotlib as mpl
mpl.use('TkAgg')
import matplotlib.pyplot as plt
from commonroad.visualization.draw_dispatch_cr import draw_object
from sumo2cr.interface.sumo_simulation import SumoSimulation
from sumo2cr.visualization.video import create_video
from sumo_config.default import SumoCommonRoadConfig
__author__ = "Moritz Klischat"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "1.0.0"
__maintainer__ = "Moritz Klischat"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Released"

# Define the desired scenario here
scenario = "C-DEU_B471-1_1_T-1"
conf = SumoCommonRoadConfig(scenario)

sumo_sim = SumoSimulation()
sumo_sim.initialize(conf)

output_folder = "./"

for t in range(conf.simulation_steps):
    ego_vehicles = sumo_sim.ego_vehicles
    commonroad_scenario = sumo_sim.commonroad_scenario_at_time_step(sumo_sim.current_time_step)

    # plan trajectories for all ego vehicles
    for id, ego_vehicle in ego_vehicles.items():
        current_state = ego_vehicle.current_state
        state = deepcopy(current_state)
        state.time_step = 1
        ego_trajectory = [state]
        ego_vehicle.set_planned_trajectory(ego_trajectory)

    sumo_sim.simulate_step()

sumo_sim.stop()
scenario = sumo_sim.commonroad_scenarios_all_time_steps()
plt.figure()
draw_object(scenario)
plt.autoscale()
plt.axis('equal')
plt.show(block=True)
print("Creating video")
create_video(sumo_sim, conf.video_start, conf.video_end, output_folder)
print("Video created")
