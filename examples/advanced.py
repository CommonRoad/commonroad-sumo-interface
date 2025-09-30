from pathlib import Path

from commonroad.common.file_reader import CommonRoadFileReader

from commonroad_sumo.interface.sumo_simulation import SumoSimulation
from commonroad_sumo.interface.sumo_simulation_backend import (
    GuiSumoSimulationBackend,
    SumoSimulationBackendConfiguration,
)
from commonroad_sumo.scenario.scenario_wrapper import ScenarioWrapper

# from commonroad_sumo.visualization.video import create_video

# Adjust base_path and scenario name accordingly. In case your CommonRoad scenario and SUMO configuration are not placed in the directory, you can directly adjust commonroad_scenario_path and sumo_config_path
base_path = Path("<>")
scenario_name = "example"

commonroad_scenario_path = base_path / scenario_name / f"{scenario_name}.xml"
sumo_config_path = base_path / scenario_name / f"{scenario_name}.sumo.cfg"

# Load the CommonRoad scenario, but skip the planning problem
scenario, _ = CommonRoadFileReader(str(commonroad_scenario_path)).open()

# Create a backend for the simulation, using sumo-gui
# In case a headless simulation should be used, this part can be skipped
simulation_config = SumoSimulationBackendConfiguration(
    dt=scenario.dt, delta_steps=1.0, lateral_resolution=1.0
)
simulation_backend = GuiSumoSimulationBackend(simulation_config, sumo_config_path)

# Manually construct a ScenarioWrapper for the scenario and the SUMO configuration
scenario_wrapper = ScenarioWrapper()
scenario_wrapper.sumo_cfg_file = str(sumo_config_path)
scenario_wrapper.initial_scenario = scenario
# Create a SumoSimulation based on the backend we provided
sumo_simulation = SumoSimulation(simulation_backend)
# Initialize and start the simulation for the scenario
sumo_simulation.initialize(None, scenario_wrapper)

for i in range(0, 100):
    for obstacle in scenario.dynamic_obstacles:
        if obstacle.state_at_time(i) is not None:
            sumo_simulation.sync_to_sumo_simulation(obstacle)
        else:
            sumo_simulation.sync_from_sumo_simulation(obstacle)

    for traffic_light in scenario.lanelet_network.traffic_lights:
        sumo_simulation.sync_to_sumo_simulation(traffic_light)

    sumo_simulation.simulate_step()

# Creates a resulting video of the simulation, comment in if a video should be generated
# create_video(scenario, "/tmp")
