import logging

from commonroad.common.file_reader import CommonRoadFileReader

from commonroad_sumo import (
    NonInteractiveSumoSimulation,
    SumoTrafficGenerationMode,
    TraciSumoSimulationBackend,
)

# Modify those values to fit your setup

logging.basicConfig(level=logging.DEBUG)

# scenario_path = "../cr-ots-interface/resources/mona/C-DEU_MONAEast-2_1_T-299.xml"
scenario_path = (
    "../scenario-factory/tests/resources/cr_scenarios/ESP_Toledo-7_5_T-1.xml"
)

scenario, _ = CommonRoadFileReader(scenario_path).open()


simulation_backend = TraciSumoSimulationBackend()
non_interactive_simulation = NonInteractiveSumoSimulation.from_file(
    scenario_path,
    SumoTrafficGenerationMode.SAFE_RESIMULATION,
    simulation_backend=simulation_backend,
)
simulation_result = non_interactive_simulation.run(simulation_steps=1000)
