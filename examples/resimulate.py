import logging

from commonroad.common.file_reader import CommonRoadFileReader

from commonroad_sumo import NonInteractiveSumoSimulation, SumoTrafficGenerationMode
from commonroad_sumo.backend.sumo_simulation_backend import (
    TraciSumoSimulationBackend,
)

logging.basicConfig(level=logging.DEBUG)

scenario, _ = CommonRoadFileReader(
    "../cr-ots-interface/resources/mona/C-DEU_MONAEast-2_1_T-299.xml"
).open()


safe_non_interactive_simulation = NonInteractiveSumoSimulation.from_scenario(
    scenario,
    SumoTrafficGenerationMode.SAFE_RESIMULATION,
    simulation_backend=TraciSumoSimulationBackend(),
)
safe_simulated_scenario = safe_non_interactive_simulation.run(simulation_steps=200)
safe_simulated_scenario.write_to_file("/tmp/safe.cr.xml")
