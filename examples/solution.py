from commonroad.common.file_reader import CommonRoadFileReader

from commonroad_sumo import (
    NonInteractiveSumoSimulation,
    SumoTrafficGenerationMode,
    TraciSumoSimulationBackend,
)

scenario, _ = CommonRoadFileReader(
    "/home/beicekol/projects/work/uni/scenario-factory/resources/paper/DEU_AachenHeckstrasse-1_3115929_T-17428.xml"
).open()

print(hash(scenario.lanelet_network))
sim = NonInteractiveSumoSimulation.from_scenario(
    scenario,
    SumoTrafficGenerationMode.SAFE_RESIMULATION,
    simulation_backend=TraciSumoSimulationBackend(),
)
result = sim.run(simulation_steps=330)
result.write_to_file("/tmp/simulated.cr.xml")
