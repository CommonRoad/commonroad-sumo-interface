import pytest
from commonroad.scenario.scenario import Scenario

from commonroad_sumo import NonInteractiveSumoSimulation, SumoTrafficGenerationMode

from tests.resources import ResourceType


class TestNonInteractiveSumoSimulation:
    """Tests the conversion from a CommonRoad map to a SUMO .net.xml file"""

    @pytest.mark.parametrize(
        "scenario_name, tls",
        [
            ["USA_Peach-3_3_T-1", []],
            # TODO: https://gitlab.lrz.de/cps/sumo-interface/-/issues/31
            # ["DEU_garching-1_1", [270]],
            # ["DEU_garching-1_2", []],
            # ["ZAM_intersectandcrossing-1_0", [56]],
            ["ZAM_merging-1_1", [107]],
            ["USA_urban_1", [105]],
            ["DEU_AAH-1_8007_T-1", [154]],
            ["DEU_Muc-13_1_T-1", [257, 253]],
            ["BEL_Putte-10_1_T-1", []],
            # ["BEL_Putte-1_3_T-1", [6077]],
            ["DEU_BadEssen-1_6_T-1", [23452]],
            ["DEU_Hennigsdorf-18_2_T-1", []],
            ["DEU_Hennigsdorf-9_3_T-1", []],
            ["DEU_Moelln-12_1_T-1", []],
            ["ESP_Inca-3_2_T-1", []],
            ["USA_US101-3_1_T-1", []],
            ["ZAM_Zip-1_54_T-1", []],
        ],
    )
    @pytest.mark.parametrize(
        "traffic_generation_mode",
        [
            SumoTrafficGenerationMode.RANDOM,
            SumoTrafficGenerationMode.RANDOM_TRIPS,
            SumoTrafficGenerationMode.DEMAND,
        ],
    )
    def test_cr2sumo_with_random_traffic_generation(
        self,
        scenario_name: str,
        tls: list[int],
        traffic_generation_mode: SumoTrafficGenerationMode,
    ):
        scenario_path = ResourceType.COMMONROAD_MAP.get_scenario_path(scenario_name)
        non_interactive_simulation = NonInteractiveSumoSimulation.from_file(
            scenario_path, traffic_generation_mode
        )
        simulation_result = non_interactive_simulation.run(simulation_steps=300)

        assert isinstance(simulation_result.scenario, Scenario)
