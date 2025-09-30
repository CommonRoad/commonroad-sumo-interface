import unittest
from typing import List

import numpy as np
import pytest
import traci
from commonroad.scenario.lanelet import Lanelet, LaneletNetwork
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.traffic_light import (
    TrafficLight,
    TrafficLightCycle,
    TrafficLightCycleElement,
    TrafficLightState,
)

from commonroad_sumo.backend import MockSumoSimulationBackend
from commonroad_sumo.interface.id_mapper import IdMapper
from commonroad_sumo.interface.interfaces.traffic_light_interface import (
    TlsProgram,
    TrafficlightInterface,
    cr_traffic_light_state_to_sumo_traffic_light_state,
    sumo_traffic_light_state_to_cr_traffic_light_state,
)


def test_traffic_light_state_conversion():
    for traffic_light_state in TrafficLightState:
        sumo_state = cr_traffic_light_state_to_sumo_traffic_light_state(
            traffic_light_state
        )
        assert (
            sumo_traffic_light_state_to_cr_traffic_light_state(sumo_state)
            == traffic_light_state
        )

    with pytest.raises(ValueError):
        cr_traffic_light_state_to_sumo_traffic_light_state("InvalidTrafficLightState")

    with pytest.raises(ValueError):
        sumo_traffic_light_state_to_cr_traffic_light_state("x")


def test_tls_program():
    # Use random integeres as traffic_light_ids, to verify that the order is kept internally and not mutated
    tls_program = TlsProgram("tls0", traffic_light_ids=[7, 3, -1])
    assert tls_program.as_sumo_state_string() == "ooo"
    tls_program.set_state(3, "g")
    assert tls_program.get_state(3) == "g"
    assert tls_program.as_sumo_state_string() == "ogo"
    tls_program.set_state(-1, "y")
    assert tls_program.get_state(-1) == "y"
    assert tls_program.as_sumo_state_string() == "ogy"


def test_traffic_light_interface_save_tls_program(mocker):
    traffic_light_interface = TrafficlightInterface(object(), object(), object())

    tls_program_0 = TlsProgram("tls0", [7, 3, -1, 2])
    tls_program_1 = TlsProgram("tls1", [4, 9])

    assert len(traffic_light_interface._programs) == 0
    traffic_light_interface._save_tls_program([7, 3, -1, 2], tls_program_0)
    assert len(traffic_light_interface._programs) == 1
    traffic_light_interface._save_tls_program([7, 3, -1, 2], tls_program_0)
    assert len(traffic_light_interface._programs) == 1

    traffic_light_interface._save_tls_program([4, 9], tls_program_1)
    assert len(traffic_light_interface._programs) == 2
    traffic_light_interface._save_tls_program([4, 9], tls_program_1)
    assert len(traffic_light_interface._programs) == 2


def test_fetch_new_from_sumo_simulation_fetches_no_new_traffic_light_if_no_tls_programs_exist():
    simulation_backend = MockSumoSimulationBackend()
    id_mapper = IdMapper()
    scenario = Scenario(dt=1.0)

    traffic_light_interface = TrafficlightInterface(
        simulation_backend, id_mapper, scenario
    )

    assert len(traffic_light_interface.fetch_new_from_sumo_simulation()) == 0


class TestTrafficLightInterface(unittest.TestCase):
    def setUp(self) -> None:
        self.tls_id = "tls1"
        traffic_light_ids = [100, 101, 102]
        lane_ids = ["lane1", "lane2", "lane3"]
        lanelet_ids = [200, 201, 202]
        self.traffic_lights: List[TrafficLight] = []

        self.simulation_backend = MockSumoSimulationBackend()
        id_mapper = IdMapper()
        scenario = Scenario(dt=1.0)

        lanelet_network = LaneletNetwork()

        # The CommonRoad traffic light is required so that a relationship between the lanelet and the traffic light exist
        for i, traffic_light_id in enumerate(traffic_light_ids):
            lanelet_id = lanelet_ids[i]
            lane_id = lane_ids[i]
            traffic_light = TrafficLight(
                traffic_light_id=traffic_light_id,
                position=np.array([0.0, 0.0]),
            )
            self.traffic_lights.append(traffic_light)
            # Construct a fake lanelet that is controlled by this traffic light
            lanelet = Lanelet(
                np.array([[0.0, 0.0], [5.0, 0.0]]),
                np.array([[0.0, 2.0], [5.0, 2.0]]),
                np.array([[0.0, 4.0], [5.0, 4.0]]),
                lanelet_id=lanelet_id,
            )
            lanelet_network.add_lanelet(lanelet)
            lanelet_network.add_traffic_light(traffic_light, {lanelet_id})
            # Populate the simulation backend with the TLS and Lane information
            self.simulation_backend._lane_domain._setCmd(
                traci.constants.LANE_EDGE_ID, lane_id, "", str(lanelet_id)
            )

        scenario.add_objects(lanelet_network)
        self.simulation_backend._traffic_light_domain._setCmd(
            traci.constants.TL_CONTROLLED_LINKS,
            self.tls_id,
            "",
            [[(lane_id, "foo", "bar")] for lane_id in lane_ids],
        )
        self.simulation_backend._traffic_light_domain._setCmd(
            traci.constants.TL_RED_YELLOW_GREEN_STATE, self.tls_id, "", "rgr"
        )

        self.traffic_light_interface = TrafficlightInterface(
            self.simulation_backend, id_mapper, scenario
        )

    def test_fetch_new_from_sumo_simulation_fetchs_all_traffic_lights_correctly(self):
        new_traffic_lights = (
            self.traffic_light_interface.fetch_new_from_sumo_simulation()
        )
        assert len(new_traffic_lights) == 3

        # Subsequent fetchs should not return any new, because we already have collected all 3
        new_traffic_lights = (
            self.traffic_light_interface.fetch_new_from_sumo_simulation()
        )

        assert len(new_traffic_lights) == 0

    def test_sync_from_sumo_simulation_fails_if_no_tls_program_exist_for_traffic_light(
        self,
    ):
        traffic_light = TrafficLight(
            traffic_light_id=1000, position=np.array([0.0, 0.0])
        )
        with pytest.raises(RuntimeError):
            self.traffic_light_interface.sync_from_sumo_simulation(traffic_light)

    def test_sync_from_sumo_simulation_correctly_syncs_the_traffic_light_cycle_from_sumo(
        self,
    ):
        self.simulation_backend._sumo_api.trafficlight._setCmd(
            traci.constants.TL_RED_YELLOW_GREEN_STATE, self.tls_id, "", "ggg"
        )

        for traffic_light in self.traffic_lights:
            assert self.traffic_light_interface.sync_from_sumo_simulation(traffic_light)
            assert traffic_light.traffic_light_cycle is not None
            assert traffic_light.traffic_light_cycle.cycle_elements is not None
            assert len(traffic_light.traffic_light_cycle.cycle_elements) == 1
            assert (
                traffic_light.traffic_light_cycle.cycle_elements[0].state
                == TrafficLightState.GREEN
            )
            assert traffic_light.traffic_light_cycle.cycle_elements[0].duration == 1

        for i in range(0, 5):
            self.traffic_light_interface.simulate_step()
            self.simulation_backend._sumo_api.trafficlight._setCmd(
                traci.constants.TL_RED_YELLOW_GREEN_STATE, self.tls_id, "", "rrr"
            )

            for traffic_light in self.traffic_lights:
                assert self.traffic_light_interface.sync_from_sumo_simulation(
                    traffic_light
                )
                assert traffic_light.traffic_light_cycle is not None
                assert traffic_light.traffic_light_cycle.cycle_elements is not None
                assert len(traffic_light.traffic_light_cycle.cycle_elements) == 2
                assert (
                    traffic_light.traffic_light_cycle.cycle_elements[1].state
                    == TrafficLightState.RED
                )
                assert (
                    traffic_light.traffic_light_cycle.cycle_elements[1].duration
                    == i + 1
                )

        for i in range(0, 5):
            self.traffic_light_interface.simulate_step()
            self.simulation_backend._sumo_api.trafficlight._setCmd(
                traci.constants.TL_RED_YELLOW_GREEN_STATE, self.tls_id, "", "ggg"
            )

            for traffic_light in self.traffic_lights:
                assert self.traffic_light_interface.sync_from_sumo_simulation(
                    traffic_light
                )
                assert traffic_light.traffic_light_cycle is not None
                assert traffic_light.traffic_light_cycle.cycle_elements is not None
                assert len(traffic_light.traffic_light_cycle.cycle_elements) == 3
                assert (
                    traffic_light.traffic_light_cycle.cycle_elements[2].state
                    == TrafficLightState.GREEN
                )
                assert (
                    traffic_light.traffic_light_cycle.cycle_elements[2].duration
                    == i + 1
                )

    def test_sync_to_sumo_simulation_correctly_syncs_traffic_light_state_to_sumo(self):
        self.simulation_backend._sumo_api.trafficlight._setCmd(
            traci.constants.TL_RED_YELLOW_GREEN_STATE, self.tls_id, "", "ooo"
        )

        traffic_light = self.traffic_lights[0]
        traffic_light.traffic_light_cycle = TrafficLightCycle(
            cycle_elements=[
                TrafficLightCycleElement(TrafficLightState.GREEN, duration=2),
                TrafficLightCycleElement(TrafficLightState.YELLOW, duration=1),
                TrafficLightCycleElement(TrafficLightState.RED, duration=2),
                TrafficLightCycleElement(TrafficLightState.RED_YELLOW, duration=1),
            ]
        )

        states = ["goo", "goo", "yoo", "roo", "roo", "uoo"] * 4

        for _, state in enumerate(states):
            self.traffic_light_interface.sync_to_sumo_simulation(traffic_light)
            self.traffic_light_interface.simulate_step()
            assert self.simulation_backend.get_traffic_light_state(self.tls_id) == state

    def test_sync_to_and_from_sumo_simulation_do_not_interfer(self):
        self.simulation_backend._sumo_api.trafficlight._setCmd(
            traci.constants.TL_RED_YELLOW_GREEN_STATE, self.tls_id, "", "ogo"
        )

        traffic_light0 = self.traffic_lights[0]
        traffic_light0.traffic_light_cycle = TrafficLightCycle(
            cycle_elements=[
                TrafficLightCycleElement(TrafficLightState.GREEN, duration=2),
                TrafficLightCycleElement(TrafficLightState.YELLOW, duration=1),
                TrafficLightCycleElement(TrafficLightState.RED, duration=2),
                TrafficLightCycleElement(TrafficLightState.RED_YELLOW, duration=1),
            ]
        )

        traffic_light1 = self.traffic_lights[1]

        states = ["ggo", "ggo", "ygo", "rgo", "rgo", "ugo"] * 4

        for i, state in enumerate(states):
            self.traffic_light_interface.sync_to_sumo_simulation(traffic_light0)
            self.traffic_light_interface.sync_from_sumo_simulation(traffic_light1)
            self.traffic_light_interface.simulate_step()
            assert self.simulation_backend.get_traffic_light_state(self.tls_id) == state

            assert traffic_light1.traffic_light_cycle is not None
            assert traffic_light1.traffic_light_cycle.cycle_elements is not None
            assert len(traffic_light1.traffic_light_cycle.cycle_elements) == 1
            assert (
                traffic_light1.traffic_light_cycle.cycle_elements[0].duration == i + 1
            )
            assert (
                traffic_light1.traffic_light_cycle.cycle_elements[0].state
                == TrafficLightState.GREEN
            )

    def test_sync_to_sumo_simulation_does_not_sync_if_no_cycle_is_definied(self):
        assert (
            self.traffic_light_interface.sync_to_sumo_simulation(self.traffic_lights[0])
            is False
        )

        self.traffic_lights[0].traffic_light_cycle = TrafficLightCycle(
            cycle_elements=[]
        )
        assert (
            self.traffic_light_interface.sync_to_sumo_simulation(self.traffic_lights[0])
            is False
        )

    def test_sync_to_sumo_simulation_fails_if_no_matching_tls_program_exists(self):
        traffic_light = TrafficLight(
            traffic_light_id=458970897890, position=np.array([0.0, 0.0])
        )
        with pytest.raises(RuntimeError):
            self.traffic_light_interface.sync_to_sumo_simulation(traffic_light)
