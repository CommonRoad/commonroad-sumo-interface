import numpy as np
import pytest
import traci
from commonroad.scenario.obstacle import DynamicObstacle, ObstacleType, Rectangle
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.state import InitialState

from commonroad_sumo.backend import Collision, MockSumoSimulationBackend, SumoSpeedMode
from commonroad_sumo.backend.types import SumoSignalState, SumoVehicleClass
from commonroad_sumo.errors import SumoInterfaceError
from commonroad_sumo.interface.id_mapper import IdMapper
from commonroad_sumo.interface.sumo_simulation_interface import (
    CollisionEvent,
    SumoSimulationInterface,
)

from tests.common.integration_helper import temp_base_sumo_simulation_backend


def test_fetch_new_from_sumo_simulation_fetchs_pedestrians_and_vehicles():
    backend = MockSumoSimulationBackend()
    id_mapper = IdMapper()
    scenario = Scenario(1.0)

    interface = SumoSimulationInterface(backend, id_mapper, scenario)

    backend.add_vehicle("vehicle1", "passenger")
    backend.move_vehicle("vehicle1", 0.0, 0.0, 0.0)
    backend.set_vehicle_speed("vehicle1", 2.0)
    backend.set_vehicle_shape("vehicle1", 2.0, 3.0)
    backend.set_vehicle_signals("vehicle1", SumoSignalState())
    backend.add_person("person1", "foo")
    backend.move_person("person1", 0.0, 0.0, 0.0)
    backend.set_person_shape("person1", 2.0)

    new_obstacles = interface.fetch_new_from_sumo_simulation()
    assert len(new_obstacles) == 2


def test_sync_from_sumo_simulation_fails_for_invalid_objects():
    backend = MockSumoSimulationBackend()
    id_mapper = IdMapper()
    scenario = Scenario(1.0)

    interface = SumoSimulationInterface(backend, id_mapper, scenario)

    with pytest.raises(SumoInterfaceError):
        interface.sync_from_sumo_simulation(1)

    with pytest.raises(SumoInterfaceError):
        interface.sync_from_sumo_simulation("foo")


def test_sync_to_sumo_simulation_fails_for_invalid_objects():
    backend = MockSumoSimulationBackend()
    id_mapper = IdMapper()
    scenario = Scenario(1.0)

    interface = SumoSimulationInterface(backend, id_mapper, scenario)

    with pytest.raises(SumoInterfaceError):
        interface.sync_to_sumo_simulation(-1)

    with pytest.raises(SumoInterfaceError):
        interface.sync_to_sumo_simulation("bar")


def test_sync_to_sumo_simulation_syncs_vehicle_to_sumo():
    backend = MockSumoSimulationBackend()
    id_mapper = IdMapper()
    scenario = Scenario(1.0)

    interface = SumoSimulationInterface(backend, id_mapper, scenario)

    vehicle = DynamicObstacle(
        obstacle_id=1234,
        obstacle_type=ObstacleType.CAR,
        initial_state=InitialState(
            time_step=0, position=np.array([0.0, 0.0]), orientation=0.0
        ),
        obstacle_shape=Rectangle(2.0, 1.0),
    )

    assert len(backend.get_vehicle_ids()) == 0
    assert interface.sync_to_sumo_simulation(vehicle)
    interface.simulate_step()
    assert len(backend.get_vehicle_ids()) == 1


def test_sync_to_sumo_simulation_syncs_pedestrian_to_sumo():
    backend = MockSumoSimulationBackend()
    backend._lane_domain._setCmd(traci.constants.LANE_EDGE_ID, "foo", "", "edge1")
    backend._lane_domain._setCmd(traci.constants.LANE_ALLOWED, "foo", "", ())
    id_mapper = IdMapper()
    scenario = Scenario(1.0)

    interface = SumoSimulationInterface(backend, id_mapper, scenario)

    pedestrian = DynamicObstacle(
        obstacle_id=1234,
        obstacle_type=ObstacleType.PEDESTRIAN,
        initial_state=InitialState(
            time_step=0, position=np.array([0.0, 0.0]), orientation=0.0
        ),
        obstacle_shape=Rectangle(2.0, 1.0),
    )

    assert len(backend.get_person_ids()) == 0
    assert interface.sync_to_sumo_simulation(pedestrian)
    interface.simulate_step()
    assert len(backend.get_person_ids()) == 1


def test_sync_from_sumo_simulation_syncs_vehicle_from_sumo():
    backend = MockSumoSimulationBackend()
    id_mapper = IdMapper()
    scenario = Scenario(1.0)

    interface = SumoSimulationInterface(backend, id_mapper, scenario)

    backend.add_vehicle("vehicle1", SumoVehicleClass.PASSENGER)
    backend.move_vehicle("vehicle1", 0.0, 0.0, 0.0)
    backend.set_vehicle_speed("vehicle1", 2.0)
    backend.set_vehicle_shape("vehicle1", 2.0, 3.0)
    backend.set_vehicle_signals("vehicle1", SumoSignalState())

    vehicle = interface.fetch_new_from_sumo_simulation()[0]
    assert vehicle.obstacle_type == ObstacleType.CAR

    backend.simulation_step()
    interface.simulate_step()

    for i in range(0, 10):
        backend.move_vehicle("vehicle1", float(i), float(i), float(i))

        assert interface.sync_from_sumo_simulation(vehicle)
        assert len(vehicle.prediction.trajectory.state_list) == i + 1

        backend.simulation_step()
        interface.simulate_step()


def test_sync_from_sumo_simulation_syncs_pedestrian_from_sumo():
    backend = MockSumoSimulationBackend()
    backend._lane_domain._setCmd(traci.constants.LANE_ALLOWED, "foo", "", ())
    id_mapper = IdMapper()
    scenario = Scenario(1.0)

    interface = SumoSimulationInterface(backend, id_mapper, scenario)

    backend.add_person("person1", "foo")
    backend.move_person("person1", 0.0, 0.0, 0.0)
    backend.set_person_shape("person1", 2.0)

    pedestrian = interface.fetch_new_from_sumo_simulation()[0]
    assert pedestrian.obstacle_type == ObstacleType.PEDESTRIAN

    for i in range(0, 10):
        backend.move_person("person1", float(i), float(i), float(i))

        assert interface.sync_from_sumo_simulation(pedestrian)
        assert len(pedestrian.prediction.trajectory.state_list) == i + 1

        backend.simulation_step()
        interface.simulate_step()


def test_get_collision_events_returns_no_events_for_no_collisions():
    backend = MockSumoSimulationBackend()

    id_mapper = IdMapper()
    scenario = Scenario(1.0)
    interface = SumoSimulationInterface(backend, id_mapper, scenario)
    backend.get_collisions = lambda: tuple()

    collision_events = interface.get_collision_events()
    assert len(collision_events) == 0


def test_get_collision_events_returns_correct_event_for_one_collision():
    backend = MockSumoSimulationBackend()
    backend.add_vehicle("vehicle1", SumoVehicleClass.PASSENGER)
    backend.add_vehicle("vehicle2", SumoVehicleClass.PASSENGER)
    backend.get_collisions = lambda: (
        Collision(
            collider="vehicle1",
            collider_type="vehicle",
            victim="vehicle2",
            victim_type="vehicle",
            type="collision",
        ),
    )

    id_mapper = IdMapper()
    # Make sure that we "know" the vehicles already
    vehicle1_cr_id = id_mapper.new_cr_id_from_sumo_id("vehicle1")
    vehicle2_cr_id = id_mapper.new_cr_id_from_sumo_id("vehicle2")
    scenario = Scenario(0.1)
    interface = SumoSimulationInterface(backend, id_mapper, scenario)

    collision_events = interface.get_collision_events()
    assert len(collision_events) == 1
    collision_event = collision_events[0]
    assert collision_event.collider_id == vehicle1_cr_id
    assert collision_event.collision_type == CollisionEvent.CollisionType.REAR
    assert collision_event.victim_id == vehicle2_cr_id


def test_get_collision_events_returns_collision_event_for_real_collision_in_simulation():
    with temp_base_sumo_simulation_backend() as simulation_backend:
        id_mapper = IdMapper()
        id_mapper.new_cr_id_from_sumo_id("vehicle1")
        id_mapper.new_cr_id_from_sumo_id("vehicle2")
        scenario = Scenario(0.1)
        interface = SumoSimulationInterface(simulation_backend, id_mapper, scenario)

        simulation_backend.add_vehicle("vehicle1", SumoVehicleClass.PASSENGER)
        simulation_backend.move_vehicle("vehicle1", 60.0, 18.0, 0.0)
        simulation_backend.set_vehicle_speed("vehicle1", 2.0)
        simulation_backend.set_vehicle_speed_mode(
            "vehicle1", SumoSpeedMode(safe_speed=False)
        )

        simulation_backend.add_vehicle("vehicle2", SumoVehicleClass.PASSENGER)
        simulation_backend.move_vehicle("vehicle2", 60.0, 11.0, 0.0)
        simulation_backend.set_vehicle_speed("vehicle2", 5.0)
        simulation_backend.set_vehicle_speed_mode(
            "vehicle2", SumoSpeedMode(safe_speed=False)
        )

        collision_happend = False
        for i in range(0, 10):
            collision_events = interface.get_collision_events()
            if len(collision_events) > 0:
                collision_happend = True
                break
            simulation_backend.simulation_step()

        assert collision_happend
