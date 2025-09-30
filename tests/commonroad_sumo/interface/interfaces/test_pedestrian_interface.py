import numpy as np
from commonroad.geometry.shape import Circle
from commonroad.scenario.obstacle import DynamicObstacle, ObstacleType
from commonroad.scenario.state import InitialState

from commonroad_sumo.backend import MockSumoSimulationBackend
from commonroad_sumo.interface.id_mapper import IdMapper
from commonroad_sumo.interface.interfaces.pedestrian_interface import (
    PedestrianInterface,
)

from tests.common.integration_helper import temp_base_sumo_simulation_backend


def test_fetch_new_from_sumo_simulation_fetches_new_pedestrians_from_sumo():
    with temp_base_sumo_simulation_backend() as backend:
        id_mapper = IdMapper()
        pedestrian_interface = PedestrianInterface(backend, id_mapper)

        pedestrians = [("person1", "E6"), ("person2", "E5")]

        for pedestrian_id, edge_id in pedestrians:
            backend.add_person(pedestrian_id, edge_id)
            backend.move_person(pedestrian_id, 0.0, 0.0, 0.0)

        backend.simulation_step()
        pedestrian_interface.simulate_step()

        new_pedestrians = pedestrian_interface.fetch_new_from_sumo_simulation()
        assert len(new_pedestrians) == len(pedestrians)
        for pedestrian in new_pedestrians:
            assert isinstance(pedestrian, DynamicObstacle)
            assert pedestrian.obstacle_type is ObstacleType.PEDESTRIAN


def test_sync_to_sumo_simulation_adds_new_pedestrian_to_sumo_simulation():
    with temp_base_sumo_simulation_backend() as backend:
        id_mapper = IdMapper()
        pedestrian_interface = PedestrianInterface(backend, id_mapper)

        pedestrian = DynamicObstacle(
            obstacle_id=1234,
            obstacle_type=ObstacleType.PEDESTRIAN,
            obstacle_shape=Circle(1.0),
            initial_state=InitialState(
                time_step=0,
                position=np.array([0.0, 0.0]),
                orientation=0.0,
                velocity=0.0,
                acceleration=0.0,
            ),
        )

        assert len(backend.get_person_ids()) == 0

        assert pedestrian_interface.sync_to_sumo_simulation(pedestrian)
        backend.simulation_step()
        pedestrian_interface.simulate_step()

        assert len(backend.get_person_ids()) == 1

        pedestrian_interface = PedestrianInterface(backend, id_mapper)


def test_sync_from_and_to_sumo_simulation_correctly_constructs_trajectory():
    with temp_base_sumo_simulation_backend() as backend:
        id_mapper = IdMapper()
        pedestrian_interface = PedestrianInterface(backend, id_mapper)

        pedestrian = DynamicObstacle(
            obstacle_id=1234,
            obstacle_type=ObstacleType.PEDESTRIAN,
            obstacle_shape=Circle(1.0),
            initial_state=InitialState(
                time_step=0,
                position=np.array([0.0, 0.0]),
                orientation=0.0,
                velocity=0.0,
                acceleration=0.0,
            ),
        )

        pedestrian_interface.sync_to_sumo_simulation(pedestrian)

        backend.simulation_step()
        pedestrian_interface.simulate_step()

        for i in range(0, 10):
            assert pedestrian_interface.sync_from_sumo_simulation(pedestrian)
            assert pedestrian.prediction is not None
            # deliberatly don't step the backend forward, because then the pedestrians might vanish
            pedestrian_interface.simulate_step()


def test_fetch_new_from_sumo_simulation_does_not_fetch_the_same_pedestrians_on_subsequent_calls():
    backend = MockSumoSimulationBackend()
    id_mapper = IdMapper()
    pedestrian_interface = PedestrianInterface(backend, id_mapper)

    pedestrians = [("person1", "E6"), ("person2", "E5")]

    for pedestrian_id, edge_id in pedestrians:
        backend.add_person(pedestrian_id, edge_id)
        backend.move_person(pedestrian_id, 0.0, 0.0, 0.0)
        backend.set_person_speed(pedestrian_id, 1.0)
        backend.set_person_shape(pedestrian_id, 1.0)

    new_pedestrians = pedestrian_interface.fetch_new_from_sumo_simulation()
    assert len(new_pedestrians) == len(pedestrians)

    new_pedestrians = pedestrian_interface.fetch_new_from_sumo_simulation()
    assert len(new_pedestrians) == 0

    backend.simulation_step()
    pedestrian_interface.simulate_step()

    new_pedestrians = pedestrian_interface.fetch_new_from_sumo_simulation()
    assert len(new_pedestrians) == 0
