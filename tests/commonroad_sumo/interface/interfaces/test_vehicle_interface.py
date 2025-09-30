import numpy as np
import pytest
from commonroad.geometry.shape import Rectangle
from commonroad.prediction.prediction import Trajectory, TrajectoryPrediction
from commonroad.scenario.obstacle import DynamicObstacle, ObstacleType
from commonroad.scenario.state import InitialState, PMState, SignalState

from commonroad_sumo.backend import MockSumoSimulationBackend
from commonroad_sumo.backend.types import SumoSignalState, SumoVehicleClass
from commonroad_sumo.errors import SumoInterfaceError
from commonroad_sumo.interface.driving_model_parameters_provider import (
    StaticDrivingModelParametersProvider,
)
from commonroad_sumo.interface.id_mapper import IdMapper
from commonroad_sumo.interface.interfaces import VehicleInterface

from tests.common.integration_helper import temp_base_sumo_simulation_backend


def test_synced_vehicle_should_be_registered_in_id_mapper_and_sumo_simulation_backend_should_return_synced_vehicle():
    with temp_base_sumo_simulation_backend() as backend:
        id_mapper = IdMapper()
        vehicle_interface = VehicleInterface(backend, id_mapper)

        orig_orientation = 72.6
        orig_velocity = 3.2
        obstacle_id = 1

        obstacle_shape = Rectangle(2.0, 1.0)
        initial_state = PMState(
            position=np.array([4.0, 6.0]), velocity=3.0, time_step=1, velocity_y=4.0
        )
        trajectory = Trajectory(initial_time_step=1, state_list=[initial_state])
        prediction = TrajectoryPrediction(trajectory, obstacle_shape)
        vehicle = DynamicObstacle(
            obstacle_id,
            ObstacleType.CAR,
            obstacle_shape,
            InitialState(
                time_step=0,
                position=np.array([3.0, 7.0]),
                orientation=orig_orientation,
                velocity=orig_velocity,
            ),
            prediction,
            signal_series=[
                SignalState(
                    horn=True, indicator_left=False, indicator_right=True, time_step=0
                )
            ],
        )

        assert vehicle_interface.sync_to_sumo_simulation(vehicle)

        sumo_id = id_mapper.cr2sumo(obstacle_id)
        assert sumo_id is not None

        backend.simulation_step()
        vehicle_interface.simulate_step()

        vehicle_ids = backend.get_vehicle_ids()
        assert sumo_id in vehicle_ids

        assert vehicle_interface.sync_to_sumo_simulation(vehicle)


def test_vehicle_interface_should_only_fetch_new_vehicles_from_sumo_simulation():
    with temp_base_sumo_simulation_backend() as backend:
        id_mapper = IdMapper()
        vehicle_interface = VehicleInterface(backend, id_mapper)
        vehicles = {
            "vehicle1": ("passenger", 1.0, 4.5, 30),
            "vehicle2": ("bicycle", 7.3, 8.9, 50),
        }

        for vehicle_id, vehicle in vehicles.items():
            backend.add_vehicle(vehicle_id, vehicle[0])
            backend.move_vehicle(vehicle_id, vehicle[1], vehicle[2], vehicle[3])

        backend.simulation_step()
        vehicle_interface.simulate_step()

        new_vehicles = vehicle_interface.fetch_new_from_sumo_simulation()
        assert len(new_vehicles) == len(vehicles)

        for vehicle in new_vehicles:
            # Check that we can perform the reverse mapping of the CommonRoad ID back to the given SUMO ID
            sumo_id = id_mapper.cr2sumo(vehicle.obstacle_id)
            assert sumo_id is not None
            assert vehicle.initial_signal_state is not None

        backend.simulation_step()
        vehicle_interface.simulate_step()
        # A subsequent call to fetch_new_... should not return the vehicles, that were already returned
        assert len(vehicle_interface.fetch_new_from_sumo_simulation()) == 0


def test_vehicle_interface_fetches_new_ego_vehicle_from_sumo_simulation():
    backend = MockSumoSimulationBackend()
    id_mapper = IdMapper()
    vehicle_interface = VehicleInterface(backend, id_mapper)

    ego_vehicle_cr_id = 458
    ego_vehicle_sumo_id = str(ego_vehicle_cr_id)
    backend.add_vehicle(ego_vehicle_sumo_id, "passenger")
    backend.move_vehicle(ego_vehicle_sumo_id, 4.2, 5.7, -7.4)
    backend.set_vehicle_shape(ego_vehicle_sumo_id, 3.0, 2.0)
    backend.set_vehicle_speed(ego_vehicle_sumo_id, 0.0)
    backend.set_vehicle_signals(ego_vehicle_sumo_id, SumoSignalState())

    new_vehicles = vehicle_interface.fetch_new_from_sumo_simulation()
    assert len(new_vehicles) == 1
    assert new_vehicles[0].obstacle_id == id_mapper.sumo2cr(ego_vehicle_sumo_id)


def test_vehicle_interface_correctly_collects_states_of_vehicle_from_sumo_simulation():
    backend = MockSumoSimulationBackend()
    id_mapper = IdMapper()
    vehicle_interface = VehicleInterface(backend, id_mapper)

    vehicle_id = "vehicle4"
    pos = (0.0, 0.0)
    orientation = -1.4
    backend.add_vehicle(vehicle_id, "passenger")
    backend.move_vehicle(vehicle_id, pos[0], pos[1], orientation)
    backend.set_vehicle_shape(vehicle_id, 3.0, 2.0)
    backend.set_vehicle_speed(vehicle_id, 0.0)
    backend.set_vehicle_signals(vehicle_id, SumoSignalState())

    vehicle = vehicle_interface.fetch_new_from_sumo_simulation()[0]
    backend.simulation_step()
    vehicle_interface.simulate_step()

    for i in range(0, 50):
        backend.move_vehicle(vehicle_id, pos[0], pos[1], orientation)

        assert vehicle_interface.sync_from_sumo_simulation(vehicle)

        assert vehicle.state_at_time(i) is not None

        backend.simulation_step()
        vehicle_interface.simulate_step()
        pos = (pos[0] + 1, pos[1] + 1)


def test_vehicle_interface_fails_to_sync_non_existent_vehicle_from_sumo_simulation():
    backend = MockSumoSimulationBackend()
    id_mapper = IdMapper()
    vehicle_interface = VehicleInterface(backend, id_mapper)
    vehicle = DynamicObstacle(
        obstacle_id=100,
        obstacle_type=ObstacleType.CAR,
        initial_state=InitialState(
            time_step=0, position=np.array([0.0, 0.0]), orientation=0.0
        ),
        obstacle_shape=Rectangle(2.0, 2.0),
    )

    with pytest.raises(SumoInterfaceError):
        vehicle_interface.sync_from_sumo_simulation(vehicle)


def test_sync_from_sumo_simulation_correctly_constrcuts_trajectory():
    backend = MockSumoSimulationBackend()
    id_mapper = IdMapper()
    vehicle_interface = VehicleInterface(backend, id_mapper)

    vehicle_id = "vehicle1"
    backend.add_vehicle(vehicle_id, vehicle_class="passenger")
    backend.move_vehicle(vehicle_id, 0.0, 0.0, 0.0)
    backend.set_vehicle_shape(vehicle_id, 3.0, 2.0)
    backend.set_vehicle_speed(vehicle_id, 0.0)
    backend.set_vehicle_signals(vehicle_id, SumoSignalState())

    vehicle = vehicle_interface.fetch_new_from_sumo_simulation()[0]
    vehicle_interface.simulate_step()

    for i in range(0, 10):
        backend.move_vehicle(vehicle_id, float(i), float(i), float(i))

        assert vehicle_interface.sync_from_sumo_simulation(vehicle)
        assert vehicle.prediction is not None
        assert isinstance(vehicle.prediction, TrajectoryPrediction)
        assert len(vehicle.prediction.trajectory.state_list) == i + 1
        state = vehicle.state_at_time(i + 1)
        assert state is not None
        vehicle_interface.simulate_step()


def test_fetch_new_from_sumo_recalibrates_driving_model():
    backend = MockSumoSimulationBackend()
    id_mapper = IdMapper()
    driving_model_parameters_provider = StaticDrivingModelParametersProvider()
    vehicle_interface = VehicleInterface(
        backend, id_mapper, driving_model_parameters_provider
    )

    vehicle_id = "vehicle1"
    backend.add_vehicle(vehicle_id, SumoVehicleClass.PASSENGER)
    backend.move_vehicle(vehicle_id, 0.0, 0.0, 0.0)
    backend.set_vehicle_shape(vehicle_id, 3.0, 2.0)
    backend.set_vehicle_speed(vehicle_id, 1.0)
    backend.set_vehicle_signals(vehicle_id, SumoSignalState())

    vehicle_interface.fetch_new_from_sumo_simulation()
    assert backend.get_vehicle_max_speed(
        vehicle_id
    ) == driving_model_parameters_provider.get_max_speed(ObstacleType.CAR)
