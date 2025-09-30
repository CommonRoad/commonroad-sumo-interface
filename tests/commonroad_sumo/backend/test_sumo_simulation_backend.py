from commonroad_sumo.backend.sumo_simulation_backend import (
    SumoSimulationBackendConfiguration,
)
from commonroad_sumo.backend.types import (
    SumoAutomaticRouting,
    SumoDriverState,
    SumoGlosa,
    SumoJunctionModel,
    SumoLaneChangeMode,
    SumoLaneChangeModel,
    SumoLaneChangeReasonConfig,
    SumoVehicleClass,
)

from tests.common.integration_helper import temp_base_sumo_simulation_backend


def test_vehicle_can_be_retrived_after_being_added_but_not_anymore_after_being_removed():
    with temp_base_sumo_simulation_backend() as backend:
        vehicle_id = "vehicle45"

        orig_x = 3.4
        orig_y = -8.5
        orig_angle = 31
        backend.add_vehicle(vehicle_id, SumoVehicleClass.BICYCLE)
        backend.move_vehicle(vehicle_id, orig_x, orig_y, orig_angle)
        backend.simulation_step()
        vehicles = backend.get_vehicle_ids()
        assert vehicle_id in vehicles

        assert isinstance(backend.get_vehicle_angle(vehicle_id), float)
        x, y = backend.get_vehicle_position(vehicle_id)
        assert isinstance(x, float)
        assert isinstance(y, float)
        assert isinstance(backend.get_vehicle_class(vehicle_id), SumoVehicleClass)
        assert isinstance(backend.get_vehicle_shape(vehicle_id), tuple)
        assert isinstance(backend.get_vehicle_speed(vehicle_id), float)

        backend.remove_vehicle(vehicle_id)
        backend.simulation_step()
        vehicles = backend.get_vehicle_ids()
        assert vehicle_id not in vehicles


def test_vehicle_shape_can_be_set_and_retrived():
    with temp_base_sumo_simulation_backend() as backend:
        vehicle_id = "vehicle45"
        orig_x = 3.4
        orig_y = -8.5
        orig_angle = 31
        backend.add_vehicle(vehicle_id, SumoVehicleClass.BICYCLE)
        backend.move_vehicle(vehicle_id, orig_x, orig_y, orig_angle)
        orig_length = 3.4
        orig_width = 9.0
        backend.set_vehicle_shape(vehicle_id, orig_length, orig_width)
        length, width = backend.get_vehicle_shape(vehicle_id)
        assert length == orig_length
        assert width == orig_width


def test_person_can_be_retrived_after_being_added_but_not_anymore_after_being_removed():
    with temp_base_sumo_simulation_backend() as backend:
        orig_x = 5.7
        orig_y = 90.8
        orig_angle = -57

        person_id = "person3"
        backend.add_person(person_id, ":J6_0")
        backend.move_person(person_id, orig_x, orig_y, orig_angle)
        backend.simulation_step()
        persons = backend.get_person_ids()
        assert person_id in persons

        assert isinstance(backend.get_person_acceleration(person_id), float)
        assert isinstance(backend.get_person_angle(person_id), float)
        x, y = backend.get_person_position(person_id)
        assert isinstance(x, float)
        assert isinstance(y, float)
        assert isinstance(backend.get_person_shape(person_id), float)
        assert isinstance(backend.get_person_speed(person_id), float)

        backend.remove_person(person_id)
        backend.simulation_step()
        persons = backend.get_person_ids()
        assert person_id not in persons


def test_person_shape_can_be_set_and_retrived():
    with temp_base_sumo_simulation_backend() as backend:
        person_id = "person9"
        orig_x = 3.4
        orig_y = -8.5
        orig_angle = 31
        backend.add_person(person_id, ":J6_0")
        backend.move_person(person_id, orig_x, orig_y, orig_angle)
        orig_length = 3.4
        backend.set_person_shape(person_id, orig_length)
        length = backend.get_person_shape(person_id)
        assert length == orig_length

        backend.stop()


def test_vehicle_no_signal_is_set_for_moving_vehicle():
    with temp_base_sumo_simulation_backend() as backend:
        backend.add_vehicle("vehicle1", SumoVehicleClass.PASSENGER)
        backend.set_vehicle_speed("vehicle1", 5.0)

        backend.simulation_step()
        backend.simulation_step()

        signal_state = backend.get_vehicle_signals("vehicle1")
        assert signal_state.to_sumo_bitset() == 0


def test_vehicle_braking_signal_is_set_if_vehicle_is_braking():
    with temp_base_sumo_simulation_backend() as backend:
        backend.add_vehicle("vehicle1", SumoVehicleClass.PASSENGER)
        backend.set_vehicle_speed("vehicle1", 5.0)
        backend.set_vehicle_acceleration("vehicle1", 0.0)
        backend.set_vehicle_deceleration("vehicle1", 1.0)

        backend.simulation_step()
        backend.simulation_step()

        signal_state = backend.get_vehicle_signals("vehicle1")
        assert signal_state.brake_light
        # Assert that no other signals are set
        assert signal_state.to_sumo_bitset() == 8


def test_vehicle_driver_state_can_be_configured_and_queried():
    simulation_configuration = SumoSimulationBackendConfiguration(
        dt=1.0, delta_steps=1.0, lateral_resolution=1.0, driver_state=True
    )
    driver_state = SumoDriverState(
        awerness=0.95,
        error_time_scale_coefficient=83.0,
        error_noice_intensity_coefficient=0.25,
        speed_difference_error_coefficient=0.05,
        headway_error_coefficient=0.2,
    )
    with temp_base_sumo_simulation_backend(simulation_configuration) as backend:
        vehicle_id = "vehicle1"
        backend.add_vehicle(vehicle_id, SumoVehicleClass.MOTORCYCLE)
        assert backend.has_vehicle_driver_state(vehicle_id)
        assert backend.get_vehicle_driver_state(vehicle_id) != driver_state
        backend.simulation_step()
        backend.set_vehicle_driver_state(vehicle_id, driver_state)
        backend.simulation_step()
        assert backend.get_vehicle_driver_state(vehicle_id) == driver_state


def test_vehicle_lane_change_mode_can_be_configured_and_queried():
    lane_change_mode = SumoLaneChangeMode(
        strategic=SumoLaneChangeReasonConfig.DISABLE,
        cooperative=SumoLaneChangeReasonConfig.RESPECT_TRACI,
        speed_gain=SumoLaneChangeReasonConfig.OVERRIDE_TRACI,
        obligation=SumoLaneChangeReasonConfig.DISABLE,
    )
    with temp_base_sumo_simulation_backend() as backend:
        vehicle_id = "vehicle1"
        backend.add_vehicle(vehicle_id, SumoVehicleClass.TRUCK)
        assert backend.get_vehicle_lane_change_mode(vehicle_id) != lane_change_mode
        backend.set_vehicle_lane_change_mode(vehicle_id, lane_change_mode)
        backend.simulation_step()
        assert backend.get_vehicle_lane_change_mode(vehicle_id) == lane_change_mode


def test_vehicle_lane_change_model_can_be_configured_and_queried():
    lane_change_model = SumoLaneChangeModel(
        strategic=15.5, cooperative=13.0, speed_gain=0.1, keep_right=56.0, sigma=0.5
    )
    with temp_base_sumo_simulation_backend() as backend:
        vehicle_id = "vehicle1"
        backend.add_vehicle(vehicle_id, SumoVehicleClass.PASSENGER)
        assert backend.get_vehicle_lane_change_model(vehicle_id) != lane_change_model
        backend.set_vehicle_lane_change_model(vehicle_id, lane_change_model)
        backend.simulation_step()
        assert backend.get_vehicle_lane_change_model(vehicle_id) == lane_change_model


def test_vehicle_type_junction_model_can_be_configured_and_queried():
    junction_model = SumoJunctionModel(
        crossing_gap=5.6,
        ignore_keep_clear_time=0.9,
        drive_after_red_time=1.5,
        drive_after_yellow_time=1.4,
        drive_red_speed=800,
        ignore_foe_prob=0.87,
        ignore_foe_speed=0.1,
        ignore_junction_foe_prob=0.3,
        sigma_minor=3.4,
    )
    with temp_base_sumo_simulation_backend() as backend:
        vehicle_id = "vehicle1"
        backend.add_vehicle(vehicle_id, SumoVehicleClass.TRUCK)
        vehicle_type = backend.get_vehicle_type(vehicle_id)
        assert backend.get_vehicle_type_junction_model(vehicle_type) != junction_model
        backend.set_vehicle_type_junction_model(vehicle_type, junction_model)
        backend.simulation_step()
        assert backend.get_vehicle_type_junction_model(vehicle_type) == junction_model


def test_vehicle_glosa_can_be_configured_and_queried():
    simulation_configuration = SumoSimulationBackendConfiguration(
        dt=1.0, delta_steps=1.0, lateral_resolution=1.0, glosa=True
    )
    glosa_configuration = SumoGlosa(range=43.5, min_speed=1.0, max_speed_factor=2.3)
    with temp_base_sumo_simulation_backend(simulation_configuration) as backend:
        vehicle_id = "vehicle1"
        backend.add_vehicle(vehicle_id, SumoVehicleClass.PASSENGER)
        vehicle_type = backend.get_vehicle_type(vehicle_id)
        assert backend.get_vehicle_type_glosa(vehicle_type) != glosa_configuration
        backend.set_vehicle_type_glosa(vehicle_type, glosa_configuration)
        backend.simulation_step()
        assert backend.get_vehicle_type_glosa(vehicle_type) == glosa_configuration


def test_vehicle_automatic_routing_can_be_configured_and_queried():
    simulation_configuration = SumoSimulationBackendConfiguration(
        dt=1.0, delta_steps=1.0, lateral_resolution=1.0, automatic_routing=True
    )
    reroute_config = SumoAutomaticRouting(period=3)
    with temp_base_sumo_simulation_backend(simulation_configuration) as backend:
        vehicle_id = "vehicle1"
        backend.add_vehicle(vehicle_id, SumoVehicleClass.PASSENGER)
        assert backend.get_vehicle_automatic_routing(vehicle_id) != reroute_config
        backend.set_vehicle_automatic_routing(vehicle_id, reroute_config)
        backend.simulation_step()
        assert backend.get_vehicle_automatic_routing(vehicle_id) == reroute_config
