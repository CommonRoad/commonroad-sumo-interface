import pytest

from commonroad_sumo.backend import SumoSignalState, SumoSpeedMode
from commonroad_sumo.backend.types import (
    SumoLaneChangeMode,
    SumoLaneChangeModeRespect,
    SumoLaneChangeReasonConfig,
)


def test_speed_mode_conversion_to_and_from_sumo_bitmask():
    all_on_speed_mode = SumoSpeedMode(
        safe_speed=True,
        maximum_acceleration=True,
        maximum_deceleration=True,
        right_of_way_approach=True,
        red_light=True,
        right_of_way_inside=True,
    )
    assert all_on_speed_mode.to_sumo_bitset() == 31
    assert SumoSpeedMode.from_sumo_bitset(31) == all_on_speed_mode

    run_red_light_speed_mode = SumoSpeedMode(
        safe_speed=True,
        maximum_acceleration=True,
        maximum_deceleration=True,
        right_of_way_approach=False,
        red_light=False,
        right_of_way_inside=True,
    )
    assert run_red_light_speed_mode.to_sumo_bitset() == 7
    assert SumoSpeedMode.from_sumo_bitset(7) == run_red_light_speed_mode

    run_red_light_even_if_intersection_is_occupied_speed_mode = SumoSpeedMode(
        safe_speed=True,
        maximum_acceleration=True,
        maximum_deceleration=True,
        right_of_way_approach=False,
        red_light=False,
        right_of_way_inside=False,
    )

    assert (
        run_red_light_even_if_intersection_is_occupied_speed_mode.to_sumo_bitset() == 39
    )
    assert (
        SumoSpeedMode.from_sumo_bitset(39)
        == run_red_light_even_if_intersection_is_occupied_speed_mode
    )

    all_off_speed_mode = SumoSpeedMode(
        safe_speed=False,
        maximum_acceleration=False,
        maximum_deceleration=False,
        right_of_way_approach=False,
        red_light=False,
        right_of_way_inside=False,
    )
    assert all_off_speed_mode.to_sumo_bitset() == 32
    assert SumoSpeedMode.from_sumo_bitset(32) == all_off_speed_mode


def test_sumo_signal_state_conversion_to_and_from_bitmask_is_idempotent():
    for i in range(0, 2**13):
        signal_state = SumoSignalState.from_sumo_bitset(i)
        assert signal_state.to_sumo_bitset() == i


def test_sumo_lange_change_reason_config_rejects_invalid_bitset():
    with pytest.raises(ValueError):
        SumoLaneChangeReasonConfig.from_sumo_bitset(0b11)


def test_sumo_lane_change_mode_respect_conversion_is_idempotent():
    for i in range(0, 2**2):
        lange_change_mode_respect = SumoLaneChangeModeRespect.from_sumo_bitset(i)
        assert lange_change_mode_respect.to_sumo_bitset() == i


def test_sumo_lane_mode_conversion_rejects_invalid_bitset():
    with pytest.raises(ValueError):
        SumoLaneChangeMode.from_sumo_bitset(0b111)

    with pytest.raises(ValueError):
        SumoLaneChangeMode.from_sumo_bitset(0b1110000111)


def test_sumo_lane_mode_conversion_accepts_correct_bitsets():
    # 1621 is the magic value for the default configuration taken from the documentation
    sumo_lane_change_mode = SumoLaneChangeMode.from_sumo_bitset(1621)
    assert sumo_lane_change_mode.strategic == SumoLaneChangeReasonConfig.RESPECT_TRACI
    assert sumo_lane_change_mode.cooperative == SumoLaneChangeReasonConfig.RESPECT_TRACI
    assert sumo_lane_change_mode.speed_gain == SumoLaneChangeReasonConfig.RESPECT_TRACI
    assert sumo_lane_change_mode.obligation == SumoLaneChangeReasonConfig.RESPECT_TRACI
    assert (
        sumo_lane_change_mode.respect
        == SumoLaneChangeModeRespect.RESPECT_WITH_SPEED_ADAPTION
    )
    assert sumo_lane_change_mode.sublane == SumoLaneChangeReasonConfig.RESPECT_TRACI

    assert sumo_lane_change_mode.to_sumo_bitset() == 1621

    # 256 is another magic value from the documentation
    sumo_lane_change_mode_no_auto_change_with_limited_collision_avoidance = (
        SumoLaneChangeMode.from_sumo_bitset(256)
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_limited_collision_avoidance.strategic
        == SumoLaneChangeReasonConfig.DISABLE
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_limited_collision_avoidance.cooperative
        == SumoLaneChangeReasonConfig.DISABLE
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_limited_collision_avoidance.speed_gain
        == SumoLaneChangeReasonConfig.DISABLE
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_limited_collision_avoidance.obligation
        == SumoLaneChangeReasonConfig.DISABLE
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_limited_collision_avoidance.respect
        == SumoLaneChangeModeRespect.AVOID_COLLISION
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_limited_collision_avoidance.sublane
        == SumoLaneChangeReasonConfig.DISABLE
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_limited_collision_avoidance.to_sumo_bitset()
        == 256
    )

    sumo_lane_change_mode_no_auto_change_with_full_collision_avoidance = (
        SumoLaneChangeMode.from_sumo_bitset(512)
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_full_collision_avoidance.strategic
        == SumoLaneChangeReasonConfig.DISABLE
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_full_collision_avoidance.cooperative
        == SumoLaneChangeReasonConfig.DISABLE
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_full_collision_avoidance.speed_gain
        == SumoLaneChangeReasonConfig.DISABLE
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_full_collision_avoidance.obligation
        == SumoLaneChangeReasonConfig.DISABLE
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_full_collision_avoidance.respect
        == SumoLaneChangeModeRespect.RESPECT_WITH_SPEED_ADAPTION
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_full_collision_avoidance.sublane
        == SumoLaneChangeReasonConfig.DISABLE
    )
    assert (
        sumo_lane_change_mode_no_auto_change_with_full_collision_avoidance.to_sumo_bitset()
        == 512
    )
