import numpy as np
import pytest
from commonroad.scenario.lanelet import Lanelet, LaneletNetwork

from commonroad_sumo.cr2sumo.map_converter.lanelets import (
    find_left_adjacent_lanelet_ids_recursively,
    find_right_most_adjacent_lanelet,
    partition_lanelet_network_into_edges_and_lanes,
)


class TestFindRightMostAdjacentLanelet:
    def test_returns_itself_if_no_adjacent_lanelets(self):
        lanelet1 = Lanelet(
            left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
            center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
            right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
            lanelet_id=1,
            adjacent_left=4,
            adjacent_left_same_direction=True,
        )
        lanelet_network = LaneletNetwork()
        lanelet_network.add_lanelet(lanelet1)
        right_most_lanelet = find_right_most_adjacent_lanelet(lanelet1, lanelet_network)
        assert right_most_lanelet == lanelet1.lanelet_id

    def test_returns_adjacent_right_as_right_most_if_no_other_right_adjacent_lanelets(
        self,
    ):
        lanelet2 = Lanelet(
            left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
            center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
            right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
            lanelet_id=2,
        )
        lanelet1 = Lanelet(
            left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
            center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
            right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
            lanelet_id=1,
            adjacent_right=lanelet2.lanelet_id,
            adjacent_right_same_direction=True,
            adjacent_left=4,
            adjacent_left_same_direction=True,
        )
        lanelet_network = LaneletNetwork()
        lanelet_network.add_lanelet(lanelet1)
        lanelet_network.add_lanelet(lanelet2)
        right_most_lanelet = find_right_most_adjacent_lanelet(lanelet1, lanelet_network)
        assert right_most_lanelet == lanelet2.lanelet_id

    def test_only_selects_as_right_most_if_same_direction(
        self,
    ):
        lanelet2 = Lanelet(
            left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
            center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
            right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
            lanelet_id=2,
        )
        lanelet1 = Lanelet(
            left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
            center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
            right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
            lanelet_id=1,
            adjacent_right=lanelet2.lanelet_id,
            adjacent_left=4,
            adjacent_left_same_direction=True,
            adjacent_right_same_direction=False,
        )
        lanelet_network = LaneletNetwork()
        lanelet_network.add_lanelet(lanelet1)
        lanelet_network.add_lanelet(lanelet2)
        right_most_lanelet = find_right_most_adjacent_lanelet(lanelet1, lanelet_network)
        assert right_most_lanelet == lanelet1.lanelet_id

    def test_finds_right_most_adjacent_lanelet_recursively(
        self,
    ):
        lanelet_network = LaneletNetwork()
        for i in range(0, 5):
            lanelet = Lanelet(
                left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
                center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
                right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
                lanelet_id=i,
                adjacent_right_same_direction=True,
                adjacent_right=i - 1 if i > 0 else None,
            )
            lanelet_network.add_lanelet(lanelet)

        marker_lanelet = lanelet = Lanelet(
            left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
            center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
            right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
            lanelet_id=10,
            adjacent_right_same_direction=True,
            adjacent_right=4,
        )
        lanelet_network.add_lanelet(marker_lanelet)
        right_most_lanelet = find_right_most_adjacent_lanelet(
            marker_lanelet, lanelet_network
        )
        assert right_most_lanelet == 0

    def test_detects_adjacency_loop(
        self,
    ):
        lanelet2 = Lanelet(
            left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
            center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
            right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
            lanelet_id=2,
            adjacent_right=1,
            adjacent_right_same_direction=True,
        )
        lanelet1 = Lanelet(
            left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
            center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
            right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
            lanelet_id=1,
            adjacent_right=lanelet2.lanelet_id,
            adjacent_right_same_direction=True,
        )
        lanelet_network = LaneletNetwork()
        lanelet_network.add_lanelet(lanelet1)
        lanelet_network.add_lanelet(lanelet2)
        with pytest.raises(RuntimeError):
            find_right_most_adjacent_lanelet(lanelet1, lanelet_network)


class TestFindLeftAdjacentLaneletIdsRecursively:
    def test_returns_itself_if_no_left_adjacent_lanelets(self):
        lanelet = Lanelet(
            left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
            center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
            right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
            lanelet_id=1,
            adjacent_right=4,
            adjacent_right_same_direction=True,
        )
        lanelet_network = LaneletNetwork()
        lanelet_network.add_lanelet(lanelet)
        lanelet_ids = find_left_adjacent_lanelet_ids_recursively(
            lanelet, lanelet_network
        )
        assert lanelet_ids == [lanelet.lanelet_id]

    def test_finds_all_adjacent_lanelets(self):
        lanelet_network = LaneletNetwork()
        for i in range(0, 5):
            lanelet = Lanelet(
                left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
                center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
                right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
                lanelet_id=i,
                adjacent_left=i - 1 if i > 0 else None,
                adjacent_left_same_direction=True,
            )
            lanelet_network.add_lanelet(lanelet)

        marker_lanelet = lanelet = Lanelet(
            left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
            center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
            right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
            lanelet_id=10,
            adjacent_left=4,
            adjacent_left_same_direction=True,
            adjacent_right_same_direction=True,
            adjacent_right=11,
        )
        lanelet_network.add_lanelet(marker_lanelet)
        lanelet_ids = find_left_adjacent_lanelet_ids_recursively(
            marker_lanelet, lanelet_network
        )
        assert lanelet_ids == [10, 4, 3, 2, 1, 0]

    def test_detects_adjacency_loop(
        self,
    ):
        lanelet2 = Lanelet(
            left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
            center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
            right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
            lanelet_id=2,
            adjacent_left=1,
            adjacent_left_same_direction=True,
        )
        lanelet1 = Lanelet(
            left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
            center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
            right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
            lanelet_id=1,
            adjacent_left=lanelet2.lanelet_id,
            adjacent_left_same_direction=True,
        )
        lanelet_network = LaneletNetwork()
        lanelet_network.add_lanelet(lanelet1)
        lanelet_network.add_lanelet(lanelet2)
        with pytest.raises(RuntimeError):
            find_left_adjacent_lanelet_ids_recursively(lanelet1, lanelet_network)


class TestParitionLaneletNetworkIntoEdgesAndLanes:
    def test_handles_empty_lanelet_network(self):
        lanelet_network = LaneletNetwork()
        lanes_by_edges = partition_lanelet_network_into_edges_and_lanes(lanelet_network)
        assert len(lanes_by_edges) == 0

    def test_correctly_partitions_lanelet_network(self):
        lanelet_network = LaneletNetwork()
        for i in range(0, 3):
            lanelet = Lanelet(
                left_vertices=np.array([[-2.0, 0.0], [-2.0, 10.0]]),
                center_vertices=np.array([[0.0, 0.0], [0.0, 10.0]]),
                right_vertices=np.array([[2.0, 0.0], [2.0, 10.0]]),
                lanelet_id=i,
                adjacent_left=i - 1 if i > 0 else None,
                adjacent_left_same_direction=True,
                adjacent_right=i + 1 if i < 2 else None,
                adjacent_right_same_direction=True,
            )
            lanelet_network.add_lanelet(lanelet)

        for i in range(4, 6):
            lanelet = Lanelet(
                left_vertices=np.array([[-12.0, 0.0], [-12.0, 10.0]]),
                center_vertices=np.array([[-10.0, 0.0], [-10.0, 10.0]]),
                right_vertices=np.array([[-8.0, 0.0], [-8.0, 10.0]]),
                lanelet_id=i,
                adjacent_left=i - 1 if i > 4 else None,
                adjacent_left_same_direction=True,
                adjacent_right=i + 1 if i < 5 else None,
                adjacent_right_same_direction=True,
            )
            lanelet_network.add_lanelet(lanelet)

        lanes_by_edges = partition_lanelet_network_into_edges_and_lanes(lanelet_network)
        assert len(lanes_by_edges) == 2
        assert 2 in lanes_by_edges
        assert 5 in lanes_by_edges
        assert len(lanes_by_edges[2]) == 3
        assert len(lanes_by_edges[5]) == 2
