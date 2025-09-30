import pytest

import sumolib
from commonroad_sumo.cr2sumo.traffic_generator.sumo_map_matcher import SumoMapMatcher
from commonroad_sumo.sumolib.sumo_project import SumoFileType, SumoProject

from tests.resources import ResourceType

_DEFAULT_MAP_MATCHING_DELTA = 5.0


class TestSumoMapMatcher:
    @pytest.mark.parametrize(
        "sumo_map_name,position,junction_id,incoming_edge_id,outgoing_edge_id",
        [
            # Directly inside simple junction.
            ("DEU_Hennigsdorf-18_2_T-1", (452, -143), "12", None, None),
            # Directly next to simple junction.
            ("DEU_Hennigsdorf-18_2_T-1", (456, -133), None, None, None),
            # Directly inside large junction.
            ("BEL_Brussels-63_1_T-1", (245, 242), "27", None, None),
            # Directly inside junction, but edge 697 is not connected to junction.
            ("BEL_Brussels-63_1_T-1", (245, 242), None, None, "697"),
            # Directly inside junction, but edge 190 is an incoming not an outgoing edge.
            ("BEL_Brussels-63_1_T-1", (245, 242), None, None, "190"),
            # Directly inside junction, but edge 192 is an outgoing not an incoming edge.
            ("BEL_Brussels-63_1_T-1", (245, 242), None, "192", None),
            # Directly inside junction and correct incoming/outgoing junctions.
            ("BEL_Brussels-63_1_T-1", (245, 242), "27", "190", "192"),
        ],
    )
    def test_junction_at_position(
        self,
        sumo_map_name: str,
        position: tuple[float, float],
        junction_id: str | None,
        incoming_edge_id: str | None,
        outgoing_edge_id: str | None,
    ) -> None:
        sumo_project = SumoProject.from_folder(
            ResourceType.SUMO_MAP.get_folder() / sumo_map_name
        )
        sumo_net: sumolib.net.Net = sumolib.net.readNet(
            sumo_project.get_file_path(SumoFileType.NET)
        )
        map_matcher = SumoMapMatcher(
            sumo_net, map_matching_delta=_DEFAULT_MAP_MATCHING_DELTA
        )

        incoming_edge = None
        if incoming_edge_id is not None:
            incoming_edge = sumo_net.getEdge(incoming_edge_id)

        outgoing_edge = None
        if outgoing_edge_id is not None:
            outgoing_edge = sumo_net.getEdge(outgoing_edge_id)

        junction_result = map_matcher.junction_at_position(
            position, incoming_edge, outgoing_edge
        )

        if junction_id is None:
            assert (
                junction_result is None
            ), f"Expected no junction at position {position} in SUMO map {sumo_map_name}, but found junction {junction_result.getID()}"
        else:
            assert (
                junction_result is not None
            ), f"Expected a junction at position {position} in SUMO map {sumo_map_name}, but no junction was found"
            assert (
                junction_result.getID() == junction_id
            ), f"Expected junction {junction_id} at position {position} in SUMO map {sumo_map_name}, but found junction {junction_result.getID()}"

    @pytest.mark.parametrize(
        "sumo_map_name, position, edge_ids, map_matching_delta",
        [
            # Two edges next to each other, included in map matching delta.
            (
                "BEL_Brussels-63_1_T-1",
                (228, 251),
                ("457", "458"),
                _DEFAULT_MAP_MATCHING_DELTA,
            ),
            # Two edges next to each other, but one is not in map matching delta.
            ("BEL_Brussels-63_1_T-1", (228, 251), ("457",), 1),
            # Inside junction, but slightly closer to edge 82.
            (
                "BEL_Brussels-63_1_T-1",
                (326, 254),
                ("82", "107", "697", "864"),
                _DEFAULT_MAP_MATCHING_DELTA,
            ),
        ],
    )
    def test_get_neighboring_edges(
        self,
        sumo_map_name: str,
        position: tuple[float, float],
        edge_ids: tuple[str],
        map_matching_delta: float,
    ) -> None:
        sumo_project = SumoProject.from_folder(
            ResourceType.SUMO_MAP.get_folder() / sumo_map_name
        )
        sumo_net: sumolib.net.Net = sumolib.net.readNet(
            sumo_project.get_file_path(SumoFileType.NET)
        )
        map_matcher = SumoMapMatcher(sumo_net, map_matching_delta=map_matching_delta)
        edges_dist_result = map_matcher.get_neighboring_edges(position)

        edges_result = [edge_dist_pair[0] for edge_dist_pair in edges_dist_result]

        assert len(edges_result) == len(edge_ids)

        for edge_result, expected_edge_id in zip(edges_result, edge_ids):
            assert edge_result.getID() == expected_edge_id

    @pytest.mark.parametrize(
        "sumo_map_name,position_trace,edge_ids",
        [
            # Simple base case of a route over only one edge.
            ("USA_Phoenix-43_6_T-1", ((809, -180), (836, -190)), ("882",)),
            # Route outside of map.
            ("USA_Phoenix-43_6_T-1", ((845, -148), (850, -138)), ()),
            # Difficult route, with overlapping junctions.
            (
                "USA_Phoenix-43_6_T-1",
                (
                    (786, -162),
                    (787, -160),
                    (789, -159),
                    (790, -156),
                    (791, -154),
                    (792, -150),
                ),
                ("874", "2", "1919", "5"),
            ),
        ],
    )
    def test_map_trace(
        self,
        sumo_map_name: str,
        position_trace: tuple[tuple[float, float]],
        edge_ids: tuple[str],
    ) -> None:
        sumo_project = SumoProject.from_folder(
            ResourceType.SUMO_MAP.get_folder() / sumo_map_name
        )
        sumo_net: sumolib.net.Net = sumolib.net.readNet(
            sumo_project.get_file_path(SumoFileType.NET)
        )
        map_matcher = SumoMapMatcher(
            sumo_net, map_matching_delta=_DEFAULT_MAP_MATCHING_DELTA
        )
        route_result = map_matcher.map_trace(position_trace)

        assert (
            len(route_result) == len(edge_ids)
        ), f"Length of computed route on map {sumo_map_name} do not match length of expected route"

        for edge_result, expected_edge_id in zip(route_result, edge_ids):
            assert (
                edge_result.getID() == expected_edge_id
            ), f"expected edge {expected_edge_id} in route {sumo_map_name}, but got edge {edge_result.getID()}"
