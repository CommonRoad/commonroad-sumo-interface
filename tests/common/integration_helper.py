import tempfile
from contextlib import contextmanager
from pathlib import Path
from typing import Optional

from commonroad_sumo.backend import (
    LibsumoSumoSimulationBackend,
    SumoSimulationBackendConfiguration,
)

EMPTY_SUMO_CONFIG = """<?xml version="1.0" ?>
<configuration xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:noNamespaceSchemaLocation="http://sumo.dlr.de/xsd/sumoConfiguration.xsd">
    <input>
        <net-file value="empty.net.cfg"/>
        <route-files value="empty.rou.cfg"/>
        <additional-files value=""/>
    </input>
    <time>
        <begin value="0"/>
        <step-length value="0.1"/>
    </time>
    <report>
        <verbose value="true"/>
        <no-step-log value="true"/>
    </report>
    <processing>
        <time-to-teleport value="-1"/>
        <lanechange.duration value="20"/>
    </processing>
</configuration>
"""


# This defines a very simple intersection, which can be used to during integration tests
INTERSECTION_SUMO_NET_CONFIG = """<?xml version="1.0" encoding="UTF-8"?>
<net version="1.1" junctionCornerDetail="5" limitTurnSpeed="5.50" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:noNamespaceSchemaLocation="http://sumo.dlr.de/xsd/net_file.xsd">
    <location netOffset="0.00,0.00" convBoundary="27.53,9.29,88.89,64.75" origBoundary="10000000000.00,10000000000.00,-10000000000.00,-10000000000.00" projParameter="!"/>

    <edge id=":J6_0" function="internal">
        <lane id=":J6_0_0" index="0" speed="6.52" length="9.07" shape="65.09,39.50 62.62,39.84 60.85,40.88 59.78,42.62 59.41,45.07"/>
    </edge>
    <edge id=":J6_1" function="internal">
        <lane id=":J6_1_0" index="0" speed="13.89" length="14.44" shape="65.09,39.50 50.65,39.41"/>
    </edge>
    <edge id=":J6_2" function="internal">
        <lane id=":J6_2_0" index="0" speed="7.98" length="4.08" shape="65.09,39.50 61.23,38.92 61.08,38.84"/>
    </edge>
    <edge id=":J6_12" function="internal">
        <lane id=":J6_12_0" index="0" speed="7.98" length="10.16" shape="61.08,38.84 58.49,37.25 56.88,34.47 56.39,30.59"/>
    </edge>
    <edge id=":J6_3" function="internal">
        <lane id=":J6_3_0" index="0" speed="6.48" length="9.03" shape="59.59,30.65 59.90,33.11 60.92,34.87 62.66,35.94 65.11,36.30"/>
    </edge>
    <edge id=":J6_4" function="internal">
        <lane id=":J6_4_0" index="0" speed="13.89" length="14.42" shape="59.59,30.65 59.41,45.07"/>
    </edge>
    <edge id=":J6_5" function="internal">
        <lane id=":J6_5_0" index="0" speed="8.04" length="4.05" shape="59.59,30.65 58.97,34.50 58.90,34.63"/>
    </edge>
    <edge id=":J6_13" function="internal">
        <lane id=":J6_13_0" index="0" speed="8.04" length="10.19" shape="58.90,34.63 57.28,37.25 54.50,38.88 50.65,39.41"/>
    </edge>
    <edge id=":J6_6" function="internal">
        <lane id=":J6_6_0" index="0" speed="6.56" length="9.12" shape="50.67,36.21 53.14,35.87 54.91,34.82 56.00,33.06 56.39,30.59"/>
    </edge>
    <edge id=":J6_7" function="internal">
        <lane id=":J6_7_0" index="0" speed="13.89" length="14.44" shape="50.67,36.21 65.11,36.30"/>
    </edge>
    <edge id=":J6_8" function="internal">
        <lane id=":J6_8_0" index="0" speed="8.00" length="4.07" shape="50.67,36.21 54.52,36.78 54.67,36.88"/>
    </edge>
    <edge id=":J6_14" function="internal">
        <lane id=":J6_14_0" index="0" speed="8.00" length="10.13" shape="54.67,36.88 57.26,38.45 58.89,41.22 59.41,45.07"/>
    </edge>
    <edge id=":J6_9" function="internal">
        <lane id=":J6_9_0" index="0" speed="6.51" length="9.03" shape="56.21,45.05 55.88,42.59 54.84,40.84 53.10,39.78 50.65,39.41"/>
    </edge>
    <edge id=":J6_10" function="internal">
        <lane id=":J6_10_0" index="0" speed="13.89" length="14.45" shape="56.21,45.05 56.39,30.59"/>
    </edge>
    <edge id=":J6_11" function="internal">
        <lane id=":J6_11_0" index="0" speed="8.01" length="4.10" shape="56.21,45.05 56.79,41.20 56.90,41.02"/>
    </edge>
    <edge id=":J6_15" function="internal">
        <lane id=":J6_15_0" index="0" speed="8.01" length="10.12" shape="56.90,41.02 58.47,38.46 61.24,36.83 65.11,36.30"/>
    </edge>

    <edge id="-E3" from="J6" to="J5" priority="-1">
        <lane id="-E3_0" index="0" speed="13.89" length="23.14" shape="50.65,39.41 27.52,39.26"/>
    </edge>
    <edge id="-E4" from="J7" to="J6" priority="-1">
        <lane id="-E4_0" index="0" speed="13.89" length="19.69" shape="56.07,64.74 56.21,45.05"/>
    </edge>
    <edge id="-E5" from="J8" to="J6" priority="-1">
        <lane id="-E5_0" index="0" speed="13.89" length="21.34" shape="59.96,9.32 59.59,30.65"/>
    </edge>
    <edge id="-E6" from="J9" to="J6" priority="-1">
        <lane id="-E6_0" index="0" speed="13.89" length="23.79" shape="88.88,39.65 65.09,39.50"/>
    </edge>
    <edge id="E3" from="J5" to="J6" priority="-1">
        <lane id="E3_0" index="0" speed="13.89" length="23.14" shape="27.54,36.06 50.67,36.21"/>
    </edge>
    <edge id="E4" from="J6" to="J7" priority="-1">
        <lane id="E4_0" index="0" speed="13.89" length="19.69" shape="59.41,45.07 59.27,64.76"/>
    </edge>
    <edge id="E5" from="J6" to="J8" priority="-1">
        <lane id="E5_0" index="0" speed="13.89" length="21.34" shape="56.39,30.59 56.76,9.26"/>
    </edge>
    <edge id="E6" from="J6" to="J9" priority="-1">
        <lane id="E6_0" index="0" speed="13.89" length="23.79" shape="65.11,36.30 88.90,36.45"/>
    </edge>

    <tlLogic id="J6" type="static" programID="0" offset="0">
        <phase duration="1" state="OOOOOOOOOOOO"/>
    </tlLogic>

    <junction id="J5" type="dead_end" x="27.53" y="37.66" incLanes="-E3_0" intLanes="" shape="27.53,37.66 27.50,40.86 27.53,37.66"/>
    <junction id="J6" type="traffic_light" x="57.86" y="37.86" incLanes="-E6_0 -E5_0 E3_0 -E4_0" intLanes=":J6_0_0 :J6_1_0 :J6_12_0 :J6_3_0 :J6_4_0 :J6_13_0 :J6_6_0 :J6_7_0 :J6_14_0 :J6_9_0 :J6_10_0 :J6_15_0" shape="65.08,41.10 65.12,34.70 62.91,34.24 62.14,33.68 61.59,32.90 61.28,31.90 61.19,30.68 54.79,30.57 54.30,32.82 53.73,33.61 52.93,34.17 51.92,34.50 50.68,34.61 50.64,41.01 52.86,41.47 53.63,42.03 54.18,42.81 54.51,43.81 54.61,45.04 61.01,45.08 61.48,42.86 62.04,42.08 62.83,41.53 63.84,41.21">
        <request index="0"  response="000000000000" foes="000100010000" cont="0"/>
        <request index="1"  response="100000100000" foes="111100110000" cont="0"/>
        <request index="2"  response="100111100000" foes="110111110000" cont="1"/>
        <request index="3"  response="000010000000" foes="100010000000" cont="0"/>
        <request index="4"  response="000110000111" foes="100110000111" cont="0"/>
        <request index="5"  response="011110000110" foes="111110000110" cont="1"/>
        <request index="6"  response="000000000000" foes="010000000100" cont="0"/>
        <request index="7"  response="100000100000" foes="110000111100" cont="0"/>
        <request index="8"  response="100000100011" foes="110000110111" cont="1"/>
        <request index="9"  response="000000000010" foes="000000100010" cont="0"/>
        <request index="10" response="000111000110" foes="000111100110" cont="0"/>
        <request index="11" response="000110111110" foes="000110111110" cont="1"/>
    </junction>
    <junction id="J7" type="dead_end" x="57.67" y="64.75" incLanes="E4_0" intLanes="" shape="57.67,64.75 60.87,64.77 57.67,64.75"/>
    <junction id="J8" type="dead_end" x="58.36" y="9.29" incLanes="E5_0" intLanes="" shape="58.36,9.29 55.16,9.23 58.36,9.29"/>
    <junction id="J9" type="dead_end" x="88.89" y="38.05" incLanes="E6_0" intLanes="" shape="88.89,38.05 88.91,34.85 88.89,38.05"/>

    <junction id=":J6_12_0" type="internal" x="61.08" y="38.84" incLanes=":J6_2_0 E3_0" intLanes=":J6_4_0 :J6_5_0 :J6_6_0 :J6_7_0 :J6_10_0 :J6_11_0"/>
    <junction id=":J6_13_0" type="internal" x="58.90" y="34.63" incLanes=":J6_5_0 -E4_0" intLanes=":J6_1_0 :J6_2_0 :J6_7_0 :J6_8_0 :J6_9_0 :J6_10_0"/>
    <junction id=":J6_14_0" type="internal" x="54.67" y="36.88" incLanes=":J6_8_0 -E6_0" intLanes=":J6_0_0 :J6_1_0 :J6_4_0 :J6_5_0 :J6_10_0 :J6_11_0"/>
    <junction id=":J6_15_0" type="internal" x="56.90" y="41.02" incLanes=":J6_11_0 -E5_0" intLanes=":J6_1_0 :J6_2_0 :J6_3_0 :J6_4_0 :J6_7_0 :J6_8_0"/>

    <connection from="-E4" to="-E3" fromLane="0" toLane="0" via=":J6_9_0" tl="J6" linkIndex="9" dir="r" state="o"/>
    <connection from="-E4" to="E5" fromLane="0" toLane="0" via=":J6_10_0" tl="J6" linkIndex="10" dir="s" state="o"/>
    <connection from="-E4" to="E6" fromLane="0" toLane="0" via=":J6_11_0" tl="J6" linkIndex="11" dir="l" state="o"/>
    <connection from="-E5" to="E6" fromLane="0" toLane="0" via=":J6_3_0" tl="J6" linkIndex="3" dir="r" state="o"/>
    <connection from="-E5" to="E4" fromLane="0" toLane="0" via=":J6_4_0" tl="J6" linkIndex="4" dir="s" state="o"/>
    <connection from="-E5" to="-E3" fromLane="0" toLane="0" via=":J6_5_0" tl="J6" linkIndex="5" dir="l" state="o"/>
    <connection from="-E6" to="E4" fromLane="0" toLane="0" via=":J6_0_0" tl="J6" linkIndex="0" dir="r" state="O"/>
    <connection from="-E6" to="-E3" fromLane="0" toLane="0" via=":J6_1_0" tl="J6" linkIndex="1" dir="s" state="O"/>
    <connection from="-E6" to="E5" fromLane="0" toLane="0" via=":J6_2_0" tl="J6" linkIndex="2" dir="l" state="o"/>
    <connection from="E3" to="E5" fromLane="0" toLane="0" via=":J6_6_0" tl="J6" linkIndex="6" dir="r" state="O"/>
    <connection from="E3" to="E6" fromLane="0" toLane="0" via=":J6_7_0" tl="J6" linkIndex="7" dir="s" state="O"/>
    <connection from="E3" to="E4" fromLane="0" toLane="0" via=":J6_8_0" tl="J6" linkIndex="8" dir="l" state="o"/>

    <connection from=":J6_0" to="E4" fromLane="0" toLane="0" dir="r" state="M"/>
    <connection from=":J6_1" to="-E3" fromLane="0" toLane="0" dir="s" state="M"/>
    <connection from=":J6_2" to="E5" fromLane="0" toLane="0" via=":J6_12_0" dir="l" state="m"/>
    <connection from=":J6_12" to="E5" fromLane="0" toLane="0" dir="l" state="M"/>
    <connection from=":J6_3" to="E6" fromLane="0" toLane="0" dir="r" state="M"/>
    <connection from=":J6_4" to="E4" fromLane="0" toLane="0" dir="s" state="M"/>
    <connection from=":J6_5" to="-E3" fromLane="0" toLane="0" via=":J6_13_0" dir="l" state="m"/>
    <connection from=":J6_13" to="-E3" fromLane="0" toLane="0" dir="l" state="M"/>
    <connection from=":J6_6" to="E5" fromLane="0" toLane="0" dir="r" state="M"/>
    <connection from=":J6_7" to="E6" fromLane="0" toLane="0" dir="s" state="M"/>
    <connection from=":J6_8" to="E4" fromLane="0" toLane="0" via=":J6_14_0" dir="l" state="m"/>
    <connection from=":J6_14" to="E4" fromLane="0" toLane="0" dir="l" state="M"/>
    <connection from=":J6_9" to="-E3" fromLane="0" toLane="0" dir="r" state="M"/>
    <connection from=":J6_10" to="E5" fromLane="0" toLane="0" dir="s" state="M"/>
    <connection from=":J6_11" to="E6" fromLane="0" toLane="0" via=":J6_15_0" dir="l" state="m"/>
    <connection from=":J6_15" to="E6" fromLane="0" toLane="0" dir="l" state="M"/>

/</net>
"""

EMPTY_SUMO_ROUTE_CONFIG = """<routes/>"""


def _make_temporary_empty_sumo_config(temp_dir: Path):
    with open(temp_dir / "empty.sumo.cfg", "w") as f:
        f.write(EMPTY_SUMO_CONFIG)

    with open(temp_dir / "empty.net.cfg", "w") as f:
        f.write(INTERSECTION_SUMO_NET_CONFIG)

    with open(temp_dir / "empty.rou.cfg", "w") as f:
        f.write(EMPTY_SUMO_ROUTE_CONFIG)


@contextmanager
def temp_base_sumo_simulation_backend(
    simulation_config: Optional[SumoSimulationBackendConfiguration] = None,
):
    with tempfile.TemporaryDirectory() as temp_dir:
        temp_dir = Path(temp_dir)
        _make_temporary_empty_sumo_config(temp_dir)

        if simulation_config is None:
            simulation_config = SumoSimulationBackendConfiguration(1.0, 1.0, 1.0)
        backend = LibsumoSumoSimulationBackend(simulation_config)
        backend.initialize()
        backend.start(temp_dir / "empty.sumo.cfg")

        yield backend

        backend.stop()
