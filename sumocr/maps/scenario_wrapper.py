import logging
import os, sys, warnings
import matplotlib.pyplot as plt
from commonroad.visualization.draw_dispatch_cr import draw_object
from typing import List, Type
import pathlib
import xml.etree.ElementTree as et
from xml.dom import minidom
import numpy as np

from abc import ABCMeta, abstractmethod

from commonroad.scenario.lanelet import LaneletNetwork
from commonroad.common.util import Interval
from commonroad.common.file_reader import CommonRoadFileReader

from sumocr.interface.util import NetError
from sumocr.pathConfig import DEFAULT_CFG_FILE
from sumocr.sumo_config import DefaultConfig
from sumocr.maps.util import get_scenario_name_from_crfile, get_scenario_name_from_netfile, generate_rou_file, add_params_in_rou_file

__author__ = "Moritz Klischat"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "1.0.0"
__maintainer__ = "Moritz Klischat"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Released"


class AbstractScenarioWrapper(metaclass=ABCMeta):
    # these two attributes are abstract and need to be defined by the inheriting subclass
    sumo_cfg_file = ""

    lanelet_network: LaneletNetwork = None

