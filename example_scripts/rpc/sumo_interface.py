from sumo_client import SumoClient
from docker_runner import DockerRunner

import time

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "0.2"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Testing"


class SumoInterface:

    def __init__(self):
        self._sumo_container = DockerRunner("peterkocsistum/sumo-interface-test",
                                            "ver{}".format(SumoClient.__version__))

    def start_session(self) -> SumoClient:
        self._sumo_container.start()
        container_ip = self._sumo_container.get_ip()
        container_ports = self._sumo_container.get_exposed_ports()
        if len(container_ports) == 0:
            raise RuntimeError("Exposed Docker port not found")

        container_address = "{}:{}".format(container_ip, container_ports[0])
        sumo_client = SumoClient(container_address)
        if not self.check_conncetion(sumo_client):
            raise RuntimeError("Unable to establish connection to SumoSimulator")

        return sumo_client

    def check_conncetion(self, sumo_client) -> bool:
        if sumo_client is None:
            return False
        else:
            connected = False
            max_num_cycles = 5
            cycle = 0
            while not connected and cycle < max_num_cycles:
                try:
                    sumo_client.ping()
                    connected = True
                    print("Connected to SumoSimulator!")
                except Exception as e:
                    print("Connection to SumoSimulator not yet established, retrying")
                    cycle += 1
                    time.sleep(1)
            return connected
