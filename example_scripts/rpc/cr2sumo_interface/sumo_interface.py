from cr2sumo_interface.sumo_client import SumoClient
from cr2sumo_interface.docker_runner import DockerRunner

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "0.3.0"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Testing"


class SumoInterface:
    """Class for interfacing between the CommonRoad and SUMO."""

    def __init__(self):
        """Init empty object"""
        # self._sumo_container = DockerRunner("peterkocsistum/sumo-interface-test",
        #                                     "ver{}".format(SumoClient.__version__))
        self.sumo_client: SumoClient or None = None

    def start_simulator(self) -> SumoClient:
        """
        Starting SUMO and connecting to it
        :return: Client which can communicate with SUMO
        """
        # self._sumo_container.start()
        # container_ip = self._sumo_container.get_ip()
        # container_ports = self._sumo_container.get_exposed_ports()
        # if len(container_ports) == 0:
        #     raise RuntimeError("Exposed Docker port not found")
        #
        # container_address = "{}:{}".format(container_ip, container_ports[0])
        container_address = '127.0.0.1:50051'
        self.sumo_client = SumoClient(container_address)
        if not self.sumo_client.check_connection():
            raise RuntimeError("Unable to establish connection to SumoSimulator")

        return self.sumo_client

    def stop_simulator(self) -> None:
        """
        Starting SUMO and connecting to it
        :return: Client which can communicate with SUMO
        """
        if self.sumo_client is not None:
            self.sumo_client.stop_server()
        else:
            print("The simulation over SumoInterface has been already stopped")
