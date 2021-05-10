import argparse
import inspect
import logging
import os
import pickle
import signal
import threading
from concurrent import futures
from functools import partial
from functools import wraps
from typing import Iterator

import grpc
from grpc import RpcMethodHandler
from grpc import ServerCredentials

from sumocr.interface.sumo_simulation import SumoSimulation
from sumocr.maps.sumo_scenario import ScenarioWrapper
from sumocr.sumo_docker.rpc.messaging import save_chunks_to_file, zip_directory, zip_file, \
    get_data_chunks

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "0.7.2"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Integration"


class SumoSimulationSession(SumoSimulation):
    '''Class for simulation session'''
    def generate_maps_from_cr_file(self, scenario_name: str):
        """
        Convert commonroad scenario to necessary formats
        :param scenario_name: Name of the scenario.
            The commonroad scenario file must be present under <context_root>/scenario_name/scenario.cr.xml
        """
        cr_file = os.path.join(self.conf.scenarios_path, scenario_name,
                               scenario_name + '.cr.xml')  # path to cr_map_file
        self.conf.scenario_name = scenario_name
        self.conf.n_ego_vehicles = 0
        self.conf.ego_ids = []
        return ScenarioWrapper.init_from_cr_file(cr_file, self.conf)

    def upload_scenario(self, content_iterator: Iterator[str]):
        """
        Upload a single file to the RPC server. The first chunk of the content contains the file path relatively to the
        context's main directory
        :param content_iterator: The iterator of the content from which the file's content can be read
        """
        relative_file_path = next(content_iterator)
        absolute_file_path = os.path.join(self.conf.scenarios_path, relative_file_path)

        SumoRPCServer.logger.debug(f"Uploading from {relative_file_path} to {absolute_file_path}")

        save_chunks_to_file(content_iterator, absolute_file_path)

    def download_scenario(self, relative_path: str) -> Iterator[str]:
        """
        Download a single file from the server.
        :param relative_path: The relative path of the desired file
        """
        absolute_path = os.path.join(self.conf.scenarios_path, relative_path)
        if os.path.isdir(absolute_path):
            zip_absolute_path = zip_directory(absolute_path, "/tmp")
        else:
            zip_absolute_path = zip_file(absolute_path, "/tmp")
        content_iterator = get_data_chunks(zip_absolute_path)
        return content_iterator


class SumoRPCServer:
    """
    Class for interfacing between the SumoSimulator class and CommonRoad over RPC.
    """
    __rpc_module = 'sumo_manager_server.sumo_interface'

    logger = logging.getLogger(__rpc_module)

    class Decorators:
        @classmethod
        def log_call(cls, level=logging.DEBUG):
            """
            Logging decorator
            :param level: The level of the log
            """

            def decorator(func):
                @wraps(func)
                def logged_call(*args, **kwargs):
                    SumoRPCServer.logger.log(level, func.__qualname__ + " called")
                    return func(*args, *kwargs)

                return logged_call

            return decorator

    def __init__(self, logging_level: int = logging.INFO):
        """Init empty object"""
        logging.basicConfig()
        self.logger.setLevel(logging_level)
        self._stop_event = threading.Event()
        signal.signal(signal.SIGINT, self.handle_signal)
        signal.signal(signal.SIGTERM, self.handle_signal)
        self._ip = '[::]'
        self._port = 50051
        self._address = "{}:{}".format(self._ip, self._port)
        self._request_handler = SumoRPCServer.RequestHandler()

    def reset_request_handler(self):
        """ Resets handler to initial state (i.e. resets simulation) """
        self._request_handler.reset()

    def __del__(self):
        """ Destruct the object """
        if not self._stop_event.is_set():
            self.stop_server()

    def handle_signal(self, signum, frame):
        """ Handling signal """
        if not self._stop_event.is_set():
            self.stop_server()

    def serve(self):
        """Starting the serve over RPC"""
        server_credentials = self.create_credentials()

        server = grpc.server(futures.ThreadPoolExecutor(max_workers=10))
        self.register_services(server)
        server.add_secure_port(self._address, server_credentials)
        server.start()
        self.logger.info("SumoSimulation server started, listening on port {}".format(self._port))
        self._stop_event.wait()
        server.stop(grace=1)
        self.logger.info("SumoSimulation server terminated".format(self._port))

    @staticmethod
    def create_credentials() -> ServerCredentials:
        """Create gRPC credentials"""
        # read in key and certificate
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'server.key'),
                  'rb') as f:
            private_key = f.read()
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'server.crt'),
                  'rb') as f:
            certificate_chain = f.read()

        return grpc.ssl_server_credentials(((private_key, certificate_chain,),))

    def register_services(self, server):
        """
        Registering service methods for the RPC server
        :param server: The rpc server to which the methods will be registered
        """
        self.register_helper_methods_to_server(server)
        self.register_sumo_interface_methods_to_server(server)
        self.register_sumo_interface_properties_to_server(server)
        self.register_sumo_interface_variables_to_server(server)

    def register_helper_methods_to_server(self, server):
        """
        Registering helper methods for the RPC server
        :param server: The rpc server to which the methods will be registered
        """
        rpc_method_handlers = {
            'ping': self._request_handler.create_request_handler(self.ping, log_call=True),
            'stop_server': self._request_handler.create_request_handler(self.stop_server,
                                                                        log_call=True),
            'upload_scenario':
                self._request_handler.create_client_streaming_handler(
                    SumoSimulationSession.upload_scenario, log_call=True,
                    obj_to_bind=self._request_handler.session),
            'download_scenario':
                self._request_handler.create_server_streaming_handler(
                    SumoSimulationSession.download_scenario, log_call=True,
                    obj_to_bind=self._request_handler.session),
            'generate_maps_from_cr_file': self._request_handler.create_request_handler(
                SumoSimulationSession.generate_maps_from_cr_file, log_call=True,
                obj_to_bind=self._request_handler.session),
            'reset_simulation': self._request_handler.create_request_handler(
                self._request_handler.reset, log_call=True)
        }

        generic_handler = grpc.method_handlers_generic_handler(
            self.__rpc_module, rpc_method_handlers)
        server.add_generic_rpc_handlers((generic_handler,))

    def register_sumo_interface_methods_to_server(self, server):
        """
        Registering the methods of the SumoSimulator for the RPC server
        :param server: The rpc server to which the methods will be registered
        """
        rpc_method_handlers = {}

        sumo_interface_methods = inspect.getmembers(SumoSimulation, inspect.isfunction)
        sumo_interface_public_methods = [tup for tup in sumo_interface_methods if
                                         not tup[0].startswith('_')]
        for sumo_interface_public_method in sumo_interface_public_methods:
            rpc_method_handlers.update(
                {sumo_interface_public_method[0]:
                    self._request_handler.create_request_handler(
                        sumo_interface_public_method[1], log_call=True,
                        obj_to_bind=self._request_handler.session)})

        generic_handler = grpc.method_handlers_generic_handler(
            self.__rpc_module, rpc_method_handlers)
        server.add_generic_rpc_handlers((generic_handler,))

    def register_sumo_interface_properties_to_server(self, server):
        """
        Registering the properties of the SumoSimulator for the RPC server
        :param server: The rpc server to which the methods will be registered
        """
        rpc_method_handlers = {}

        def get_attribute(attribute_name):
            def get_attribute_wrap(obj):
                return getattr(obj, attribute_name)

            return get_attribute_wrap

        def set_attribute(attribute_name):
            def set_attribute_wrap(obj, value):
                return setattr(obj, attribute_name, value)

            return set_attribute_wrap

        sumo_interface_properties = inspect.getmembers(SumoSimulation,
                                                       lambda a: not (inspect.isroutine(a)))
        sumo_interface_public_properties = [tup for tup in sumo_interface_properties if
                                            not tup[0].startswith('_')]
        for sumo_interface_public_variable in sumo_interface_public_properties:
            rpc_method_handlers.update(
                {f"{sumo_interface_public_variable[0]}_get":
                    self._request_handler.create_request_handler(
                        get_attribute(sumo_interface_public_variable[0]), log_call=False,
                        obj_to_bind=self._request_handler.session),
                    f"{sumo_interface_public_variable[0]}_set":
                        self._request_handler.create_request_handler(
                            set_attribute(sumo_interface_public_variable[0]), log_call=False,
                            obj_to_bind=self._request_handler.session)})

        generic_handler = grpc.method_handlers_generic_handler(
            self.__rpc_module, rpc_method_handlers)
        server.add_generic_rpc_handlers((generic_handler,))

    def register_sumo_interface_variables_to_server(self, server):
        """
        Registering the member variables of the SumoSimulator for the RPC server
        :param server: The rpc server to which the methods will be registered
        """
        rpc_method_handlers = {}

        def get_attribute(attribute_name):
            def get_attribute_wrap(obj):
                return getattr(obj, attribute_name)

            return get_attribute_wrap

        def set_attribute(attribute_name):
            def set_attribute_wrap(obj, value):
                return setattr(obj, attribute_name, value)

            return set_attribute_wrap

        sumo_interface_public_variables = [attr for attr in vars(SumoSimulation()) if
                                           not attr.startswith("_")]
        for sumo_interface_public_variable in sumo_interface_public_variables:
            rpc_method_handlers.update(
                {f"{sumo_interface_public_variable}_get":
                    self._request_handler.create_request_handler(
                        get_attribute(sumo_interface_public_variable), log_call=False,
                        obj_to_bind=self._request_handler.session),
                    f"{sumo_interface_public_variable}_set":
                        self._request_handler.create_request_handler(
                            set_attribute(sumo_interface_public_variable), log_call=False,
                            obj_to_bind=self._request_handler.session)})

        generic_handler = grpc.method_handlers_generic_handler(
            self.__rpc_module, rpc_method_handlers)
        server.add_generic_rpc_handlers((generic_handler,))

    def ping(self):
        """Simple ping to tests the connection"""
        pass

    def stop_server(self):
        """Method to stop the server"""
        self._stop_event.set()

    class RequestHandler:
        """
        Class for creating gRPC request handlers
        """
        _EMPTY_MESSAGE = (None,)

        def __init__(self):
            self.session = SumoSimulationSession()
            self.session.conf.scenarios_path = os.path.normpath(
                os.path.join(os.path.dirname(__file__), '../scenarios/'))

        def reset(self):
            self.session.__init__()
            self.session.conf.scenarios_path = os.path.normpath(
                os.path.join(os.path.dirname(__file__), '../scenarios/'))

        def _grpc_unary_unary_call(self, func, obj_to_bind=None):
            """
            Function wrapper to get the method argument from the passed tuple and pack the result into tuple
            :param func: The function to be wrapped
            :param obj_to_bind: Object to which the function can be bounded
            """

            @wraps(func)
            def unary_unary_func(request, context):
                if obj_to_bind is not None:
                    func_to_call = partial(func, obj_to_bind)
                else:
                    func_to_call = func

                args = list(request)
                if len(args) == 1 and args[0] is None:
                    args = []
                ret_val = func_to_call(*args)

                if ret_val is None:
                    ret_val = SumoRPCServer.RequestHandler._EMPTY_MESSAGE
                return ret_val

            return unary_unary_func

        def _grpc_stream_unary_call(self, func, obj_to_bind=None):
            """
            Function wrapper to call the given function and pack the result into tuple
            :param func: The function to be wrapped
            :param obj_to_bind: Object to which the function can be bounded
            """

            @wraps(func)
            def stream_unary_func(request_iterator, context):
                if obj_to_bind is not None:
                    func_to_call = partial(func, obj_to_bind)
                else:
                    func_to_call = func

                ret_val = func_to_call(request_iterator)

                if ret_val is None:
                    ret_val = SumoRPCServer.RequestHandler._EMPTY_MESSAGE
                return ret_val

            return stream_unary_func

        def _grpc_unary_stream_call(self, func, obj_to_bind=None):
            """
            Function wrapper to call the given function and pack the result into tuple
            :param func: The function to be wrapped
            :param obj_to_bind: Object to which the function can be bounded
            """

            @wraps(func)
            def unary_stream_func(request, context):
                if obj_to_bind is not None:
                    func_to_call = partial(func, obj_to_bind)
                else:
                    func_to_call = func

                args = list(request)
                if len(args) == 1 and args[0] is None:
                    args = []
                return func_to_call(*args)

            return unary_stream_func

        @staticmethod
        def _pack(obj) -> bytes:
            """
            Packs the specified object into bytes message
            :param obj: The object to be packed
            """
            try:
                return pickle.dumps(obj)
            except Exception as e:
                SumoRPCServer.logger.critical(
                    "Exception occurred during packing the object: {}".format(e))

        @staticmethod
        def _unpack(msg: bytes) -> object:
            """
            Unpacks the specified bytes message into specified object
            :param msg: The message to be unpacked
            """
            try:
                return pickle.loads(msg)
            except Exception as e:
                SumoRPCServer.logger.critical(
                    "Exception occurred during unpacking the messsage: {}".format(e))

        def create_request_handler(self, func_to_be_handled,
                                   log_call=False, obj_to_bind=None) -> RpcMethodHandler:
            """
            Function to create rpc request from function or member
            :param func_to_be_handled: The function to be handled
            :param obj_to_bind_during_handling: Object to which the function can be bounded
            """

            request_function = self._grpc_unary_unary_call(func_to_be_handled, obj_to_bind)
            if log_call:
                request_function = SumoRPCServer.Decorators.log_call(level=logging.DEBUG)(
                    request_function)

            return grpc.unary_unary_rpc_method_handler(
                request_function,
                request_deserializer=self._unpack,
                response_serializer=self._pack)

        def create_client_streaming_handler(self, func_to_be_handled,
                                            log_call=False, obj_to_bind=None) -> RpcMethodHandler:
            """
            Function to create rpc request from function or member
            :param func_to_be_handled: The function to be handled
            :param obj_to_bind_during_handling: Object to which the function can be bounded
            """

            request_function = self._grpc_stream_unary_call(func_to_be_handled, obj_to_bind)
            if log_call:
                request_function = SumoRPCServer.Decorators.log_call(level=logging.DEBUG)(
                    request_function)

            return grpc.stream_unary_rpc_method_handler(
                request_function,
                request_deserializer=self._unpack,
                response_serializer=self._pack)

        def create_server_streaming_handler(self, func_to_be_handled,
                                            log_call=False, obj_to_bind=None) -> RpcMethodHandler:
            """
            Function to create rpc request from function or member
            :param func_to_be_handled: The function to be handled
            :param obj_to_bind_during_handling: Object to which the function can be bounded
            """

            request_function = self._grpc_unary_stream_call(func_to_be_handled, obj_to_bind)
            if log_call:
                request_function = SumoRPCServer.Decorators.log_call(level=logging.DEBUG)(
                    request_function)

            return grpc.unary_stream_rpc_method_handler(
                request_function,
                request_deserializer=self._unpack,
                response_serializer=self._pack)


def sumo_server_args_parser():
    """Parse program arguments"""
    parser = argparse.ArgumentParser(
        description='RPC Server providing SUMO simulation functionalities for CommonRoad scenarios')
    parser.add_argument('--log_level', '-ll', type=str, help="Level of the logging",
                        choices=['debug', 'info', 'warning', 'error', 'critical'],
                        default="info")

    return parser


if __name__ == '__main__':

    def string_to_log_level(level_str: str) -> int:
        if level_str == 'debug':
            level = logging.DEBUG
        elif level_str == 'info':
            level = logging.INFO
        elif level_str == 'warning':
            level = logging.WARNING
        elif level_str == 'error':
            level = logging.ERROR
        elif level_str == 'critical':
            level = logging.CRITICAL
        else:
            raise ValueError(f"Unknown log level: {level_str}")
        return level


    arguments = sumo_server_args_parser().parse_args()
    log_level = string_to_log_level(arguments.log_level)
    sumo_interface = SumoRPCServer(log_level)
    sumo_interface.serve()
