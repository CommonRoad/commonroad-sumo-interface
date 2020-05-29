from concurrent import futures
import threading
import logging
import argparse
import signal
import pickle
import grpc
from grpc import RpcMethodHandler
import os
import errno
from grpc import ServerCredentials
from functools import wraps
from functools import partial
import inspect

from sumo2cr.interface.sumo_simulation import SumoSimulation
from sumo2cr.maps.sumo_scenario import ScenarioWrapper
from sumo2cr.rpc.messaging import *

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "0.4.0"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Integration"

class SumoSimulationSession(SumoSimulation):

    def __init__(self, token: str, session_manager: 'SumoRPCServer.RequestHandler'):
        super().__init__()
        self._access_token = token
        self._session_manager = session_manager

    def generate_maps_from_cr_file(self, scenario_name: str):
        """
        Convert commonroad scenario to necessary formats
        :param scenario_name: Name of the scenario.
            The commonroad scenario file must be present under <context_root>/scenario_name/scenario.cr.xml
        """
        cr_file = os.path.join(self.conf.scenarios_path, scenario_name,
                               scenario_name + '.cr.xml')  # path to cr_map_file
        self.scenarios = ScenarioWrapper.init_from_cr_file(cr_file)

    def upload_scenario(self, content_iterator):
        """
        Upload a single file to the RPC server. The first chunk of the content contains the file path relatively to the
        context's main directory
        :param content_iterator: The iterator of the content from which the file's content can be read
        """
        relative_file_path = next(content_iterator)
        absolute_file_path = os.path.join(self.conf.scenarios_path, relative_file_path)

        if not os.path.exists(os.path.dirname(absolute_file_path)):
            os.makedirs(os.path.dirname(absolute_file_path), exist_ok=True)

        save_chunks_to_file(content_iterator, absolute_file_path)

    def download_scenario(self, relative_path: str):
        """
        Download a single file from the server.
        :param relative_path: The relative path of the desired file
        """
        absolute_path = os.path.join(self.conf.scenarios_path, relative_path)
        # get_data_chunks(absolute_path)
        if os.path.isdir(absolute_path):
            zip_absolute_path = zip_directory(absolute_path, "/tmp")
        else:
            zip_absolute_path = zip_file(absolute_path, "/tmp")
        content_iterator = get_data_chunks(zip_absolute_path)
        return content_iterator

    def ping(self):
        """Simple ping to test the connection"""
        pass

    def release_token(self):
        self._session_manager.release_token(self._access_token)

class SumoRPCServer:
    """
    Class for interfacing between the SumoSimulator class and CommonRoad over RPC.
    """
    __rpc_module = 'cr2sumo_interface.sumo_interface'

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
        self.logger.setLevel(log_level)
        self._stop_event = threading.Event()
        signal.signal(signal.SIGINT, self.handle_signal)
        signal.signal(signal.SIGTERM, self.handle_signal)
        self._ip = '[::]'
        self._port = 50051
        self._address = "{}:{}".format(self._ip, self._port)
        self._request_handler = SumoRPCServer.RequestHandler(self)

    def __del__(self):
        """ Destruct the object """
        if not self._stop_event.is_set():
            self._stop_server()

    def handle_signal(self, signum, frame):
        """ Handling signal """
        if not self._stop_event.is_set():
            self._stop_server()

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

    def _stop_server(self):
        """Method to stop the server"""
        self._stop_event.set()

    @staticmethod
    def create_credentials() -> ServerCredentials:
        """Create gRPC credentials"""
        # read in key and certificate
        with open('sumo2cr/rpc/server.key', 'rb') as f:
            private_key = f.read()
        with open('sumo2cr/rpc/server.crt', 'rb') as f:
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
            'request_token': self._request_handler.create_request_handler(SumoRPCServer.RequestHandler.request_token, log_call=True),
            'release_token': self._request_handler.create_request_handler(SumoSimulationSession.release_token,
                                                                          log_call=True),
            'ping': self._request_handler.create_request_handler(SumoSimulationSession.ping, log_call=True),
            'stop_server': self._request_handler.create_request_handler(SumoRPCServer.RequestHandler.release_token, log_call=True),
            'upload_scenario':
                self._request_handler.create_client_streaming_handler(SumoSimulationSession.upload_scenario, log_call=True),
            'download_scenario':
                self._request_handler.create_server_streaming_handler(SumoSimulationSession.download_scenario,
                                                                      log_call=True),
            'generate_maps_from_cr_file': self._request_handler.create_request_handler(SumoSimulationSession.generate_maps_from_cr_file,
                                                                                       log_call=True)}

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
        sumo_interface_public_methods = [tup for tup in sumo_interface_methods if not tup[0].startswith('_')]
        for sumo_interface_public_method in sumo_interface_public_methods:
            rpc_method_handlers.update(
                {sumo_interface_public_method[0]:
                     self._request_handler.create_request_handler(sumo_interface_public_method[1], log_call=True)})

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

        sumo_interface_properties = inspect.getmembers(SumoSimulation, lambda a: not (inspect.isroutine(a)))
        sumo_interface_public_properties = [tup for tup in sumo_interface_properties if not tup[0].startswith('_')]
        for sumo_interface_public_variable in sumo_interface_public_properties:
            rpc_method_handlers.update(
                {sumo_interface_public_variable[0]:
                    self._request_handler.create_request_handler(
                        get_attribute(sumo_interface_public_variable[0]), log_call=False)})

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

        sumo_interface_public_variables = [attr for attr in vars(SumoSimulation()) if not attr.startswith("_")]
        for sumo_interface_public_variable in sumo_interface_public_variables:
            rpc_method_handlers.update(
                {sumo_interface_public_variable:
                    self._request_handler.create_request_handler(
                        get_attribute(sumo_interface_public_variable), log_call=False)})

        generic_handler = grpc.method_handlers_generic_handler(
            self.__rpc_module, rpc_method_handlers)
        server.add_generic_rpc_handlers((generic_handler,))

    class RequestHandler:
        """
        Class for creating gRPC request handlers
        """
        _EMPTY_MESSAGE = (None,)

        def __init__(self, rpc_server: 'SumoRPCServer'):
            self.sessions = dict()
            self._sessions_lock = threading.RLock()
            self._sessions_count = 0
            self._rpc_server = rpc_server

        def request_token(self) -> str:
            with self._sessions_lock:
                self._sessions_count += 1
                token = str(self._sessions_count)
                self.sessions[token] = SumoSimulationSession(token, self)
            return token

        def release_token(self, token: str):
            """Method to stop the server"""
            del self.sessions[token]
            if len(self.sessions) == 0:
                self._rpc_server._stop_server()

        def _grpc_unary_unary_call(self, func):
            """
            Function wrapper to get the method argument from the passed tuple and pack the result into tuple
            :param func: The function to be wrapped
            :param obj_to_bind: Object to which the function can be bounded
            """

            @wraps(func)
            def unary_unary_func(request, context):
                token = ""
                for key, value in context.invocation_metadata():
                    if key == "accesstoken":
                        token = value

                try:
                    obj_to_bind = self.sessions[token]
                except KeyError:
                    obj_to_bind = self

                func_to_call = partial(func, obj_to_bind)

                args = list(request)
                if len(args) == 1 and args[0] is None:
                    args = []
                ret_val = func_to_call(*args)

                if ret_val is None:
                    ret_val = SumoRPCServer.RequestHandler._EMPTY_MESSAGE
                return ret_val

            return unary_unary_func

        def _grpc_stream_unary_call(self, func):
            """
            Function wrapper to call the given function and pack the result into tuple
            :param func: The function to be wrapped
            :param obj_to_bind: Object to which the function can be bounded
            """

            @wraps(func)
            def stream_unary_func(request_iterator, context):
                token = ""
                for key, value in context.invocation_metadata():
                    if key == "accesstoken":
                        token = value

                try:
                    obj_to_bind = self.sessions[token]
                except KeyError:
                    obj_to_bind = self

                func_to_call = partial(func, obj_to_bind)

                ret_val = func_to_call(request_iterator)

                if ret_val is None:
                    ret_val = SumoRPCServer.RequestHandler._EMPTY_MESSAGE
                return ret_val

            return stream_unary_func

        def _grpc_unary_stream_call(self, func):
            """
            Function wrapper to call the given function and pack the result into tuple
            :param func: The function to be wrapped
            :param obj_to_bind: Object to which the function can be bounded
            """

            @wraps(func)
            def unary_stream_func(request, context):
                token = ""
                for key, value in context.invocation_metadata():
                    if key == "accesstoken":
                        token = value

                try:
                    obj_to_bind = self.sessions[token]
                except KeyError:
                    obj_to_bind = self

                func_to_call = partial(func, obj_to_bind)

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
                SumoRPCServer.logger.critical("Exception occurred during packing the object: {}".format(e))

        @staticmethod
        def _unpack(msg: bytes) -> object:
            """
            Unpacks the specified bytes message into specified object
            :param msg: The message to be unpacked
            """
            try:
                return pickle.loads(msg)
            except Exception as e:
                SumoRPCServer.logger.critical("Exception occurred during unpacking the messsage: {}".format(e))

        def create_request_handler(self, func_to_be_handled,
                                   log_call=False) -> RpcMethodHandler:
            """
            Function to create rpc request from function or member
            :param func_to_be_handled: The function to be handled
            :param obj_to_bind_during_handling: Object to which the function can be bounded
            """

            request_function = self._grpc_unary_unary_call(func_to_be_handled)
            if log_call:
                request_function = SumoRPCServer.Decorators.log_call(level=logging.DEBUG)(request_function)

            return grpc.unary_unary_rpc_method_handler(
                request_function,
                request_deserializer=self._unpack,
                response_serializer=self._pack)

        def create_client_streaming_handler(self, func_to_be_handled,
                                            log_call=False) -> RpcMethodHandler:
            """
            Function to create rpc request from function or member
            :param func_to_be_handled: The function to be handled
            :param obj_to_bind_during_handling: Object to which the function can be bounded
            """

            request_function = self._grpc_stream_unary_call(func_to_be_handled)
            if log_call:
                request_function = SumoRPCServer.Decorators.log_call(level=logging.DEBUG)(request_function)

            return grpc.stream_unary_rpc_method_handler(
                request_function,
                request_deserializer=self._unpack,
                response_serializer=self._pack)

        def create_server_streaming_handler(self, func_to_be_handled,
                                            log_call=False) -> RpcMethodHandler:
            """
            Function to create rpc request from function or member
            :param func_to_be_handled: The function to be handled
            :param obj_to_bind_during_handling: Object to which the function can be bounded
            """

            request_function = self._grpc_unary_stream_call(func_to_be_handled)
            if log_call:
                request_function = SumoRPCServer.Decorators.log_call(level=logging.DEBUG)(request_function)

            return grpc.unary_stream_rpc_method_handler(
                request_function,
                request_deserializer=self._unpack,
                response_serializer=self._pack)

def get_args():
    """Parse program arguments"""
    parser = argparse.ArgumentParser(
        description='RPC Server providing SUMO simulation functionalities for CommonRoad scenarios')
    parser.add_argument('--log_level', '-ll', type=str, help="Level of the logging",
                        choices=['debug', 'info', 'warning', 'error', 'critical'],
                        default="info")

    args = parser.parse_args()
    return args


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

    args = get_args()
    log_level = string_to_log_level(args.log_level)
    sumo_interface = SumoRPCServer(log_level)
    sumo_interface.serve()
