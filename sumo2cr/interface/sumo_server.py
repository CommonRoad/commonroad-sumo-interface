from concurrent import futures
import threading
import logging
import signal
import pickle
import grpc
from functools import wraps
from functools import partial
import inspect

from sumo2cr.interface.sumo_simulation import SumoSimulation

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "0.3.0"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Integration"


class SumoRPCServer:
    """
    Class for interfacing between the SumoSimulator class and CommonRoad over RPC.
    """
    __rpc_module = 'cr2sumo_interface.sumo_interface'

    logger = logging.getLogger(__rpc_module)
    logger.setLevel(logging.INFO)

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

    def __init__(self):
        """Init empty object"""
        signal.signal(signal.SIGINT, self.handle_signal)
        signal.signal(signal.SIGTERM, self.handle_signal)
        self._ip = '[::]'
        self._port = 50051
        self._address = "{}:{}".format(self._ip, self._port)
        self._sumo_sim = SumoSimulation()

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
        self._stop_event = threading.Event()
        server = grpc.server(futures.ThreadPoolExecutor(max_workers=10))
        self.register_helper_methods_to_server(server)
        self.register_sumo_interface_methods_to_server(server)
        self.register_sumo_interface_properties_to_server(server)
        server.add_insecure_port(self._address)
        server.start()
        self.logger.info("SumoSimulation server started, listening on port {}".format(self._port))
        self._stop_event.wait()
        server.stop(grace=1)

    def register_helper_methods_to_server(self, server):
        """
        Registering helper methods for the RPC server
        :param server: The rpc server to which the methods will be registered
        """
        rpc_method_handlers = {'stop_server': self.create_request_handler(self.stop_server),
                               'ping': self.create_request_handler(self.ping)}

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
                     self.create_request_handler(sumo_interface_public_method[1], self._sumo_sim)})

        generic_handler = grpc.method_handlers_generic_handler(
            self.__rpc_module, rpc_method_handlers)
        server.add_generic_rpc_handlers((generic_handler,))

    def register_sumo_interface_properties_to_server(self, server):
        """
        Registering the properties of the SumoSimulator for the RPC server
        :param server: The rpc server to which the methods will be registered
        """
        rpc_method_handlers = {}

        sumo_interface_variables = inspect.getmembers(SumoSimulation, lambda a: not (inspect.isroutine(a)))
        sumo_interface_public_variables = [tup for tup in sumo_interface_variables if not tup[0].startswith('_')]
        for sumo_interface_public_variable in sumo_interface_public_variables:
            rpc_method_handlers.update(
                {sumo_interface_public_variable[0]:
                     self.create_request_handler(partial(getattr, self._sumo_sim, sumo_interface_public_variable[0]))})

        generic_handler = grpc.method_handlers_generic_handler(
            self.__rpc_module, rpc_method_handlers)
        server.add_generic_rpc_handlers((generic_handler,))

    def create_request_handler(self, func_to_be_handled, obj_to_bind_during_handling=None):
        """
        Function to create rpc request from function or member
        :param func_to_be_handled: The function to be handled
        :param obj_to_bind_during_handling: Object to which the function can be bounded
        """

        def unpack_tuple_parameters(func, obj_to_bind=None):
            """
            Function wrapper to get the method argument from the passed tuple
            :param func: The function to be wrapped
            :param obj_to_bind: Object to which the function can be bounded
            """
            empty_message = (None,)

            @wraps(func)
            def unpack_tuples_and_call(request, context):
                if obj_to_bind is not None:
                    func_to_call_unpacked = partial(func, obj_to_bind)
                else:
                    func_to_call_unpacked = func

                args = list(request)
                if len(args) == 1 and args[0] is None:
                    args = []

                ret_val = func_to_call_unpacked(*args)
                if ret_val is None:
                    ret_val = empty_message
                return ret_val

            return unpack_tuples_and_call

        def pack(obj) -> bytes:
            """
            Packs the specified object into bytes message
            :param obj: The object to be packed
            """
            try:
                return pickle.dumps(obj)
            except Exception as e:
                self.logger.critical("Exception occurred during packing the object: {}".format(e))

        def unpack(msg: bytes) -> object:
            """
            Unpacks the specified bytes message into specified object
            :param msg: The message to be unpacked
            """
            try:
                return pickle.loads(msg)
            except Exception as e:
                self.logger.critical("Exception occurred during unpacking the messsage: {}".format(e))

        request_function = unpack_tuple_parameters(func_to_be_handled, obj_to_bind_during_handling)
        return grpc.unary_unary_rpc_method_handler(
            request_function,
            request_deserializer=unpack,
            response_serializer=pack)

    @Decorators.log_call(level=logging.DEBUG)
    def ping(self):
        """Simple ping to test the connection"""
        pass

    @Decorators.log_call(level=logging.DEBUG)
    def stop_server(self):
        """Method to stop the server"""
        self._stop_event.set()


if __name__ == '__main__':
    sumo_interface = SumoRPCServer()
    sumo_interface.serve()
    logging.info("SumoServer terminated")
