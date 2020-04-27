from concurrent import futures
import threading

import pickle
import grpc
from functools import wraps
from functools import partial
import inspect

from sumo2cr.interface.sumo_simulation import SumoSimulation

__author__ = "Peter Kocsis"
__copyright__ = "TUM Cyber-Physical Systems Group"
__credits__ = ["ZIM Projekt ZF4086007BZ8"]
__version__ = "1.0.0"
__maintainer__ = "Peter Kocsis"
__email__ = "commonroad-i06@in.tum.de"
__status__ = "Testing"


def log_call(func):
    """
    Logging decorator
    :param func: The function which call need to be logged
    """
    @wraps(func)
    def logged_call(*args, **kwargs):
        print(func.__qualname__ + " called")
        return func(*args, *kwargs)

    return logged_call


class SumoRPCServer:
    """
    Class for interfacing between the SumoSimulator class and CommonRoad over RPC.
    """

    def __init__(self):
        """Init empty object"""
        self._ip = '[::]'
        self._port = 50051
        self._address = "{}:{}".format(self._ip, self._port)
        self._module_name = 'sumointerface.SumoInterface'
        self._sumo_sim = SumoSimulation()

    def __del__(self):
        """Destruct the object"""
        self.stop_server()

    def serve(self):
        """Starting the serve over RPC"""
        self._stop_event = threading.Event()
        server = grpc.server(futures.ThreadPoolExecutor(max_workers=10))
        self.register_sumo_interface_methods_to_server(server)
        self.register_sumo_interface_properties_to_server(server)
        self.register_helper_methods_to_server(server)
        server.add_insecure_port(self._address)
        server.start()
        print("SumoSimulation server started, listening on " + self._address)
        self._stop_event.wait()
        server.stop(grace=1)

    def register_helper_methods_to_server(self, server):
        """
        Registering helper methods for the RPC server
        :param server: The rpc server to which the methods will be registered
        """
        rpc_method_handlers = {}
        class_method = unpack_tuple_parameters(self.stop_server)
        rpc_method_handler = grpc.unary_unary_rpc_method_handler(
            class_method,
            request_deserializer=unpack,
            response_serializer=pack,
        )
        rpc_method_handlers.update({'stop_server': rpc_method_handler})

        class_method = unpack_tuple_parameters(self.ping)
        rpc_method_handler = grpc.unary_unary_rpc_method_handler(
            class_method,
            request_deserializer=unpack,
            response_serializer=pack,
        )
        rpc_method_handlers.update({'ping': rpc_method_handler})

        generic_handler = grpc.method_handlers_generic_handler(
            self._module_name, rpc_method_handlers)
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
            class_method_with_tuples = unpack_tuple_parameters(sumo_interface_public_method[1], self._sumo_sim)
            rpc_method_handler = grpc.unary_unary_rpc_method_handler(
                class_method_with_tuples,
                request_deserializer=unpack,
                response_serializer=pack,
            )
            rpc_method_handlers.update({sumo_interface_public_method[0]: rpc_method_handler})

        generic_handler = grpc.method_handlers_generic_handler(
            self._module_name, rpc_method_handlers)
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
            sumo_interface_public_variable_name = sumo_interface_public_variable[0]
            class_method_with_tuples = unpack_tuple_parameters(
                partial(getattr, self._sumo_sim, sumo_interface_public_variable_name))
            rpc_method_handler = grpc.unary_unary_rpc_method_handler(
                class_method_with_tuples,
                request_deserializer=unpack,
                response_serializer=pack,
            )
            rpc_method_handlers.update({sumo_interface_public_variable[0]: rpc_method_handler})

        generic_handler = grpc.method_handlers_generic_handler(
            self._module_name, rpc_method_handlers)
        server.add_generic_rpc_handlers((generic_handler,))

    @log_call
    def ping(self):
        """Simple ping to test the connection"""
        pass

    @log_call
    def stop_server(self):
        """Method to stop the server"""
        self._stop_event.set()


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
    return pickle.dumps(obj)


def unpack(msg: bytes) -> object:
    """
    Unpacks the specified bytes message into specified object
    :param msg: The message to be unpacked
    """
    return pickle.loads(msg)


if __name__ == '__main__':
    sumo_interface = SumoRPCServer()
    sumo_interface.serve()
    print("SumoServer terminated")
