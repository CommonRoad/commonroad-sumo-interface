import pickle
import io

from sumo_interface_pb2 import Any


def Pack(obj) -> Any:
    """Packs the specified message into current Any message."""
    f = io.BytesIO()
    pickle.dump(obj, f)
    value = f.getvalue()
    return Any(value=value)
    # pickle.dump(msg, self)


def Unpack(msg: Any):
    """Unpacks the current Any message into specified message."""
    f = io.BytesIO()
    f.write(msg.value)
    f.flush()
    f.seek(0,0)
    return pickle.load(f)
