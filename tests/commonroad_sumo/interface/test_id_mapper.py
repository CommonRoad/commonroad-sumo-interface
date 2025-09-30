import pytest

from commonroad_sumo.errors import SumoInterfaceError
from commonroad_sumo.interface.id_mapper import IdMapper


def test_id_mapper_returns_correctly_mapped_ids():
    ids = [("foo", 1), ("2", 0), ("egoVehicle-1", 1279), ("", -1)]
    for id_ in ids:
        id_mapper = IdMapper()
        assert not id_mapper.has_cr2sumo(id_[1])
        assert not id_mapper.has_sumo2cr(id_[0])

        assert id_mapper.sumo2cr(id_[0]) is None
        assert id_mapper.cr2sumo(id_[1]) is None

        id_mapper.insert_mapping(id_[0], id_[1])

        assert id_mapper.has_cr2sumo(id_[1])
        assert id_mapper.has_sumo2cr(id_[0])

        assert id_mapper.sumo2cr(id_[0]) == id_[1]
        assert id_mapper.cr2sumo(id_[1]) == id_[0]


def test_id_mapper_new_sumo_id_from_cr_id():
    cr_ids = [12345, -1, 0]
    for cr_id in cr_ids:
        id_mapper = IdMapper()
        assert not id_mapper.has_cr2sumo(cr_id)
        sumo_id = id_mapper.new_sumo_id_from_cr_id(cr_id)
        assert id_mapper.has_cr2sumo(cr_id)
        assert id_mapper.has_sumo2cr(sumo_id)

        with pytest.raises(SumoInterfaceError):
            id_mapper.new_sumo_id_from_cr_id(cr_id)


def test_id_mapper_new_cr_id_from_sumo_id():
    sumo_ids = ["None", "34", "vehicle"]
    for sumo_id in sumo_ids:
        id_mapper = IdMapper()
        assert not id_mapper.has_sumo2cr(sumo_id)
        cr_id = id_mapper.new_cr_id_from_sumo_id(sumo_id)
        assert id_mapper.has_sumo2cr(sumo_id)
        assert id_mapper.has_cr2sumo(cr_id)

        with pytest.raises(SumoInterfaceError):
            id_mapper.new_cr_id_from_sumo_id(sumo_id)
