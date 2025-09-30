import pytest

from commonroad_sumo.helpers import (
    _get_binary_path,
    _get_binary_path_from_sumo_home,
    _get_binary_path_with_which,
    get_path_for_sumo_application,
    get_path_for_sumo_tool,
    get_sumo_binary_path,
    get_sumo_gui_binary_path,
)


def test_get_binary_path_from_sumo_home_fails_if_sumo_home_is_not_set(mocker):
    mocker.patch("commonroad_sumo.helpers.os.getenv", return_value=None)
    assert _get_binary_path_from_sumo_home("sumo") is None
    assert _get_binary_path_from_sumo_home("sumo-gui") is None


def test_get_binary_path_from_sumo_home_fails_if_sumo_home_is_not_a_valid_path(mocker):
    mocker.patch("commonroad_sumo.helpers.os.getenv", return_value="./nonexistent")
    assert _get_binary_path_from_sumo_home("sumo") is None
    assert _get_binary_path_from_sumo_home("sumo-gui") is None


def test_get_binary_path_with_which_fails_if_which_returns_empty_path(mocker):
    mocker.patch("commonroad_sumo.helpers.shutil.which", return_value="")
    assert _get_binary_path_with_which("sumo") is None
    assert _get_binary_path_with_which("sumo-gui") is None


def test_get_sumo_gui_binary_path_returns_correct_path_from_which(mocker):
    mocker.patch(
        "commonroad_sumo.helpers.shutil.which", return_value="/usr/bin/sumo-gui"
    )
    assert str(get_sumo_gui_binary_path()) == "/usr/bin/sumo-gui"


def test_get_sumo_binary_path_returns_correct_path_from_which(mocker):
    mocker.patch("commonroad_sumo.helpers.shutil.which", return_value="/usr/bin/sumo")
    assert str(get_sumo_binary_path()) == "/usr/bin/sumo"


def test_get_binary_path_raises(mocker):
    mocker.patch(
        "commonroad_sumo.helpers._get_binary_path_with_which", return_value=None
    )
    mocker.patch(
        "commonroad_sumo.helpers._get_binary_path_from_sumo_home", return_value=None
    )
    with pytest.raises(RuntimeError):
        _get_binary_path("sumo")


def test_get_path_for_sumo_application_gets_correct_path_for_application():
    binary_path = get_path_for_sumo_application("netconvert")
    assert binary_path.exists()


def test_get_path_for_sumo_tool_raises_if_sumo_home_is_not_set(mocker):
    mocker.patch("commonroad_sumo.helpers.os.getenv", return_value=None)
    with pytest.raises(RuntimeError):
        get_path_for_sumo_tool("randomTrips")

    with pytest.raises(RuntimeError):
        get_path_for_sumo_tool("randomTrips.py")


def test_get_path_for_sumo_tool_gets_correct_path_for_tool_name():
    tool_path = get_path_for_sumo_tool("randomTrips")
    assert tool_path.exists()
    tool_path = get_path_for_sumo_tool("randomTrips.py")
    assert tool_path.exists()


def test_get_path_for_sumo_tool_correctly_searchs_in_categories():
    with pytest.raises(RuntimeError):
        get_path_for_sumo_tool("cutTrips")

    tool_path = get_path_for_sumo_tool("cutTrips", category="route")
    assert tool_path.exists()
