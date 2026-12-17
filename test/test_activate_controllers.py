"""Startup activation uses one strict group and closes its direct ROS owner."""
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

import pytest

from bringup import activate_controllers
from controller_manager_msgs.srv import SwitchController


@pytest.mark.parametrize('succeeded', [True, False])
def test_activation_group_and_owner_cleanup(monkeypatch, succeeded):
    owner = MagicMock()
    direct = Mock(return_value=owner)
    switch = Mock(return_value=SimpleNamespace(ok=succeeded, message='activation failed'))
    monkeypatch.setattr(activate_controllers, 'DirectNode', direct)
    monkeypatch.setattr(activate_controllers, 'switch_controllers', switch)
    args = ['--controller-manager', '/test_manager', 'arm', 'vehicle']
    if succeeded:
        activate_controllers.main(args)
    else:
        with pytest.raises(SystemExit, match='activation failed'):
            activate_controllers.main(args)
    switch.assert_called_once_with(owner.__enter__.return_value, '/test_manager', [],
        ['arm', 'vehicle'], SwitchController.Request.STRICT, False, 5.0)
    owner.__exit__.assert_called_once()
