"""Activate the startup controller group without starting a discovery daemon."""
import argparse

from controller_manager import switch_controllers
from controller_manager_msgs.srv import SwitchController
from ros2cli.node.direct import DirectNode


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller-manager', default='/controller_manager')
    parser.add_argument('controllers', nargs='+')
    args = parser.parse_args(argv)
    # Reuse the ROS direct-node lifetime and controller-manager service API.
    # NodeStrategy in the ros2 control CLI implicitly starts a persistent daemon.
    with DirectNode(args, node_name='startup_controller_activation') as node:
        response = switch_controllers(node, args.controller_manager, [],
            args.controllers, SwitchController.Request.STRICT, False, 5.0)
        if not response.ok:
            raise SystemExit(response.message)
        node.get_logger().info('Startup controller group activated')


if __name__ == '__main__':
    main()
