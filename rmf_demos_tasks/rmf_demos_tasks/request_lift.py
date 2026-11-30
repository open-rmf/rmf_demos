# Copyright 2024 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Request a lift to move somewhere."""

import argparse
import sys
from time import sleep
import uuid

import rclpy
from rclpy.executors import ExternalShutdownException

from rmf_lift_msgs.msg import LiftRequest


def main(argv=sys.argv):
    """Request a lift to move somewhere."""
    args_without_ros = rclpy.utilities.remove_ros_args(argv)

    parser = argparse.ArgumentParser(
        prog='request_lift',
        description=(
            'Request a lift to move to a destination floor and set its '
            'door state.'
        ),
        epilog=(
            'Examples:\n'
            '  request_lift Lift1 L1 open\n'
            '  request_lift Lift2 L3 closed'
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        'lift_name',
        type=str,
        help='Name of the lift (e.g. Lift1)',
    )
    parser.add_argument(
        'destination_floor',
        type=str,
        help='Desired destination floor (e.g. L1)',
    )
    parser.add_argument(
        'door_state',
        choices=['open', 'closed'],
        help="Desired door state: 'open' or 'closed'",
    )

    args = parser.parse_args(args_without_ros[1:])

    request = LiftRequest()
    request.lift_name = args.lift_name
    request.destination_floor = args.destination_floor
    request.session_id = 'lift_request#' + str(uuid.uuid1())

    if args.door_state == 'open':
        request.door_state = LiftRequest.DOOR_OPEN
    else:
        request.door_state = LiftRequest.DOOR_CLOSED

    rclpy.init(args=argv)
    node = rclpy.create_node('lift_request_publisher')
    try:
        publisher = node.create_publisher(LiftRequest, '/lift_requests', 10)
        for _ in range(5):
            publisher.publish(request)
            sleep(0.5)

        print(
            f'Sent 5 messages at 2 Hz requesting lift: {args.lift_name}, '
            f'to floor: {args.destination_floor}, '
            f'with door: {args.door_state}.'
        )
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
