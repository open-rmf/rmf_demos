#!/usr/bin/env python3

# Copyright 2021 Open Source Robotics Foundation, Inc.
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
"""Dispatch a loop task."""

import argparse
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter

from rmf_task_msgs.msg import Loop
from rmf_task_msgs.msg import TaskType
from rmf_task_msgs.srv import SubmitTask

###############################################################################


class TaskRequester:
    """Task requester."""

    def __init__(self, argv=sys.argv):
        """Initialize a task requester."""
        parser = argparse.ArgumentParser()
        parser.add_argument(
            '-s', '--start', required=True, type=str, help='Start waypoint'
        )
        parser.add_argument(
            '-f', '--finish', required=True, type=str, help='Finish waypoint'
        )
        parser.add_argument(
            '-n',
            '--loop_num',
            help='Number of loops to perform',
            type=int,
            default=1,
        )
        parser.add_argument(
            '-st',
            '--start_time',
            help='Start time from now in secs, default: 0',
            type=int,
            default=0,
        )
        parser.add_argument(
            '-pt',
            '--priority',
            help='Priority value for this request',
            type=int,
            default=0,
        )
        parser.add_argument(
            '--use_sim_time',
            action='store_true',
            help='Use sim time, default: false',
        )
        parser.add_argument(
            '--timeout',
            type=float,
            default=5.0,
            help='Timeout in seconds to wait for a response, default: 5.0',
        )

        self.args = parser.parse_args(argv[1:])
        self.node = rclpy.create_node('task_requester')
        self.submit_task_srv = self.node.create_client(
            SubmitTask, '/submit_task'
        )

        self.node.get_logger().warn(
            '[Deprecation warning] use `dispatch_patrol` instead'
        )

        # enable ros sim time
        if self.args.use_sim_time:
            self.node.get_logger().info('Using Sim Time')
            param = Parameter('use_sim_time', Parameter.Type.BOOL, True)
            self.node.set_parameters([param])

    def generate_task_req_msg(self):
        """Generate a task request message."""
        req_msg = SubmitTask.Request()
        req_msg.description.task_type.type = TaskType.TYPE_LOOP

        loop = Loop()
        loop.num_loops = self.args.loop_num
        loop.start_name = self.args.start
        loop.finish_name = self.args.finish
        req_msg.description.loop = loop

        ros_start_time = self.node.get_clock().now().to_msg()
        ros_start_time.sec += self.args.start_time
        req_msg.description.start_time = ros_start_time

        req_msg.description.priority.value = self.args.priority
        return req_msg

    def main(self):
        """Dispatch a loop task."""
        if not self.submit_task_srv.wait_for_service(
            timeout_sec=self.args.timeout
        ):
            self.node.get_logger().error('Dispatcher Node is not available')
            return 1

        rclpy.spin_once(self.node, timeout_sec=1.0)
        req_msg = self.generate_task_req_msg()
        print(f'\nGenerated loop request: \n {req_msg}\n')
        self.node.get_logger().info('Submitting Loop Request')

        try:
            future = self.submit_task_srv.call_async(req_msg)
            rclpy.spin_until_future_complete(
                self.node, future, timeout_sec=self.args.timeout
            )
            response = future.result()
            if response is None:
                self.node.get_logger().error('/submit_task srv call failed')
                return 1
            elif not response.success:
                self.node.get_logger().error(
                    'Dispatcher node failed to accept task'
                )
                return 1
            else:
                self.node.get_logger().info(
                    'Request was successfully submitted '
                    f'and assigned task_id: [{response.task_id}]'
                )
                return 0
        except Exception as e:
            self.node.get_logger().error('Error! Submit Srv failed %r' % (e,))
            return 1


###############################################################################


def main(argv=sys.argv):
    """Dispatch a loop task."""
    args_without_ros = rclpy.utilities.remove_ros_args(argv)
    rclpy.init(args=argv)
    task_requester = None
    rc = 1
    try:
        task_requester = TaskRequester(args_without_ros)
        rc = task_requester.main()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if task_requester is not None:
            task_requester.node.destroy_node()
        rclpy.try_shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main(sys.argv))
