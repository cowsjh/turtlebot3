"""Fan-out for parallel mode: a commander sends each command to the sim robot too, at the same time as to the real one.
The sim then runs from the original command, as the real robot does, instead of from the real robot's reference
relayed after the fact (twin/parallel.py without --fanout: 40-80 ms behind, 2026-12-01). The Wi-Fi / Pi link the real
command crosses is what run_virtual.py --command-delay stands for.

    twin = Twin()                                    # the sim's domain (parallel.py's --sim-domain default)
    twin.send_goal(FollowJointTrajectory, '/arm_controller/follow_joint_trajectory', goal)
    twin.publish(TwistStamped, '/cmd_vel', msg)      # header.stamp restamped on the sim's clock
    twin.stop()

measure/scripts/run.py --twin uses it; start parallel.py with --fanout then, so it does not relay the same commands.
"""
import copy
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

SIM_DOMAIN = 30


class Twin:
    def __init__(self, domain=SIM_DOMAIN):
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=domain)
        self.node = rclpy.create_node('twin_fanout', context=self.ctx,
                                      parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.executor = SingleThreadedExecutor(context=self.ctx)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self.clients, self.pubs = {}, {}
        end = time.monotonic() + 20.0
        while self.node.get_clock().now().nanoseconds == 0:  # stamps need the sim's /clock
            if time.monotonic() > end:
                raise RuntimeError(f'no /clock on domain {domain} after 20 s: is the sim up?')
            time.sleep(0.05)

    def send_goal(self, action_type, name, goal):
        """Fire and forget: the real robot's result is the one the commander waits for."""
        if name not in self.clients:
            self.clients[name] = ActionClient(self.node, action_type, name)
            if not self.clients[name].wait_for_server(timeout_sec=10.0):
                raise RuntimeError(f'no {name} on the sim')
        self.clients[name].send_goal_async(goal)

    def publish(self, msg_type, topic, msg):
        if topic not in self.pubs:
            self.pubs[topic] = self.node.create_publisher(msg_type, topic, 10)
        if hasattr(msg, 'header'):  # e.g. diff_drive_controller drops a cmd_vel older than its timeout
            msg = copy.deepcopy(msg)
            msg.header.stamp = self.node.get_clock().now().to_msg()
        self.pubs[topic].publish(msg)

    def stop(self):
        self.executor.shutdown()
        self.thread.join(timeout=2)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)
