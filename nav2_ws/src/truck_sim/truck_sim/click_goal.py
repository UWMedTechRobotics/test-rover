"""Gazebo GUI ground clicks -> Nav2 NavigateToPose goals for the truck (adapted from the boat).

Gazebo transport (from the TruckClickToNavigate GUI plugin):
  /truck_nav/click_goal/world   gz.msgs.Vector3d  click on the ground plane z = 0, world frame
  /truck_nav/click_goal/stop    gz.msgs.Boolean   Stop button
  /truck_nav/click_goal/status  gz.msgs.StringMsg status line shown in the panel (1 Hz + on change)

Arrival heading: candidates are planned with Nav2's planner (Hybrid-A*, no driving) and the
shortest real path is sent (reverse metres count double), so the truck does not loop to reach
an arbitrary heading. Forward-only planning is tried first; the reverse-capable planner only
when no heading has a forward path (otherwise it adds small reverse jogs to normal paths).

Sensor-only inputs: the truck pose comes from TF map -> base_link (the EKF on LiDAR odometry +
BNO055), obstacles from Nav2's LiDAR global costmap. The click is converted to `map` with the
declared start pose (truck.yaml spawn), the same convention localization uses. No simulator
state is read. Each goal arms through /nav/arm; arrival, failure and Stop disarm.
"""
import math
import queue
import time

import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.vector3d_pb2 import Vector3d
from gz.transport13 import Node as GzNode
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener

from .click_geometry import best_arrival_heading, goal_problem, path_cost, world_to_map

GZ_PREFIX = '/truck_nav/click_goal'
NAV_RESULT = {4: 'arrived', 5: 'cancelled', 6: 'aborted by Nav2'}


class ClickGoal(Node):
    def __init__(self):
        super().__init__('truck_click_goal')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.start = (float(p('start_x', 0.0)), float(p('start_y', 0.0)),
                      float(p('start_yaw', 0.0)))
        self.costmap_topic = p('costmap_topic', '/global_costmap/costmap')
        self.clearance = float(p('goal_clearance', 0.08))
        self.turning_radius = float(p('min_turning_radius', 0.40))
        self.footprint = tuple(float(v) for v in p('footprint', [-0.04, 0.23, 0.09]))
        self.events = queue.Queue(maxsize=16)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.action = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.planner_id = p('planner_id', 'GridBased')  # forward only (Dubins)
        # Tried only when no heading has a forward path; '' = never reverse.
        self.reverse_planner_id = p('reverse_planner_id', 'GridBasedReverse')
        self.arm = self.create_client(SetBool, '/nav/arm')
        self.grid = None
        self.goal_handle = None
        self.goal_xy = None
        self.busy = False
        self.generation = 0
        self.last_feedback = 0.0
        self.text = 'Ready: switch on "Click to navigate", then click the floor.'
        self.create_subscription(OccupancyGrid, self.costmap_topic, self.on_costmap, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE))
        self.gz = GzNode()
        self.status_pub = self.gz.advertise(GZ_PREFIX + '/status', StringMsg)
        self.gz.subscribe(Vector3d, GZ_PREFIX + '/world', self.on_click)
        self.gz.subscribe(Boolean, GZ_PREFIX + '/stop', self.on_stop)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self.tick, clock=steady)
        self.create_timer(1.0, self.publish_status, clock=steady)
        self.get_logger().info(f'Click bridge on gz {GZ_PREFIX}/*; start pose {self.start}; '
                               f'obstacles from {self.costmap_topic}')

    # Gazebo transport callbacks run on their own thread: only queue events here.
    def put(self, event):
        try:
            self.events.put_nowait(event)
        except queue.Full:
            pass

    def on_click(self, msg):
        self.put(('goal', (msg.x, msg.y)))

    def on_stop(self, msg):
        if msg.data:
            while True:  # Stop takes priority over queued clicks.
                try:
                    self.events.get_nowait()
                except queue.Empty:
                    break
            self.put(('stop', None))

    def on_costmap(self, msg):
        self.grid = msg

    def status(self, text):
        self.text = text
        self.get_logger().info(text)
        self.publish_status()

    def publish_status(self):
        self.status_pub.publish(StringMsg(data=self.text))

    def truck_pose(self):
        """(x, y, yaw) of base_link in map from localization TF, or None if unavailable/stale."""
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        age = (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
        if age > 1.0:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def tick(self):
        try:
            kind, value = self.events.get_nowait()
        except queue.Empty:
            return
        if kind == 'stop':
            self.generation += 1
            if self.goal_handle:
                self.goal_handle.cancel_goal_async()
                self.goal_handle = None
            if self.arm.service_is_ready():
                self.arm.call_async(SetBool.Request(data=False))
            self.busy = False
            self.status('Stopped: goal cancelled and truck disarmed.')
            return
        if self.busy:
            self.status('Still waiting for Nav2 to answer the last click. Try again, or Stop.')
            return
        try:
            x, y = world_to_map(*value, *self.start)
        except ValueError as error:
            self.status(f'Rejected click: {error}.')
            return
        where = f'({x:.2f}, {y:.2f}) m'
        pose = self.truck_pose()
        if pose is None:
            self.status(f'Rejected {where}: no fresh truck pose from localization (TF map -> base_link).')
            return
        if self.grid is None or self.grid.header.frame_id != 'map':
            self.status(f'Rejected {where}: LiDAR costmap not received yet.')
            return
        info = self.grid.info
        grid = dict(origin_x=info.origin.position.x, origin_y=info.origin.position.y,
                    resolution=info.resolution, width=info.width, height=info.height,
                    data=self.grid.data)
        problem = goal_problem(grid, x, y, self.clearance)
        if problem:
            self.status(f'Rejected {where}: {problem}.')
            return
        if not self.action.server_is_ready() or not self.arm.service_is_ready():
            self.status(f'Rejected {where}: Nav2 or the arming service is not available.')
            return
        if not self.planner.server_is_ready():
            self.status(f'Rejected {where}: the Nav2 planner is not available.')
            return
        # Arrival heading candidates: the Dubins-best heading (shortest forward-only path, free
        # footprint at the goal) plus every 45 deg. Each is planned with Hybrid-A* and the
        # shortest real path wins. A fixed heading forced loops or made goals unreachable.
        best = best_arrival_heading(pose, (x, y), self.turning_radius, grid, self.footprint)
        headings = [best] + [h for h in (math.radians(d) for d in range(-180, 180, 45))
                             if abs(math.remainder(h - best, 2 * math.pi)) > math.radians(10)]
        self.generation += 1
        generation = self.generation
        self.busy = True
        if self.goal_handle:
            # Cancel first: the planner serves one request at a time, so planning candidates
            # while the navigator is replanning would interrupt it.
            previous, self.goal_handle = self.goal_handle, None
            previous.cancel_goal_async().add_done_callback(
                lambda f: self.after_cancel(f, x, y, headings, generation))
        else:
            self.choose_heading(x, y, headings, [], generation)

    def planners(self):
        return [self.planner_id] + ([self.reverse_planner_id] if self.reverse_planner_id else [])

    def after_cancel(self, future, x, y, headings, generation):
        if generation != self.generation:
            return
        if not future.result().goals_canceling:
            self.busy = False
            self.status('Could not cancel the previous goal. Press Stop truck, then click again.')
            return
        self.choose_heading(x, y, headings, [], generation)

    def choose_heading(self, x, y, headings, results, generation, phase=0):
        """Plan each candidate heading in turn (async); then drive the shortest one.

        phase 0 uses the forward-only planner; phase 1 (reverse allowed) runs only if no heading
        had a forward path."""
        if generation != self.generation:
            return
        planners = self.planners()
        if len(results) < len(headings):
            yaw = headings[len(results)]
            if not results:
                kind = 'with reversing' if phase else 'forward'
                self.status(f'Destination ({x:.2f}, {y:.2f}) m: planning {len(headings)} arrival '
                            f'headings ({kind})...')
            goal = ComputePathToPose.Goal()
            goal.goal.header.frame_id = 'map'
            goal.goal.pose.position.x, goal.goal.pose.position.y = x, y
            goal.goal.pose.orientation.z, goal.goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            goal.planner_id = planners[phase]
            goal.use_start = False

            def done(handle_future):
                handle = handle_future.result()
                if not handle.accepted:
                    results.append(math.inf)
                    self.choose_heading(x, y, headings, results, generation, phase)
                    return
                handle.get_result_async().add_done_callback(lambda f: finished(f))

            def finished(result_future):
                poses = result_future.result().result.path.poses
                length = path_cost(poses) if poses else math.inf
                results.append(length)
                self.choose_heading(x, y, headings, results, generation, phase)

            self.planner.send_goal_async(goal).add_done_callback(done)
            return
        length, yaw = min(zip(results, headings))
        if not math.isfinite(length) and phase + 1 < len(planners):
            self.choose_heading(x, y, headings, [], generation, phase + 1)
            return
        if not math.isfinite(length):
            self.busy = False
            self.status(f'Rejected ({x:.2f}, {y:.2f}) m: no path found from here '
                        f'(tried {len(headings)} arrival headings). Try a goal with more room.')
            return
        self.get_logger().info(f'Heading {math.degrees(yaw):.0f} deg, {planners[phase]}, path cost {length:.2f} m '
                               f'(candidates: {[round(v, 2) for v in results]})')
        self.request(x, y, yaw, generation)

    def request(self, x, y, yaw, generation):
        self.status(f'Destination ({x:.2f}, {y:.2f}) m: arming...')
        self.arm.call_async(SetBool.Request(data=True)).add_done_callback(
            lambda f: self.armed(f, x, y, yaw, generation))

    def armed(self, future, x, y, yaw, generation):
        if generation != self.generation:
            self.arm.call_async(SetBool.Request(data=False))  # Stop pressed while arming.
            return
        response = future.result()
        if not response.success:
            self.busy = False
            self.status(f'Cannot drive to ({x:.2f}, {y:.2f}) m: arming refused: {response.message}')
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.action.send_goal_async(goal, feedback_callback=self.on_feedback).add_done_callback(
            lambda f: self.accepted(f, x, y, generation))

    def accepted(self, future, x, y, generation):
        handle = future.result()
        if generation != self.generation:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        self.busy = False
        if not handle.accepted:
            self.arm.call_async(SetBool.Request(data=False))
            self.status(f'Nav2 rejected destination ({x:.2f}, {y:.2f}) m. Truck disarmed.')
            return
        self.goal_handle, self.goal_xy = handle, (x, y)
        self.status(f'Driving to ({x:.2f}, {y:.2f}) m. Click to redirect, Stop truck to cancel.')
        handle.get_result_async().add_done_callback(lambda f: self.finished(f, generation))

    def on_feedback(self, msg):
        now = time.monotonic()
        if self.goal_xy is None or now - self.last_feedback < 1.0:
            return
        self.last_feedback = now
        x, y = self.goal_xy
        self.text = (f'Driving to ({x:.2f}, {y:.2f}) m: {msg.feedback.distance_remaining:.2f} m '
                     f'to go, {msg.feedback.number_of_recoveries} recoveries.')
        self.publish_status()

    def finished(self, future, generation):
        if generation != self.generation:
            return
        self.goal_handle, xy, self.goal_xy = None, self.goal_xy, None
        response = future.result()
        self.arm.call_async(SetBool.Request(data=False))
        where = f'({xy[0]:.2f}, {xy[1]:.2f}) m' if xy else 'destination'
        # error_code / error_msg exist only in Jazzy's NavigateToPose result (empty on Humble).
        code = getattr(response.result, 'error_code', 0)
        if response.status == 4 and code == 0:
            self.status(f'SUCCESS: arrived at {where}. Truck disarmed; click again to continue.')
        else:
            why = getattr(response.result, 'error_msg', '') or NAV_RESULT.get(
                response.status, f'status {response.status}')
            self.status(f'FAILED to reach {where}: {why} (error code {code}). Truck disarmed.')


def main():
    rclpy.init()
    node = ClickGoal()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
