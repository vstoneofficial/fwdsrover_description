#!/usr/bin/env python3
from ctypes import c_float
import math
import signal
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from rclpy.parameter import Parameter


# WRC071 uses single-precision degrees. Its LKT motor reports and accepts
# hundredths of a motor degree, before the 6:1 and 1.625:1 reductions.
def _f32(value):
    return c_float(value).value


def _lb_output(speed):
    motor = _f32(_f32(math.degrees(speed)) * 1.625)
    counts = int(_f32(_f32(motor * 100) * 6))
    return math.radians(counts / 975.)


def _lb_speed(goal, angle, old, gain, limit, acceleration, dt):
    # Use the servo sign for the zero-error minimum. Retain the unquantized
    # command for the next slew comparison, as in moveSteerPosV.
    error = _f32(math.degrees(angle - goal))
    speed = max(-math.degrees(limit), min(math.degrees(limit), _f32(error * gain)))
    if abs(speed) < .01:
        speed = .01 if speed >= 0 else -.01
    prev = _f32(-math.degrees(old))
    step = _f32(math.degrees(acceleration) * dt)
    if abs(speed) > abs(prev) and abs(speed - prev) > step:
        speed = prev + math.copysign(step, speed - prev)
    return -math.radians(_f32(speed))


def lb_targets(units, command, current, measured, previous):
    """WRC071 RUN. Model order FL, FR, RR, RL. Speeds are physical m/s."""
    vx, vy, yaw = command
    angles, speeds = [], []
    for i, unit in enumerate(units):
        x, y = unit['pivot']
        # Calibrated joint bounds are mount +/- half of the servo travel.
        mount = (unit['upper'] + unit['lower']) / 2
        center = (unit['upper'] - unit['lower']) / 2
        if vx or vy:
            dx, dy = vx - yaw*y, vy + yaw*x
            speed = math.hypot(dx, dy)
            servo = center + mount - math.atan2(dy, dx) % math.tau
            while servo > math.radians(260):
                servo -= math.pi
                speed = -speed
            while servo < math.radians(80):
                servo += math.pi
                speed = -speed
            goal = center + mount - servo
        else:
            goal = mount if yaw else previous[i]
            speed = yaw * math.hypot(x, y) * (-1 if y > 0 else 1)
        angles.append(goal)
        speeds.append(speed)
    for i, goal in enumerate(angles):
        error = abs(current[i] - goal)
        if error > math.radians(20):
            speeds = [0.] * 4
        if abs(measured[i]) > .2 and error > math.radians(15):
            angles[i] = current[i]
            speeds = [0.] * 4
    return angles, speeds


def lb_units(description):
    """Read the Classic controller's joint order and geometry from the model."""
    if not description:
        share = Path(get_package_share_directory('fwdsrover_description'))
        description = xacro.process_file(str(share / 'urdf/x120a_lb.xacro')).toxml()
    robot = ET.fromstring(description)
    settings = {p.get('name'): float(p.text) for p in robot.findall('ros2_control/hardware/param')
                if p.get('name') in ('steering_position_p_gain', 'steering_max_acceleration',
                                     'wheel_max_acceleration')}
    units = []
    for prefix in ('front_left', 'front_right', 'back_right', 'back_left'):
        sn, wn = prefix + '_steering_joint', prefix + '_wheel_joint'
        steer = robot.find(f"joint[@name='{sn}']")
        limit = steer.find('limit')
        pivot = tuple(map(float, steer.find('origin').get('xyz').split()))[:2]
        tire = robot.find(f"link[@name='{prefix}_wheel_1']/collision/geometry/cylinder")
        units.append(dict(steer=sn, wheel=wn, pivot=pivot, radius=float(tire.get('radius')),
                          lower=float(limit.get('lower')), upper=float(limit.get('upper')),
                          steer_speed=float(limit.get('velocity')),
                          steer_acceleration=settings['steering_max_acceleration'],
                          wheel_acceleration=settings['wheel_max_acceleration'],
                          position_gain=settings['steering_position_p_gain']))
    return units


class RoverTwistRelay(Node):
    def __init__(self) -> None:
        super().__init__('rover_twist_relay')

        # ----------------------------
        # Parameters (declare all)
        # ----------------------------
        self.publish_rate_hz = self.declare_parameter('publish_rate', 30.0).value

        # rover selector
        self.rover = self.declare_parameter('rover', 'x40a').value

        # fallback (default)
        self.rover_d = self.declare_parameter('rover_d', 0.125).value
        self.rover_hb = self.declare_parameter('rover_hb', 0.125).value
        self.wheel_radius = self.declare_parameter('wheel_radius', 0.14).value

        # per-rover parameters (flat names)
        self.declare_parameter('x40a.rover_d', 0.125)
        self.declare_parameter('x40a.rover_hb', 0.125)
        self.declare_parameter('x40a.wheel_radius', 0.14)

        self.declare_parameter('x120a.rover_d', 0.165)
        self.declare_parameter('x120a.rover_hb', 0.175)
        self.declare_parameter('x120a.wheel_radius', 0.165)

        # ----------------------------
        # Apply rover-specific dimensions
        # ----------------------------
        self.lb = self.rover == 'x120a_lb'
        if self.lb:
            self.units = lb_units(self.declare_parameter('robot_description', '').value)
            self.wheel_radius = self.units[0]['radius']
        else:
            self.apply_rover_dimensions()

        # dynamics
        self.steer_time_constant = self.declare_parameter('steer_tau', 0.08).value
        self.wheel_time_constant = self.declare_parameter('wheel_tau', 0.05).value

        self.steer_limit_deg = self.declare_parameter('steer_limit_deg', 95.0).value
        self.steer_limit_rad = self.steer_limit_deg * math.pi / 180.0

        # topics
        self.cmd_topic = self.declare_parameter('cmd_topic', '/rover_twist').value
        self.steer_cmd_topic = self.declare_parameter(
            'steer_cmd_topic', '/steer_position_controller/commands'
        ).value
        self.wheel_cmd_topic = self.declare_parameter(
            'wheel_cmd_topic', '/wheel_velocity_controller/commands'
        ).value

        # wheel index
        self.F_R = 0
        self.F_L = 1
        self.R_L = 2
        self.R_R = 3

        # states
        self.avr_v = [0.0] * 4
        self.steer_pos_now = [0.0] * 4
        self.steer_center = [0.0] * 4
        self.wheel_angle = [0.0] * 4

        self.last_cmd = None
        self.last_cmd_time = None

        self.timer_period = 1.0 / self.publish_rate_hz
        self.prev_time = None

        # ROS
        self.create_subscription(Twist, self.cmd_topic, self.twist_callback, 10)
        self.pub_steer_cmd = self.create_publisher(Float64MultiArray, self.steer_cmd_topic, 10)
        self.pub_wheel_cmd = self.create_publisher(Float64MultiArray, self.wheel_cmd_topic, 10)

        if self.lb:
            self.feedback_time = None
            # WRC071 updates velocities at 20 Hz. Classic accepts positions at 200 Hz.
            self.command = (0., 0., 0.)
            self.command_time = None
            self.positions, self.velocities = {}, {}
            self.last_angles = self.goals = self.last_update = None
            self.measured = [0.] * 4
            self.drive = [0.] * 4
            self.rates = [0.] * 4
            self.create_subscription(JointState, '/joint_states', self.lb_state, qos_profile_sensor_data)
            self.timer_period = .005
            if self.get_parameter('use_sim_time').value:
                return
        self.timer = self.create_timer(self.timer_period, self.on_timer)

    # ----------------------------------------
    def apply_rover_dimensions(self) -> None:
        # Explicitly map rover-specific parameters to active parameters

        prefix = f'{self.rover}.'

        params = self._parameters  # internal storage (rclpy)

        def get_param(name, default):
            full = prefix + name
            if full in params:
                return params[full].value
            return default

        new_rover_d = get_param('rover_d', self.rover_d)
        new_rover_hb = get_param('rover_hb', self.rover_hb)
        new_wheel_radius = get_param('wheel_radius', self.wheel_radius)

        self.set_parameters([
            Parameter('rover_d', Parameter.Type.DOUBLE, new_rover_d),
            Parameter('rover_hb', Parameter.Type.DOUBLE, new_rover_hb),
            Parameter('wheel_radius', Parameter.Type.DOUBLE, new_wheel_radius),
        ])

        # update cached values
        self.rover_d = new_rover_d
        self.rover_hb = new_rover_hb
        self.wheel_radius = new_wheel_radius

    # ----------------------------------------
    def twist_callback(self, msg: Twist) -> None:
        if self.lb:
            self.command = tuple(int(v * 1000) / 1000 for v in (msg.linear.x, msg.linear.y, msg.angular.z))
            self.command_time = (self.feedback_time if self.feedback_time is not None
                                 else self.get_clock().now().nanoseconds)
            return
        self.last_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    # ----------------------------------------
    def lb_state(self, msg):
        self.positions.update(zip(msg.name, msg.position))
        self.velocities.update(zip(msg.name, msg.velocity))
        if not all(u['steer'] in self.positions for u in self.units):
            return
        # Classic publishes /clock at 10 Hz by default. Use the controller's
        # joint timestamps so that 5 ms position updates do not arrive in bursts.
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if self.feedback_time is None or stamp < self.feedback_time:
            self.last_update = self.last_angles = None
            if self.feedback_time is not None:
                self.command = (0., 0., 0.)
                self.goals = self.command_time = None
                self.rates = [0.] * 4
                self.drive = [0.] * 4
            elif self.command_time is not None:
                self.command_time = stamp
            dt = self.timer_period
        else:
            dt = (stamp - self.feedback_time) / 1e9
        self.feedback_time = stamp
        if dt > 0:
            self.lb_tick(stamp, dt)

    def lb_commands(self, current, now, dt):
        # WRC071 suppresses implausible changes in measured wheel speeds.
        for i, u in enumerate(self.units):
            v = self.velocities.get(u['wheel'], 0.) * u['radius']
            if abs(v - self.measured[i]) <= 3.:
                self.measured[i] = v
        # memCom2V precedes getSteerDeg. Only the motion interlocks use the
        # previous sample. The position loop below uses the fresh sample.
        self.goals, speeds = lb_targets(self.units, self.command, self.last_angles or current,
                                        self.measured, self.goals or current)
        self.last_angles = current
        delta = [v - old for v, old in zip(speeds, self.drive)]
        peak = max(map(abs, delta))
        limit = self.units[0]['wheel_acceleration'] * self.units[0]['radius']
        fraction = min(1., limit*dt/peak) if peak else 0.
        self.drive = [old + d*fraction for old, d in zip(self.drive, delta)]
        self.drive = [0. if t == 0 and abs(v) < .001 else v
                      for t, v in zip(speeds, self.drive)]
        if self.command_time is not None and now - self.command_time >= 500_000_000:
            self.command = (0., 0., 0.)

    def lb_tick(self, now, dt):
        # Index order throughout this path is FL, FR, RR, RL (controllers.yaml).
        if self.last_update is None or now - self.last_update >= 50_000_000:
            period = .05 if self.last_update is None else (now - self.last_update) / 1e9
            self.last_update = now
            current = [self.positions.get(u['steer'], q)
                       for u, q in zip(self.units, self.steer_pos_now)]
            if self.last_angles is None:
                self.steer_pos_now = current.copy()
            self.lb_commands(current, now, period)
            for i, (u, goal) in enumerate(zip(self.units, self.goals)):
                self.rates[i] = _lb_speed(goal, current[i], self.rates[i], u['position_gain'],
                                          u['steer_speed'], u['steer_acceleration'], period)
        # Integrate without wrapping through a mechanical stop.
        for i, u in enumerate(self.units):
            q = self.steer_pos_now[i] + _lb_output(self.rates[i]) * dt
            self.steer_pos_now[i] = max(u['lower'], min(u['upper'], q))
        self.pub_steer_cmd.publish(Float64MultiArray(data=self.steer_pos_now))
        self.pub_wheel_cmd.publish(Float64MultiArray(data=[v / self.wheel_radius for v in self.drive]))

    def on_timer(self) -> None:
        now = self.get_clock().now()
        if self.prev_time is None:
            dt = self.timer_period
        else:
            dt = (now - self.prev_time).nanoseconds / 1e9
            if dt <= 0:
                dt = self.timer_period
        self.prev_time = now

        if self.lb:
            if self.feedback_time is None:
                self.lb_tick(now.nanoseconds, dt)
            return

        if self.last_cmd is None:
            self.publish_commands()
            return

        cmd_vx = float(self.last_cmd.linear.x)
        cmd_vy = float(self.last_cmd.linear.y)
        cmd_w = float(self.last_cmd.angular.z)

        is_pure_rot = (abs(cmd_vx) < 1e-6 and abs(cmd_vy) < 1e-6 and abs(cmd_w) > 1e-6)

        rot_gain = ((self.rover_hb * 0.5) + self.rover_d) / math.sqrt(
            (self.rover_hb * 0.5) ** 2 + self.rover_d ** 2
        )

        if is_pure_rot:
            rot_gain *= 1.88

        pos_x = [0.0] * 4
        pos_y = [0.0] * 4
        pos_x[self.F_R] = +self.rover_hb / 2.0
        pos_y[self.F_R] = -self.rover_d
        pos_x[self.F_L] = +self.rover_hb / 2.0
        pos_y[self.F_L] = +self.rover_d
        pos_x[self.R_L] = -self.rover_hb / 2.0
        pos_y[self.R_L] = +self.rover_d
        pos_x[self.R_R] = -self.rover_hb / 2.0
        pos_y[self.R_R] = -self.rover_d

        target_avr_v = [0.0] * 4
        target_steer = [0.0] * 4

        for i in range(4):
            vwx = cmd_vx - (rot_gain * 0.75 * cmd_w) * pos_y[i]
            vwy = cmd_vy + (rot_gain * 0.75 * cmd_w) * pos_x[i]

            speed = math.hypot(vwx, vwy)
            if speed > 1e-6:
                direction = math.atan2(vwy, vwx)
            else:
                direction = math.atan2(-pos_x[i], pos_y[i])

            target_avr_v[i] = speed
            target_steer[i] = direction

        alpha_s = 1.0 - math.exp(-dt / max(1e-6, self.steer_time_constant))
        alpha_w = 1.0 - math.exp(-dt / max(1e-6, self.wheel_time_constant))

        for i in range(4):
            s_out, v_out = self.normalize_with_limit_and_speed(
                current_angle=self.steer_pos_now[i],
                center_angle=self.steer_center[i],
                target_angle=target_steer[i],
                limit_rad=self.steer_limit_rad,
                speed=target_avr_v[i],
            )

            self.steer_pos_now[i] = self.step_toward_angle(
                self.steer_pos_now[i], s_out, alpha_s
            )
            self.avr_v[i] = self.avr_v[i] + alpha_w * (v_out - self.avr_v[i])

        if self.wheel_radius > 1e-9:
            for i in range(4):
                self.wheel_angle[i] += (self.avr_v[i] / self.wheel_radius) * dt

        self.publish_commands()

    # ----------------------------------------
    def publish_commands(self) -> None:
        map_idx = [self.F_L, self.F_R, self.R_R, self.R_L]

        steer_msg = Float64MultiArray()
        steer_msg.data = [self.steer_pos_now[idx] for idx in map_idx]
        self.pub_steer_cmd.publish(steer_msg)

        wheel_msg = Float64MultiArray()
        for idx in map_idx:
            ang_vel = self.avr_v[idx] / self.wheel_radius if self.wheel_radius > 1e-9 else 0.0
            if abs(ang_vel) < 1e-8:
                ang_vel = 0.0
            wheel_msg.data.append(ang_vel)
        self.pub_wheel_cmd.publish(wheel_msg)

    # ----------------------------------------
    @staticmethod
    def normalize_angle(a):
        while a > math.pi:
            a -= 2 * math.pi
        while a <= -math.pi:
            a += 2 * math.pi
        return a

    def step_toward_angle(self, cur, target, alpha):
        cur = self.normalize_angle(cur)
        tgt = self.normalize_angle(target)
        diff = tgt - cur
        if diff > math.pi:
            diff -= 2 * math.pi
        if diff < -math.pi:
            diff += 2 * math.pi
        return self.normalize_angle(cur + alpha * diff)

    def normalize_with_limit_and_speed(
        self, current_angle, center_angle, target_angle, limit_rad, speed
    ):
        def wrap_to_near(tgt, cur):
            while tgt - cur > math.pi:
                tgt -= 2 * math.pi
            while tgt - cur < -math.pi:
                tgt += 2 * math.pi
            return tgt

        def signed_diff(ang):
            d = ang - center_angle
            while d > math.pi:
                d -= 2 * math.pi
            while d < -math.pi:
                d += 2 * math.pi
            return d

        a = wrap_to_near(target_angle, current_angle)
        b = wrap_to_near(target_angle + math.pi, current_angle)

        use_ang = a
        use_v = speed
        if abs(signed_diff(b)) < abs(signed_diff(a)):
            use_ang = b
            use_v = -speed

        d = signed_diff(use_ang)
        if d > limit_rad:
            use_ang = center_angle + limit_rad
        if d < -limit_rad:
            use_ang = center_angle - limit_rad

        return use_ang, use_v


def main() -> None:
    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = RoverTwistRelay()
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    try:
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
