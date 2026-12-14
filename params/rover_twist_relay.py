#!/usr/bin/env python3
"""Four independent wheel units, configured exclusively by robot_description."""
from ctypes import c_float
import math
import signal
import xml.etree.ElementTree as ET
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


def rotation(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return ((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
            (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr), (-sp, cp*sr, cp*cr))


def mv(matrix, vector):
    return tuple(sum(a*b for a, b in zip(row, vector)) for row in matrix)


def mm(a, b):
    return tuple(tuple(sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def model_units(description):
    """Read the actual frames, radii, actuator rates and limits from URDF."""
    robot = ET.fromstring(description)
    joints = {j.get('name'): j for j in robot.findall('joint')}
    by_child = {j.find('child').get('link'): j for j in joints.values()}
    controls = {p.findtext('joint_name'): p for p in robot.findall(
        "gazebo/plugin[@name='gz::sim::systems::JointController']")}
    identity = rotation((0., 0., 0.))

    def transform(link):
        if link not in by_child:
            return identity, (0., 0., 0.)
        joint = by_child[link]
        parent_r, parent_t = transform(joint.find('parent').get('link'))
        origin = joint.find('origin')
        xyz = tuple(map(float, origin.get('xyz', '0 0 0').split()))
        rpy = tuple(map(float, origin.get('rpy', '0 0 0').split()))
        delta = mv(parent_r, xyz)
        return mm(parent_r, rotation(rpy)), tuple(a+b for a, b in zip(parent_t, delta))

    units = []
    for prefix in ('front_left', 'front_right', 'back_right', 'back_left'):
        sn, wn = prefix + '_steering_joint', prefix + '_wheel_joint'
        steering, wheel = joints[sn], joints[wn]
        sr, pivot = transform(steering.find('child').get('link'))
        axis = mv(sr, tuple(map(float, steering.find('axis').get('xyz').split())))
        if abs(axis[2] - 1.) > 1e-5:
            raise ValueError(f'{sn}: expected an upward steering axis')
        wr, wheel_origin = transform(wheel.find('child').get('link'))
        axis = mv(wr, tuple(map(float, wheel.find('axis').get('xyz').split())))
        heading = math.atan2(-axis[0], axis[1])  # rolling direction: axis cross up
        link = robot.find(f"link[@name='{wheel.find('child').get('link')}']")
        collision = link.find('collision')
        cylinder = collision.find('geometry/cylinder')
        radius = float(cylinder.get('radius'))
        origin = collision.find('origin')
        local_center = tuple(map(float, origin.get('xyz', '0 0 0').split())) if origin is not None else (0., 0., 0.)
        center = tuple(a+b for a, b in zip(wheel_origin, mv(wr, local_center)))
        center_offset = tuple(center[i] - pivot[i] for i in (0, 1))
        slimit, wlimit = steering.find('limit'), wheel.find('limit')
        units.append(dict(steer=sn, wheel=wn, pivot=pivot[:2], heading=heading, radius=radius,
                          center_offset=center_offset, half_width=float(cylinder.get('length')) * .5,
                          lower=float(slimit.get('lower')), upper=float(slimit.get('upper')),
                          steer_speed=float(slimit.get('velocity')), wheel_speed=float(wlimit.get('velocity')),
                          steer_acceleration=float(controls[sn].findtext('max_acceleration')),
                          wheel_acceleration=float(controls[wn].findtext('max_acceleration')),
                          position_gain=float(controls[sn].findtext('position_p_gain'))))
    return units


def wheel_targets(units, vx, vy, wz, current):
    targets = []
    for unit, position in zip(units, current):
        x, y = unit['pivot']
        wx, wy = vx-wz*y, vy+wz*x
        speed = math.hypot(wx, wy) / unit['radius']
        if speed < 1e-9:
            angle = position
        else:
            angle = math.atan2(wy, wx) - unit['heading']
            choices = []
            for sign, target in ((1., angle), (-1., angle+math.pi)):
                for turns in range(-2, 3):
                    value = target + turns*2*math.pi
                    if unit['lower'] <= value <= unit['upper']:
                        choices.append((abs(value-position), value, sign*speed))
            _, angle, _ = min(choices)
        c, s = math.cos(angle), math.sin(angle)
        dx, dy = unit['center_offset']
        cx, cy = x + c*dx - s*dy, y + s*dx + c*dy
        heading = unit['heading'] + angle
        rolling_speed = ((vx-wz*cy)*math.cos(heading)
                         + (vy+wz*cx)*math.sin(heading))
        # A finite tire contacts the floor on an axial line. Use the limiting
        # rolling demand at its endpoints, including the actual mounting offset.
        edge_speed = wz * unit['half_width']
        speed = max((rolling_speed-edge_speed, rolling_speed+edge_speed), key=abs) / unit['radius']
        targets.append((angle, speed))
    scale = max([1.] + [abs(speed)/u['wheel_speed'] for u, (_, speed) in zip(units, targets)])
    return [(angle, speed/scale) for angle, speed in targets]


def slew(previous, target, acceleration, dt):
    limit = acceleration * dt
    return previous + max(-limit, min(limit, target-previous))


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


class RoverTwistRelay(Node):
    def __init__(self):
        super().__init__('rover_twist_relay')
        description = self.declare_parameter('robot_description', '').value
        self.units = model_units(description)
        self.lb = ET.fromstring(description).get('name') == 'x120a_lb'
        self.period = .05 if self.lb else .005
        if self.lb:
            self.velocities = {}
            self.command_time = None
            self.goals = None
            self.last_angles = None
            self.drive = [0.] * 4
            self.measured = [0.] * 4
        self.positions = {}
        self.command = (0., 0., 0.)
        self.previous = {name: 0. for u in self.units for name in (u['steer'], u['wheel'])}
        self.publishers_by_joint = {name: self.create_publisher(Float64, '/fwds/'+name+'/cmd_vel', 10)
                                   for name in self.previous}
        self.targets_publisher = self.create_publisher(JointState, '/actuator_targets', 10)
        self.create_subscription(JointState, '/joint_states', self.state, 10)
        self.create_subscription(Twist, '/rover_twist', self.command_callback, 10)
        self.last_time = None
        self.create_timer(self.period, self.tick)

    def state(self, msg):
        self.positions.update(zip(msg.name, msg.position))
        if self.lb:
            self.velocities.update(zip(msg.name, msg.velocity))

    def command_callback(self, msg):
        self.command = (msg.linear.x, msg.linear.y, msg.angular.z)
        if self.lb:
            self.command = tuple(int(v*1000)/1000 for v in self.command)
            self.command_time = self.get_clock().now().nanoseconds

    def lb_commands(self, current, now, dt):
        # WRC071 suppresses implausible changes in measured wheel speeds.
        for i, u in enumerate(self.units):
            v = self.velocities[u['wheel']] * u['radius']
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
        if self.command_time is not None and now.nanoseconds-self.command_time >= 500000000:
            self.command = (0., 0., 0.)
        return [(a, v/u['radius']) for a, v, u in zip(self.goals, self.drive, self.units)]

    def tick(self):
        now = self.get_clock().now()
        dt = (now.nanoseconds-self.last_time)/1e9 if self.last_time is not None else self.period
        self.last_time = now.nanoseconds
        if dt <= 0 or not all(u['steer'] in self.positions for u in self.units):
            return
        current = [self.positions[u['steer']] for u in self.units]
        if self.lb:
            if not all(u['wheel'] in self.velocities for u in self.units):
                return
            targets = self.lb_commands(current, now, dt)
        else:
            targets = wheel_targets(self.units, *self.command, current)
        diagnostic = JointState()
        diagnostic.header.stamp = now.to_msg()
        for unit, position, (angle, speed) in zip(self.units, current, targets):
            steering = max(-unit['steer_speed'], min(unit['steer_speed'], (angle-position)*unit['position_gain']))
            prev = self.previous[unit['steer']]
            if self.lb:
                steering = _lb_speed(angle, position, prev, unit['position_gain'],
                                     unit['steer_speed'], unit['steer_acceleration'], dt)
            else:
                steering = slew(prev, steering, unit['steer_acceleration'], dt)
                speed = slew(self.previous[unit['wheel']], speed, unit['wheel_acceleration'], dt)
            for name, velocity, target in ((unit['steer'], steering, angle), (unit['wheel'], speed, 0.)):
                self.previous[name] = velocity
                output = _lb_output(velocity) if self.lb and name == unit['steer'] else velocity
                self.publishers_by_joint[name].publish(Float64(data=output))
                diagnostic.name.append(name)
                diagnostic.position.append(target)
                diagnostic.velocity.append(velocity)
        self.targets_publisher.publish(diagnostic)


def main():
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
