#!/usr/bin/env python3
"""Exercise the installed R1 in an isolated Gazebo SITL session. Requires pymavlink."""
import math

from ardupilot_gazebo import M, VehicleTest, error_degrees, main


def project(north, east, heading):
    """Signed forward and right components in the rover frame, including in reverse."""
    angle = math.radians(heading)
    c, s = math.cos(angle), math.sin(angle)
    return north * c + east * s, east * c - north * s


class Rover(VehicleTest):
    """Drive forward, steer both ways, stop, reverse and disarm the Gazebo R1."""
    model = 'rover'
    gz_model = 'r1_rover'
    vehicle_type = M.MAV_TYPE_GROUND_ROVER
    extra_messages = ('ATTITUDE', 'SERVO_OUTPUT_RAW')
    controls = None
    expected_modes = {'forward': 'MANUAL', 'reverse': 'MANUAL', 'right': 'STEERING', 'left': 'STEERING',
                      'straighten': 'STEERING', 'stopped': 'HOLD', 'parked': 'HOLD'}

    def send_controls(self, steering, throttle):
        # Only RC1 and RC3. ArduRover mixes these into left and right motor outputs.
        if self.ros:
            self.ros.override(steering, throttle)
        else:
            self.link.mav.rc_channels_override_send(self.system, 1, steering, 65535, throttle, *([65535] * 5))

    def on_message(self, kind, message):
        if kind == 'GLOBAL_POSITION_INT' and self.controls:
            self.send_controls(*self.controls)

    def at_rest(self):
        # ArduRover leaves MAV_LANDED_STATE undefined.
        pos, servo = self.msg['GLOBAL_POSITION_INT'], self.msg['SERVO_OUTPUT_RAW']
        return math.hypot(pos.vx, pos.vy) < 5 and servo.servo1_raw == servo.servo3_raw == 1500

    def measurements(self):
        if not {'SERVO_OUTPUT_RAW', 'ATTITUDE'} <= self.msg.keys():
            return {}
        pos, servo = self.msg['GLOBAL_POSITION_INT'], self.msg['SERVO_OUTPUT_RAW']
        forward, _ = project(pos.vx / 100, pos.vy / 100, pos.hdg / 100)
        return dict(left=servo.servo1_raw, right=servo.servo3_raw, forward=round(forward, 3),
                    rate=round(math.degrees(self.msg['ATTITUDE'].yawspeed), 2))

    def check_sample(self, data):
        if not hasattr(self, 'origin'):
            return
        if abs(data['roll']) > 10 or abs(data['pitch']) > 10 or abs(data['z'] - self.origin.z) > .1:
            raise RuntimeError(f'R1 left the ground or tipped over: {data}')
        if self.controls and (not self.armed or data['heading'] >= 360):
            raise RuntimeError(f'Unexpected disarm or invalid heading: {data}')
        expected = self.expected_modes.get(self.stage)
        if expected and data['mode'] != self.modes[expected]:
            raise RuntimeError(f'Expected {expected} during {self.stage}: {data}')
        if math.hypot(data['north'] - self.origin.north, data['east'] - self.origin.east) > 30:
            raise RuntimeError(f'R1 left the test area: {data}')

    def aligned(self):
        return error_degrees(self.gz.pose.heading, self.msg['GLOBAL_POSITION_INT'].hdg / 100) <= 1

    def straight(self, direction):
        start = self.gz.pose
        self.controls = (1500, 1500 + direction * 250)

        def moving():
            p = self.gz.pose
            along, cross = project(p.north - start.north, p.east - start.east, start.heading)
            drive = self.measurements()
            return (direction * along >= 4 and abs(cross) < .25 and direction * drive['forward'] > 1
                    and all(direction * (drive[side] - 1500) > 100 for side in ('left', 'right'))
                    and error_degrees(p.heading, start.heading) < 2 and self.aligned())

        self.wait('forward' if direction == 1 else 'reverse', moving, timeout=20, hold=.5)

    def turn(self, direction):
        start = self.gz.pose
        self.controls = (1500 + direction * 200, 1750)

        def turning():
            p = self.gz.pose
            angle = direction * ((p.heading - start.heading + 180) % 360 - 180)
            if angle < -5 or angle > 105:
                raise RuntimeError(f'R1 turned the wrong way or failed to settle within the arc: {angle}')
            drive = self.measurements()
            return (35 <= angle <= 100 and math.hypot(p.north - start.north, p.east - start.east) > 1
                    and drive['forward'] > 1 and direction * (drive['left'] - drive['right']) > 0
                    and 25 <= direction * drive['rate'] <= 65)

        self.wait('right' if direction == 1 else 'left', turning, timeout=15, hold=.7)
        self.controls = (1500, 1750)
        self.wait('straighten', lambda: self.aligned() and abs(self.measurements()['rate']) < 5,
                  timeout=15, hold=.6)

    def stop(self, stage):
        self.controls = (1500, 1500)
        self.send_controls(*self.controls)
        self.mode('HOLD')
        self.wait(stage, lambda: self.at_rest() and self.aligned(), timeout=15, hold=.5)
        start = self.gz.pose

        def stationary():
            p = self.gz.pose
            if (math.hypot(p.north - start.north, p.east - start.east) > .05
                    or error_degrees(p.heading, start.heading) > 1):
                raise RuntimeError(f'R1 drifted in HOLD: {start} to {p}')
            return self.at_rest() and self.aligned()

        self.wait(stage, stationary, timeout=10, hold=2)

    def exercise(self):
        self.mode('HOLD')
        self.arm()
        try:
            self.mode('MANUAL')
            self.straight(1)
            self.mode('STEERING')
            self.turn(1)
            self.turn(-1)
            self.stop('stopped')
            self.mode('MANUAL')
            self.straight(-1)
            self.stop('parked')
        finally:
            self.controls = None
            self.send_controls(0, 0)  # Release the two RC overrides.
        self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        self.wait('disarmed', lambda: not self.armed and self.at_rest(), timeout=15)


if __name__ == '__main__':
    main(Rover)
