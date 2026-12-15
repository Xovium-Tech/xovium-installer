#!/usr/bin/env python3
"""Fly the installed Cessna around a runway circuit in Gazebo SITL. Requires pymavlink."""
import math

from ardupilot_gazebo import M, VehicleTest, error_degrees, main


class Cessna(VehicleTest):
    """Check heading, takeoff, a right-hand circuit, landing and automatic disarm in Gazebo."""
    model = 'cessna'
    gz_model = 'rc_cessna'
    vehicle_type = M.MAV_TYPE_FIXED_WING
    extra_messages = ('VFR_HUD', 'MISSION_CURRENT')
    contact = False
    mission = None

    def circuit(self):
        # ArduPlane reserves item zero for home. Everything else is relative
        # to home altitude and rotated into the editor's selected heading.
        wp = M.MAV_CMD_NAV_WAYPOINT
        route = [(wp, 0, 0, self.alt), (M.MAV_CMD_NAV_TAKEOFF, 160, 0, 25),
                 (wp, 300, 0, 32), (wp, 300, 235, 32), (wp, -380, 235, 32),
                 (wp, -380, 0, 32), (wp, -225, 0, 21), (M.MAV_CMD_NAV_LAND, 40, 0, 0)]
        for seq, (command, forward, right, altitude) in enumerate(route):
            north = forward * self.cos - right * self.sin
            east = forward * self.sin + right * self.cos
            lat = self.lat + math.degrees(north / 6378137)
            lon = self.lon + math.degrees(east / (6378137 * math.cos(math.radians(self.lat))))
            frame = M.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT if seq else M.MAV_FRAME_GLOBAL_INT
            pitch = 10 if command == M.MAV_CMD_NAV_TAKEOFF else 0
            yield (self.system, 1, seq, frame, command, int(seq == 0), 1, pitch, 0, 0, 0,
                   round(lat * 1e7), round(((lon + 180) % 360 - 180) * 1e7), altitude)

    def on_message(self, kind, message):
        if self.mission and kind in ('MISSION_REQUEST_INT', 'MISSION_REQUEST'):
            if message.seq >= len(self.mission):
                raise RuntimeError(f'Unexpected mission index {message.seq}')
            self.link.mav.mission_item_int_send(*self.mission[message.seq])

    def upload(self):
        self.mission = list(self.circuit())
        self.msg.pop('MISSION_ACK', None)
        self.link.mav.mission_count_send(self.system, 1, len(self.mission))
        self.wait('upload', lambda: 'MISSION_ACK' in self.msg, timeout=20)
        ack = self.msg['MISSION_ACK']
        if ack.type != M.MAV_MISSION_ACCEPTED:
            raise RuntimeError(f'Circuit rejected by ArduPlane. {ack}')
        self.mission = None
        self.link.mav.mission_set_current_send(self.system, 1, 1)
        self.wait('mission', lambda: self.msg['MISSION_CURRENT'].seq == 1, timeout=15)

    def runway_position(self):
        p = self.gz.pose
        north = p.north - self.origin.north
        east = p.east - self.origin.east
        return north * self.cos + east * self.sin, east * self.cos - north * self.sin

    def check_sample(self, data):
        if abs(data['roll']) > 80 or abs(data['pitch']) > 50:
            raise RuntimeError(f'Abnormal Cessna attitude. {data}')
        if self.contact:
            if (data['z'] - self.origin.z > .20 or abs(data['pitch']) > 12
                    or abs(data['roll']) > 10 or abs(self.runway_position()[1]) > 7.5):
                raise RuntimeError(f'Unstable landing or runway excursion. {data}')

    def aligned(self, heading, tolerance):
        actual = self.gz.pose.heading
        estimate = self.msg['GLOBAL_POSITION_INT'].hdg / 100
        return (error_degrees(actual, heading) <= tolerance and estimate < 360
                and error_degrees(estimate, actual) <= 1)

    def exercise(self):
        angle = math.radians(self.heading)
        self.cos, self.sin = math.cos(angle), math.sin(angle)
        self.upload()
        self.mode('FBWA')
        self.arm()
        self.mode('AUTO')

        def airborne():
            return (self.armed and self.msg['HEARTBEAT'].custom_mode == self.modes['AUTO']
                    and self.msg['EXTENDED_SYS_STATE'].landed_state == M.MAV_LANDED_STATE_IN_AIR
                    and self.msg['VFR_HUD'].groundspeed > 10)

        self.wait('takeoff', lambda: airborne() and self.gz.pose.z - self.origin.z > 5
                  and self.aligned(self.heading, 5))
        self.wait('climb', lambda: airborne() and self.gz.pose.z - self.origin.z > 22
                  and self.msg['GLOBAL_POSITION_INT'].relative_alt > 22000 and self.runway_position()[0] > 100)
        self.wait('crosswind', lambda: airborne() and self.runway_position()[0] > 225
                  and self.runway_position()[1] > 80)
        self.wait('downwind', lambda: airborne() and self.runway_position()[1] > 180
                  and 27 < self.gz.pose.z - self.origin.z < 38 and self.aligned(self.heading + 180, 5), hold=2)
        self.wait('base', lambda: airborne() and self.runway_position()[0] < -300
                  and self.runway_position()[1] < 160, timeout=180)
        self.wait('final', lambda: airborne() and self.msg['MISSION_CURRENT'].seq == 7
                  and abs(self.runway_position()[1]) < 6 and self.aligned(self.heading, 5), hold=1)

        # ArduPlane can auto-disarm even after a nose-over. Require wheels
        # on the runway, a stable rollout, and a stopped, upright aircraft.
        self.wait('touchdown', lambda: self.gz.pose.z - self.origin.z < .025, timeout=150)
        self.contact = True
        forward, right = self.runway_position()
        if abs(forward - 40) > 30 or abs(right) > 5 or not self.aligned(self.heading, 5):
            raise RuntimeError(f'Missed runway target. Along {forward:.1f} m, across {right:.1f} m')

        def stopped():
            return (self.msg['EXTENDED_SYS_STATE'].landed_state == M.MAV_LANDED_STATE_ON_GROUND
                    and self.msg['VFR_HUD'].groundspeed < .3 and abs(self.gz.pose.z - self.origin.z) < .02
                    and abs(self.gz.pose.pitch) < 4 and abs(self.gz.pose.roll) < 3)

        self.wait('rollout', stopped, hold=2)
        self.wait('auto-disarmed', lambda: stopped() and not self.armed, timeout=150)


if __name__ == '__main__':
    main(Cessna)
