#!/usr/bin/env python3
"""Fly the installed Iris in an isolated Gazebo SITL session. Requires pymavlink."""
import math

from ardupilot_gazebo import M, VehicleTest, main


class Iris(VehicleTest):
    """Fly a guided out-and-back leg in a headless Gazebo Iris simulation."""
    model = 'iris'
    gz_model = 'iris_with_ardupilot'
    vehicle_type = M.MAV_TYPE_QUADROTOR

    def on_message(self, kind, message):
        # Reproduce a GCS supplying terrain below an edited Gazebo runway.
        # Only answer the isolated direct SITL session's own grid requests.
        if not self.ros and kind == 'TERRAIN_REQUEST':
            for bit in range(56):
                if message.mask & (1 << bit):
                    self.link.mav.terrain_data_send(message.lat, message.lon, message.grid_spacing,
                                                    bit, [round(self.alt) - 60] * 16)

    def exercise(self):
        if not self.ros:
            self.wait('terrain', lambda: 'TERRAIN_REPORT' in self.msg
                      and self.msg['TERRAIN_REPORT'].loaded > 0
                      and abs(self.msg['TERRAIN_REPORT'].terrain_height - (round(self.alt) - 60)) < 1)
        north, east, ground = self.origin[:3]
        origin = self.msg['LOCAL_POSITION_NED']
        self.mode('GUIDED')
        self.arm()
        self.command(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 5)

        def airborne():
            return (self.armed and self.msg['HEARTBEAT'].custom_mode == self.modes['GUIDED']
                    and self.msg['EXTENDED_SYS_STATE'].landed_state == M.MAV_LANDED_STATE_IN_AIR
                    and abs(self.gz.pose[2] - ground - 5) < .7
                    and abs(self.msg['GLOBAL_POSITION_INT'].relative_alt / 1000 - 5) < .7)

        self.wait('takeoff', airborne, hold=1)
        if self.msg['SYS_STATUS'].current_battery <= 0:
            raise RuntimeError('Expected simulated battery current while hovering')
        for stage, dn, de in [('outbound', 8, 4), ('return', 0, 0)]:
            # Position only, relative to the measured local origin before takeoff.
            self.link.mav.set_position_target_local_ned_send(
                0, self.system, 1, M.MAV_FRAME_LOCAL_NED, 0x0DF8, origin.x + dn, origin.y + de, origin.z - 5,
                0, 0, 0, 0, 0, 0, 0, 0)
            self.wait(stage, lambda: airborne() and math.hypot(self.gz.pose[0] - north - dn,
                                                              self.gz.pose[1] - east - de) < 1, hold=1)
        self.mode('LAND')

        def landed():
            return (self.msg['HEARTBEAT'].custom_mode == self.modes['LAND']
                    and self.msg['EXTENDED_SYS_STATE'].landed_state == M.MAV_LANDED_STATE_ON_GROUND
                    and abs(self.gz.pose[2] - ground) < .15
                    and math.hypot(self.gz.pose[0] - north, self.gz.pose[1] - east) < 1.5)

        self.wait('touchdown', landed)
        self.wait('auto-disarmed', lambda: landed() and not self.armed, timeout=30)


if __name__ == '__main__':
    main(Iris)
