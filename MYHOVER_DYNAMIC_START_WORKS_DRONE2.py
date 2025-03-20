import numpy as np
import math
import time
import keyboard
import logging
from threading import Thread
import motioncapture

import cflib
from cflib.crazyflie import Crazyflie
from cflib.utils import uri_helper

# Get the Crazyflie URI from the environment
uri = uri_helper.uri_from_env(default='radio://0/80/2M/E7E7E7E7E7')

host_name = '128.101.167.111'
mocap_system_type = 'vicon'
drone_object_name = 'Drone2'

logging.basicConfig(level=logging.ERROR)


class DroneController:
    """PID controller with added Integral term for improved error correction."""

    def __init__(self, link_uri):
        self.control = True
        self._mc = motioncapture.connect(mocap_system_type, {'hostname': host_name})
        self._cf = Crazyflie(rw_cache='./cache')
        self._cf.connected.add_callback(self._connected)
        self._cf.connection_failed.add_callback(self._connection_failed)
        self._cf.connection_lost.add_callback(self._connection_lost)
        self._cf.open_link(link_uri)

        # PID state
        self.prev_time = None
        self.prev_error = np.array([0.0, 0.0, 0.0])
        self.integral_error = np.array([0.0, 0.0, 0.0])

        # Updated PID gains with Integral term
        self.Kp_xy = 1.2
        self.Kd_xy = 1.2
        self.Ki_xy = 0.01  # Added Integral gain
        self.Kp_z = 2.4
        self.Kd_z = 0.8
        self.Ki_z = 0.01  # Added Integral gain

    def _connected(self, link_uri):
        print('Connected to %s' % link_uri)
        self.input_thread = Thread(target=self._watch_for_key_press, daemon=True)
        self.input_thread.start()
        self.control_thread = Thread(target=self._control_loop, daemon=True)
        self.control_thread.start()

    def _connection_failed(self, link_uri, msg):
        print('Connection to %s failed: %s' % (link_uri, msg))

    def _connection_lost(self, link_uri, msg):
        print('Connection to %s lost: %s' % (link_uri, msg))

    def _control_loop(self):
        self._cf.commander.send_setpoint(0, 0, 0, 0)
        print("Starting control loop...")

        init_pos, init_yaw, _ = self._get_position_data(drone_object_name)
        target_altitude = init_pos[2] + 1.0
        hover_target = np.array([init_pos[0], init_pos[1], target_altitude])

        self.prev_time = time.time()
        while self.control:
            current_time = time.time()
            dt = current_time - self.prev_time
            current_pos, current_yaw, _ = self._get_position_data(drone_object_name)
            pitch, roll, thrust = self.pid_control(current_pos, hover_target, current_yaw, dt)
            self._cf.commander.send_setpoint(roll, pitch, 0, thrust)
            self.prev_time = current_time
            time.sleep(0.05)

        self._cf.commander.send_setpoint(0, 0, 0, 0)
        print("Landing complete.")

    def _get_position_data(self, rigid_body_name):
        while True:
            self._mc.waitForNextFrame()
            for name, obj in self._mc.rigidBodies.items():
                if name == rigid_body_name:
                    timestamp = time.time()
                    pos = np.array(obj.position)
                    if np.abs(pos).max() < 10000:
                        q_w, q_x, q_y, q_z = obj.rotation.w, obj.rotation.x, obj.rotation.y, obj.rotation.z
                        yaw = math.atan2(2 * (q_w * q_z + q_x * q_y), 1 - 2 * (q_y * q_y + q_z * q_z))
                        return pos, yaw, timestamp

    def pid_control(self, current_pos, target_pos, yaw, dt):
        error = target_pos - current_pos
        self.integral_error += error * dt  # Integral term accumulation
        d_error = (error - self.prev_error) / dt if dt > 0 else np.array([0.0, 0.0, 0.0])
        self.prev_error = error.copy()

        # Rotate to body frame
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        local_ctrl_x = cos_yaw * error[0] + sin_yaw * error[1]
        local_ctrl_y = -sin_yaw * error[0] + cos_yaw * error[1]

        # PID control with Integral term
        pitch = self.Kp_xy * local_ctrl_x + self.Kd_xy * d_error[0] + self.Ki_xy * self.integral_error[0]
        roll = - (self.Kp_xy * local_ctrl_y + self.Kd_xy * d_error[1] + self.Ki_xy * self.integral_error[1])
        thrust = self.Kp_z * error[2] + self.Kd_z * d_error[2] + self.Ki_z * self.integral_error[2]

        # Limit values
        pitch_deg = np.clip(np.rad2deg(pitch), -15, 15)
        roll_deg = np.clip(np.rad2deg(roll), -15, 15)

        hover_offset = 35000
        scaling_factor = 50000 / 2.3346
        thrust_command = hover_offset + thrust * scaling_factor
        thrust_command = np.clip(thrust_command, 40000, 58000)

        return pitch_deg, roll_deg, int(thrust_command)


if __name__ == '__main__':
    cflib.crtp.init_drivers()
    controller = DroneController(uri)
