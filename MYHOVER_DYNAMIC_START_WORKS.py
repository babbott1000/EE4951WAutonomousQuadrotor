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
drone_object_name = 'Drone1'

logging.basicConfig(level=logging.ERROR)


class DroneController:
    """PID controller with improved real-time responsiveness and optimized landing behavior."""

    def __init__(self, link_uri):
        self.control = True
        self._mc = motioncapture.connect(mocap_system_type, {'hostname': host_name})
        self._cf = Crazyflie(rw_cache='./cache')
        self._cf.connected.add_callback(self._connected)
        self._cf.disconnected.add_callback(self._disconnected)
        self._cf.connection_failed.add_callback(self._connection_failed)
        self._cf.connection_lost.add_callback(self._connection_lost)
        self._cf.open_link(link_uri)

        # PID state
        self.prev_time = None
        self.prev_error = np.array([0.0, 0.0, 0.0])
        self.integral_error = np.array([0.0, 0.0, 0.0])

        # PID gains similar to original
        self.Kp_xy = 1.2
        self.Kd_xy = 1.2
        self.Ki_xy = 0.0
        self.Kp_z = 2.4  # Matched first file's altitude gain
        self.Kd_z = 0.8
        self.Ki_z = 0.0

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

    def _disconnected(self, link_uri):
        print('Disconnected from %s' % link_uri)

    def _watch_for_key_press(self):
        while self.control:
            if keyboard.is_pressed("esc"):
                self.control = False
                print("ESC pressed. Shutting down...")
                break
            time.sleep(0.1)

    def _get_position_data(self, rigid_body_name):
        """
        Reads Vicon measurements and returns:
            pos: np.array([x, y, z])
            yaw: current yaw in radians
            timestamp: current time stamp
        Now using first file's less restrictive filtering.
        """
        while True:
            self._mc.waitForNextFrame()
            for name, obj in self._mc.rigidBodies.items():
                if name == rigid_body_name:
                    timestamp = time.time()
                    pos = np.array(obj.position)

                    # **First file's filtering applied**
                    if np.abs(pos[0]) > 1e-9 and np.abs(pos[0]) < 10000 and \
                            np.abs(pos[1]) > 1e-9 and np.abs(pos[1]) < 10000 and \
                            np.abs(pos[2]) > 1e-9 and np.abs(pos[2]) < 10000:
                        q_w, q_x, q_y, q_z = obj.rotation.w, obj.rotation.x, obj.rotation.y, obj.rotation.z
                        yaw = math.atan2(2 * (q_w * q_z + q_x * q_y), 1 - 2 * (q_y * q_y + q_z * q_z))

                        return pos, yaw, timestamp

    def pid_control(self, current_pos, target_pos, yaw, dt):
        error = target_pos - current_pos

        # Apply deadband thresholds
        deadband_xy = 0.05  # Reduced from 0.1 to increase small error responsiveness
        deadband_z = 0.05
        if abs(error[0]) < deadband_xy:
            error[0] = 0.0
        if abs(error[1]) < deadband_xy:
            error[1] = 0.0
        if abs(error[2]) < deadband_z:
            error[2] = 0.0

        self.integral_error += error * dt
        d_error = (error - self.prev_error) / dt if dt > 0 else np.array([0.0, 0.0, 0.0])
        self.prev_error = error.copy()

        # Rotate to body frame using current yaw
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        local_ctrl_x = cos_yaw * error[0] + sin_yaw * error[1]
        local_ctrl_y = -sin_yaw * error[0] + cos_yaw * error[1]

        pitch = self.Kp_xy * local_ctrl_x + self.Kd_xy * d_error[0]
        roll = - (self.Kp_xy * local_ctrl_y + self.Kd_xy * d_error[1])
        thrust = self.Kp_z * error[2] + self.Kd_z * d_error[2]

        pitch_deg = np.rad2deg(pitch)
        roll_deg = np.rad2deg(roll)
        pitch_deg = max(min(pitch_deg, 15), -15)
        roll_deg = max(min(roll_deg, 15), -15)

        hover_offset = 35000
        scaling_factor = 50000 / 2.3346
        thrust_command = hover_offset + thrust * scaling_factor
        thrust_command = max(min(thrust_command, 60000), 30000)

        return pitch_deg, roll_deg, int(thrust_command)

    def _control_loop(self):
        self._cf.commander.send_setpoint(0, 0, 0, 0)
        print("Starting improved control...")

        init_pos, init_yaw, _ = self._get_position_data(drone_object_name)
        target_altitude = init_pos[2] + 1.0
        hover_target = np.array([init_pos[0], init_pos[1], target_altitude])

        self.prev_time = time.time()
        phase_duration = 10.0
        phase_start = time.time()
        while time.time() - phase_start < phase_duration and self.control:
            current_time = time.time()
            dt = current_time - self.prev_time
            current_pos, current_yaw, _ = self._get_position_data(drone_object_name)
            pitch, roll, thrust = self.pid_control(current_pos, hover_target, current_yaw, dt)
            self._cf.commander.send_setpoint(roll, pitch, 0, thrust)
            self.prev_time = current_time
            time.sleep(0.05)

        print("Takeoff complete, beginning landing...")

        landing_duration = 5.0
        landing_start = time.time()
        landing_xy_target = self._get_position_data(drone_object_name)[0][:2]
        while time.time() - landing_start < landing_duration and self.control:
            current_time = time.time()
            dt = current_time - self.prev_time
            alpha = (current_time - landing_start) / landing_duration
            landing_target_z = hover_target[2] * (1 - alpha) + init_pos[2] * alpha
            landing_target = np.array([landing_xy_target[0], landing_xy_target[1], landing_target_z])
            current_pos, current_yaw, _ = self._get_position_data(drone_object_name)
            pitch, roll, thrust = self.pid_control(current_pos, landing_target, current_yaw, dt)
            self._cf.commander.send_setpoint(roll, pitch, 0, thrust)
            self.prev_time = current_time
            time.sleep(0.05)

        self._cf.commander.send_setpoint(0, 0, 0, 0)
        print("Landing complete.")


if __name__ == '__main__':
    cflib.crtp.init_drivers()
    controller = DroneController(uri)
