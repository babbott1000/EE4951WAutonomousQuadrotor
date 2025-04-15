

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

logging.basicConfig(level=logging.ERROR)

# MOCAP and Crazyflie settings
host_name = '128.101.167.111'
mocap_system_type = 'vicon'


class DroneController:
    def __init__(self, link_uri, drone_object_name):
        self.link_uri = link_uri
        self.drone_object_name = drone_object_name  # "Drone1" (follower) or "Drone2" (dynamic mover)
        self.control = True
        self.external_override = False  # when True, main thread will update target
        self.target = None            # Current target position (x, y, z)
        self.initial_position = None  # To store the ground (initial) position

        # Connect to the motion capture system
        self._mc = motioncapture.connect(mocap_system_type, {'hostname': host_name})

        # Create a Crazyflie instance with a dedicated cache folder per drone
        self._cf = Crazyflie(rw_cache='./cache_' + drone_object_name)
        self._cf.connected.add_callback(self._connected)
        self._cf.disconnected.add_callback(self._disconnected)
        self._cf.connection_failed.add_callback(self._connection_failed)
        self._cf.connection_lost.add_callback(self._connection_lost)
        self._cf.open_link(link_uri)

        # PID state initialization
        self.prev_time = None
        self.prev_error = np.array([0.0, 0.0, 0.0])
        self.integral_error = np.array([0.0, 0.0, 0.0])

        # PID gains (adjust as needed)
        if self.drone_object_name == "Drone2":
            self.Kp_xy = 1.0
            self.Kd_xy = 1.0
            self.Ki_xy = 0.0
            self.Kp_z = 2.4
            self.Kd_z = 0.8
            self.Ki_z = 0.0
        elif self.drone_object_name == "Drone1":
            self.Kp_xy = 1.5
            self.Kd_xy = 1.0
            self.Ki_xy = 0.0
            self.Kp_z = 2.0
            self.Kd_z = 0.8
            self.Ki_z = 0.0

    def _connected(self, link_uri):
        print(f"[{self.drone_object_name}] Connected to {link_uri}")
        Thread(target=self._watch_for_key_press, daemon=True).start()
        # Both drones immediately get their initial position and set a takeoff target.
        pos, yaw, _ = self._get_position_data()  # defaults to self.drone_object_name
        self.initial_position = pos
        # Update here: takeoff target now 1.0 m above the ground (instead of 0.6 m)
        self.target = np.array([pos[0], pos[1], pos[2] + 1.0])
        if self.drone_object_name == "Drone2":
            self.base_target = self.target.copy()  # store for dynamic motions
            self.start_time = time.time()
            Thread(target=self._control_loop_dynamic, daemon=True).start()
        elif self.drone_object_name == "Drone1":
            Thread(target=self._control_loop_follower, daemon=True).start()
        self.prev_time = time.time()

    def _connection_failed(self, link_uri, msg):
        print(f"[{self.drone_object_name}] Connection failed: {msg}")

    def _connection_lost(self, link_uri, msg):
        print(f"[{self.drone_object_name}] Connection lost: {msg}")

    def _disconnected(self, link_uri):
        print(f"[{self.drone_object_name}] Disconnected from {link_uri}")

    def _watch_for_key_press(self):
        while self.control:
            if keyboard.is_pressed("esc"):
                self.control = False
                print(f"[{self.drone_object_name}] ESC pressed. Shutting down...")
                break
            time.sleep(0.1)

    def _get_position_data(self, rigid_body_name=None):
        if rigid_body_name is None:
            rigid_body_name = self.drone_object_name
        while True:
            self._mc.waitForNextFrame()
            for name, obj in self._mc.rigidBodies.items():
                if name == rigid_body_name:
                    pos = np.array(obj.position)
                    if np.all(np.abs(pos) > 1e-9) and np.all(np.abs(pos) < 10000):
                        q = obj.rotation
                        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                         1 - 2 * (q.y * q.y + q.z * q.z))
                        return pos, yaw, time.time()
            time.sleep(0.01)

    def pid_control(self, current_pos, target_pos, yaw, dt):
        error = target_pos - current_pos
        error[np.abs(error) < 0.05] = 0.0

        self.integral_error += error * dt
        d_error = (error - self.prev_error) / dt if dt > 0 else np.array([0.0, 0.0, 0.0])
        self.prev_error = error.copy()

        cy, sy = math.cos(yaw), math.sin(yaw)
        local_ctrl_x = cy * error[0] + sy * error[1]
        local_ctrl_y = -sy * error[0] + cy * error[1]

        pitch = self.Kp_xy * local_ctrl_x + self.Kd_xy * d_error[0]
        roll = - (self.Kp_xy * local_ctrl_y + self.Kd_xy * d_error[1])
        thrust = self.Kp_z * error[2] + self.Kd_z * d_error[2]

        pitch_deg = float(np.clip(np.rad2deg(pitch), -15, 15))
        roll_deg = float(np.clip(np.rad2deg(roll), -15, 15))
        thrust_cmd = 35000 + thrust * (50000 / 2.3346)
        thrust_cmd = int(np.clip(thrust_cmd, 30000, 60000))

        print(f"[{self.drone_object_name}] Error: {error}, Pitch: {pitch_deg:.2f}, Roll: {roll_deg:.2f}, Thrust: {thrust_cmd}")
        return pitch_deg, roll_deg, thrust_cmd

    def _control_loop_dynamic(self):
        self._cf.commander.send_setpoint(0, 0, 0, 0)
        print(f"[{self.drone_object_name}] Starting dynamic control loop")
        while self.control:
            now = time.time()
            dt = now - self.prev_time
            elapsed = now - self.start_time

            if not self.external_override:
                if elapsed < 10:
                    self.target = self.base_target
                elif elapsed < 14:
                    t_x = elapsed - 10
                    if t_x <= 2:
                        offset_x = 0.5 * (t_x / 2)
                    else:
                        offset_x = 0.5 * (1 - ((t_x - 2) / 2))
                    self.target = self.base_target + np.array([offset_x, 0, 0])
                elif elapsed < 18:
                    t_y = elapsed - 14
                    if t_y <= 2:
                        offset_y = 0.5 * (t_y / 2)
                    else:
                        offset_y = 0.5 * (1 - ((t_y - 2) / 2))
                    self.target = self.base_target + np.array([0, offset_y, 0])
                elif elapsed < 22:
                    t_z = elapsed - 18
                    if t_z <= 2:
                        offset_z = 0.3 * (t_z / 2)
                    else:
                        offset_z = 0.3 * (1 - ((t_z - 2) / 2))
                    self.target = self.base_target + np.array([0, 0, offset_z])
                else:
                    self.target = self.base_target

            current_pos, yaw, _ = self._get_position_data()
            pitch, roll, thrust = self.pid_control(current_pos, self.target, yaw, dt)
            self._cf.commander.send_setpoint(roll, pitch, 0, thrust)
            self.prev_time = now
            time.sleep(0.05)
        self._cf.commander.send_setpoint(0, 0, 0, 0)
        self._cf.close_link()
        print(f"[{self.drone_object_name}] Dynamic control loop terminated.")

    def _control_loop_follower(self):
        self._cf.commander.send_setpoint(0, 0, 0, 0)
        print(f"[{self.drone_object_name}] Starting follower control loop")
        while self.control:
            now = time.time()
            dt = now - self.prev_time
            self.prev_time = now

            current_pos, yaw, _ = self._get_position_data()
            target_pos, _, _ = self._get_position_data("Drone2")
            self.target = target_pos
            pitch, roll, thrust = self.pid_control(current_pos, self.target, yaw, dt)
            self._cf.commander.send_setpoint(roll, pitch, 0, thrust)
            time.sleep(0.05)
        self._cf.commander.send_setpoint(0, 0, 0, 0)
        self._cf.close_link()
        print(f"[{self.drone_object_name}] Follower control loop terminated.")


if __name__ == '__main__':
    cflib.crtp.init_drivers()

    # Use distinct radio channels for each drone.
    drone1_uri = 'radio://0/80/2M/E7E7E7E7E7'  # Drone1 (follower)
    drone2_uri = 'radio://0/90/2M/E7E7E7E7E8'  # Drone2 (dynamic mover)

    # Instantiate both drones.
    drone1 = DroneController(drone1_uri, 'Drone1')
    drone2 = DroneController(drone2_uri, 'Drone2')

    # Both drones take off concurrently.
    print("Phase 1: Takeoff and hover")
    time.sleep(10)

    # --- Phase 2: Extra dynamic maneuvers for Drone2 ---
    drone2.external_override = True

    # X-Axis Motion: move 0.5 m in x and back over 4 seconds.
    print("Phase 2a: x-axis dynamic motion")
    drone2.target = drone2.base_target + np.array([0.5, 0, 0])
    time.sleep(2)
    drone2.target = drone2.base_target
    time.sleep(2)

    # Y-Axis Motion: move 0.5 m in y and back over 4 seconds.
    print("Phase 2b: y-axis dynamic motion")
    drone2.target = drone2.base_target + np.array([0, 0.5, 0])
    time.sleep(2)
    drone2.target = drone2.base_target
    time.sleep(2)

    # # Z-Axis Motion: move 0.3 m in z (up) and back over 4 seconds.
    # print("Phase 2c: z-axis dynamic motion")
    # drone2.target = drone2.base_target + np.array([0, 0, 0.3])
    # time.sleep(2)
    # drone2.target = drone2.base_target
    # time.sleep(2)

    # --- Phase 3: Landing ---
    print("Phase 3: Landing")
    landing_target_drone1 = np.array([drone1.target[0], drone1.target[1], drone1.initial_position[2]])
    landing_target_drone2 = np.array([drone2.target[0], drone2.target[1], drone2.initial_position[2]])
    drone1.target = landing_target_drone1
    drone2.target = landing_target_drone2
    time.sleep(5)

    # Stop the control loops and exit.
    drone1.control = False
    drone2.control = False
    time.sleep(2)
