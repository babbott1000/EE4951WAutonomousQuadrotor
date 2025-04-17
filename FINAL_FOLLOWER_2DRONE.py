import numpy as np
import math
import time
import keyboard
import logging
from threading import Thread, Event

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
        self.drone_object_name = drone_object_name  # "Drone2" = dynamic mover; "Drone1" = follower.
        self.control = True
        self.phase = "hover"   # Phases: "hover", "maneuver" (or "follow"), "landing"
        self.external_override = False  # For Drone2: when True, main sets self.target.
        self.follow_enabled = False     # For Drone1: when True, it follows Drone2.
        self.target = None            # Desired target position (x,y,z)
        self.initial_position = None  # Recorded ground position

        # Create events for non-blocking key detection.
        self.enter_event = Event()
        self.f_event = Event()

        # Connect to motion capture system.
        self._mc = motioncapture.connect(mocap_system_type, {'hostname': host_name})

        # Create Crazyflie instance.
        self._cf = Crazyflie(rw_cache='./cache_' + drone_object_name)
        self._cf.connected.add_callback(self._connected)
        self._cf.disconnected.add_callback(self._disconnected)
        self._cf.connection_failed.add_callback(self._connection_failed)
        self._cf.connection_lost.add_callback(self._connection_lost)
        self._cf.open_link(link_uri)

        # PID state initialization.
        self.prev_time = None
        self.prev_error = np.array([0.0, 0.0, 0.0])
        self.integral_error = np.array([0.0, 0.0, 0.0])

        # Set PID gains.
        if self.drone_object_name == "Drone2":
            self.Kp_xy = 1.0
            self.Kd_xy = 1.0
            self.Ki_xy = 0.0
            self.Kp_z  = 2.4
            self.Kd_z  = 0.8
            self.Ki_z  = 0.0
        elif self.drone_object_name == "Drone1":
            self.Kp_xy = 1.0
            self.Kd_xy = 1.0
            self.Ki_xy = 0.0
            self.Kp_z  = 2.4
            self.Kd_z  = 0.8
            self.Ki_z  = 0.0
    def _connected(self, link_uri):
        print(f"[{self.drone_object_name}] Connected to {link_uri}")
        Thread(target=self._watch_for_key_press, daemon=True).start()
        # Acquire the initial position.
        pos, yaw, _ = self._get_position_data()
        self.initial_position = pos
        # Default takeoff target: 1.0 m above ground.
        self.target = np.array([pos[0], pos[1], pos[2] + 1.0])
        if self.drone_object_name == "Drone2":
            self.base_target = self.target.copy()  # For dynamic maneuvers.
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
            # Check for Enter key.
            if keyboard.is_pressed("enter"):
                self.enter_event.set()
            # Check for F key.
            if keyboard.is_pressed("f"):
                self.f_event.set()
            time.sleep(0.005)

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
                        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))
                        return pos, yaw, time.time()
            time.sleep(0.001)

    def pid_control(self, current_pos, target_pos, yaw, dt):
        error = target_pos - current_pos
        error[np.abs(error) < 0.05] = 0.0
        self.integral_error += error * dt
        d_error = (error - self.prev_error)/dt if dt>0 else np.array([0.0,0.0,0.0])
        self.prev_error = error.copy()
        cy, sy = math.cos(yaw), math.sin(yaw)
        local_ctrl_x = cy * error[0] + sy * error[1]
        local_ctrl_y = -sy * error[0] + cy * error[1]
        pitch = self.Kp_xy * local_ctrl_x + self.Kd_xy * d_error[0]
        roll  = - (self.Kp_xy * local_ctrl_y + self.Kd_xy * d_error[1])
        thrust = self.Kp_z * error[2] + self.Kd_z * d_error[2]
        pitch_deg = float(np.clip(np.rad2deg(pitch), -15, 15))
        roll_deg  = float(np.clip(np.rad2deg(roll), -15, 15))
        thrust_cmd = 35000 + thrust * (50000/2.3346)
        thrust_cmd = int(np.clip(thrust_cmd, 30000, 60000))
        print(f"[{self.drone_object_name}] Error: {error}, Pitch: {pitch_deg:.2f}, Roll: {roll_deg:.2f}, Thrust: {thrust_cmd}")
        return pitch_deg, roll_deg, thrust_cmd

    def _execute_landing(self):
        landing_duration = 5.0
        landing_start = time.time()
        start_target = self.target.copy()
        while time.time()-landing_start < landing_duration and self.control:
            now = time.time()
            dt = now - self.prev_time
            alpha = (now - landing_start)/landing_duration
            landing_target = (1-alpha)*start_target + alpha*self.initial_position
            current_pos, current_yaw, _ = self._get_position_data()
            pitch, roll, thrust = self.pid_control(current_pos, landing_target, current_yaw, dt)
            self._cf.commander.send_setpoint(roll, pitch, 0, thrust)
            self.prev_time = now
            time.sleep(0.005)
        self._cf.commander.send_setpoint(0,0,0,0)
        print(f"[{self.drone_object_name}] Landing phase complete.")

    def _control_loop_dynamic(self):
        self._cf.commander.send_setpoint(0,0,0,0)
        print(f"[{self.drone_object_name}] Starting dynamic control loop")
        while self.control:
            if self.phase == "landing":
                self._execute_landing()
                break
            now = time.time()
            dt = now - self.prev_time
            if self.phase == "hover":
                self.target = self.base_target
            # In "maneuver" phase, self.target is updated externally.
            current_pos, yaw, _ = self._get_position_data()
            pitch, roll, thrust = self.pid_control(current_pos, self.target, yaw, dt)
            self._cf.commander.send_setpoint(roll, pitch, 0, thrust)
            self.prev_time = now
            time.sleep(0.005)
        self._cf.commander.send_setpoint(0,0,0,0)
        self._cf.close_link()
        print(f"[{self.drone_object_name}] Dynamic control loop terminated.")

    def _control_loop_follower(self):
        self._cf.commander.send_setpoint(0,0,0,0)
        print(f"[{self.drone_object_name}] Starting follower control loop")
        init_pos, init_yaw, _ = self._get_position_data()
        desired_altitude = self.target[2]  # externally set desired altitude

        # (e.g., 1.5 m)
        hover_target = np.array([init_pos[0], init_pos[1], desired_altitude])
        self.prev_time = time.time()
        while self.control:
            now = time.time()
            dt = now - self.prev_time
            if self.phase == "hover":
                current_target = hover_target
            elif self.phase == "follow":
                # Retrieve Drone2's position and add the follower offset.
                target_pos, _, _ = self._get_position_data("Drone2")
                offset = np.array([0.3, 0.3, -0.5])  # Adjust this value as desired.
                current_target = target_pos + offset
                current_target[2] = hover_target[2]
            elif self.phase == "landing":
                self._execute_landing()
                break
            current_pos, current_yaw, _ = self._get_position_data()
            pitch, roll, thrust = self.pid_control(current_pos, current_target, current_yaw, dt)
            self._cf.commander.send_setpoint(roll, pitch, 0, thrust)
            self.prev_time = now
            time.sleep(0.005)
        self._cf.commander.send_setpoint(0,0,0,0)
        self._cf.close_link()
        print(f"[{self.drone_object_name}] Follower control loop terminated.")

if __name__ == '__main__':
    cflib.crtp.init_drivers()

    # Set distinct radio channels.
    drone1_uri = 'radio://0/80/2M/E7E7E7E7E7'   # Follower (Drone1)
    drone2_uri = 'radio://0/90/2M/E7E7E7E7E8'   # Dynamic mover (Drone2)

    print("Phase 1: Instantiating both drones for concurrent takeoff & hover.")
    drone1 = DroneController(drone1_uri, 'Drone1')
    drone2 = DroneController(drone2_uri, 'Drone2')
    while drone1.initial_position is None or drone2.initial_position is None:
        time.sleep(0.005)
    # Set desired takeoff height (e.g., 1.5 m above ground).
    desired_takeoff_height = 1.0
    drone1.target = drone1.initial_position + np.array([0, 0, desired_takeoff_height])
    drone2.target = drone2.initial_position + np.array([0, 0, desired_takeoff_height])
    drone2.base_target = drone2.target.copy()
    print("Phase 1: Both drones are now hovering at 1.5 m above ground.")

    # Wait for stabilization signal (Enter key detected non-blocking).
    print("Press Enter (non-blocking) to begin dynamic maneuvers and follower mode...")
    while not drone1.enter_event.is_set():
        time.sleep(0.1)
    drone1.enter_event.clear()

    # Phase 2: Set phases.
    drone2.phase = "maneuver"
    drone1.phase = "follow"

    # Now we add multiple maneuvers on Drone2.
    # Maneuver 2a: x-axis positive (move +0.5 m in x).
    print("Phase 2a: Drone2 executing x+ dynamic motion (+0.5m in x).")
    drone2.target = drone2.base_target + np.array([0.5, 0, 0])
    t0 = time.time()
    while time.time() - t0 < 4 and not drone2.enter_event.is_set():
        time.sleep(0.1)
    drone2.enter_event.clear()
    drone2.target = drone2.base_target

    # Maneuver 2b: x-axis negative (move –0.5 m in x).
    print("Phase 2b: Drone2 executing x– dynamic motion (–0.5m in x).")
    drone2.target = drone2.base_target + np.array([-0.5, 0, 0])
    t0 = time.time()
    while time.time() - t0 < 4 and not drone2.enter_event.is_set():
        time.sleep(0.1)
    drone2.enter_event.clear()
    drone2.target = drone2.base_target

    # Maneuver 2c: y-axis positive (+0.5 m in y).
    print("Phase 2c: Drone2 executing y+ dynamic motion (+0.5m in y).")
    drone2.target = drone2.base_target + np.array([0, 0.5, 0])
    t0 = time.time()
    while time.time() - t0 < 4 and not drone2.enter_event.is_set():
        time.sleep(0.1)
    drone2.enter_event.clear()
    drone2.target = drone2.base_target

    # Maneuver 2d: y-axis negative (–0.5 m in y).
    print("Phase 2d: Drone2 executing y– dynamic motion (–0.5m in y).")
    drone2.target = drone2.base_target + np.array([0, -0.5, 0])
    t0 = time.time()
    while time.time() - t0 < 4 and not drone2.enter_event.is_set():
        time.sleep(0.1)
    drone2.enter_event.clear()
    drone2.target = drone2.base_target
    #
    # print("Phase 2c: Drone2 executing y+ dynamic motion (+0.5m in y).")
    # drone2.target = drone2.base_target + np.array([0, 0.5, 0])
    # t0 = time.time()
    # while time.time() - t0 < 4 and not drone2.enter_event.is_set():
    #     time.sleep(0.1)
    # drone2.enter_event.clear()
    # drone2.target = drone2.base_target
    #
    # # Maneuver 2d: y-axis negative (–0.5 m in y).
    # print("Phase 2d: Drone2 executing y– dynamic motion (–0.5m in y).")
    # drone2.target = drone2.base_target + np.array([0, -0.5, 0])
    # t0 = time.time()
    # while time.time() - t0 < 4 and not drone2.enter_event.is_set():
    #     time.sleep(0.1)
    # drone2.enter_event.clear()
    # drone2.target = drone2.base_target

    print("Phase 2: Drone2 executing circular dynamic motion.")
    radius = 0.5
    omega = 2 * math.pi / 8  # Complete one circle in 8 seconds.
    t0 = time.time()
    while time.time() - t0 < 8 and not drone2.enter_event.is_set():
        t = time.time() - t0
        offset_x = radius * math.cos(omega * t)
        offset_y = radius * math.sin(omega * t)
        drone2.target = drone2.base_target + np.array([offset_x, offset_y, 0])
        time.sleep(0.05)
    drone2.enter_event.clear()
    drone2.target = drone2.base_target

    print("Phase 2: Drone2 executing circular dynamic motion.")
    radius = 0.5
    omega = 2 * math.pi / 8  # Complete one circle in 8 seconds.
    t0 = time.time()
    while time.time() - t0 < 8 and not drone2.enter_event.is_set():
        t = time.time() - t0
        offset_x = radius * math.cos(omega * t)
        offset_y = radius * math.sin(omega * t)
        drone2.target = drone2.base_target + np.array([offset_x, offset_y, 0])
        time.sleep(0.05)
    drone2.enter_event.clear()
    drone2.target = drone2.base_target


    print("Phase 2: Drone2 executing circular dynamic motion.")
    radius = 0.5
    omega = 2 * math.pi / 8  # Complete one circle in 8 seconds.
    t0 = time.time()
    while time.time() - t0 < 8 and not drone2.enter_event.is_set():
        t = time.time() - t0
        offset_x = radius * math.cos(omega * t)
        offset_y = radius * math.sin(omega * t)
        
        drone2.target = drone2.base_target + np.array([offset_x, offset_y, 0])
        time.sleep(0.05)
    drone2.enter_event.clear()
    drone2.target = drone2.base_target

    print("Phase 2: Drone2 executing circular dynamic motion.")
    radius = 0.5
    omega = 2 * math.pi / 8  # Complete one circle in 8 seconds.
    t0 = time.time()
    while time.time() - t0 < 8 and not drone2.enter_event.is_set():
        t = time.time() - t0
        offset_x = radius * math.cos(omega * t)
        offset_y = radius * math.sin(omega * t)
        drone2.target = drone2.base_target + np.array([offset_x, offset_y, 0])
        time.sleep(0.05)
    drone2.enter_event.clear()
    drone2.target = drone2.base_target

    # Maneuver 2e: z-axis positive (+0.5 m in z; i.e. climb higher).
    # print("Phase 2e: Drone2 executing z+ dynamic motion (+0.5m in z).")
    # drone2.target = drone2.base_target + np.array([0, 0, 0.5])
    # t0 = time.time()
    # while time.time() - t0 < 4 and not drone2.enter_event.is_set():
    #     time.sleep(0.1)
    # drone2.enter_event.clear()
    # drone2.target = drone2.base_target
    #
    # # Maneuver 2f: z-axis negative (–0.5 m in z; i.e. lower down).
    # print("Phase 2f: Drone2 executing z– dynamic motion (–0.5m in z).")

    # drone2.target = drone2.base_target + np.array([0, 0, -0.5])
    # t0 = time.time()
    # while time.time() - t0 < 4 and not drone2.enter_event.is_set():
    #     time.sleep(0.1)
    # drone2.enter_event.clear()
    # drone2.target = drone2.base_target

    # Landing option: if the user wants forced landing (return to initial xy), press F.
    print("Press F (non-blocking) now for forced landing (return to initial xy) or press Enter for normal landing.")
    t0 = time.time()
    forced = False
    while time.time() - t0 < 3:
        if drone1.f_event.is_set():
            forced = True
            drone1.f_event.clear()
            break
        elif drone1.enter_event.is_set():
            drone1.enter_event.clear()
            break
        time.sleep(0.1)
    if forced:
        print("Forced landing activated: Overriding target xy to initial positions.")
        drone1.target = np.array([drone1.initial_position[0], drone1.initial_position[1], drone1.target[2]])
        drone2.target = np.array([drone2.initial_position[0], drone2.initial_position[1], drone2.target[2]])
    # Set both drones to landing phase.
    drone1.phase = "landing"
    drone2.phase = "landing"
    print("Phase 3: Landing initiated. Press Enter (non-blocking) when landing appears complete to stop control loops.")
    while not drone1.enter_event.is_set():
        time.sleep(0.1)
    drone1.enter_event.clear()
    drone1.control = False
    drone2.control = False
    print("Control loops stopped.")
