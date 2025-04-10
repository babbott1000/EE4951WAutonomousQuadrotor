import numpy as np
import math
import time
import signal
from pynput import keyboard

import logging
import time
from threading import Thread
import motioncapture

import cflib
from cflib.crazyflie import Crazyflie
from cflib.utils import uri_helper


TimeSize = 5

# The host name or ip address of the mocap system
host_name = '128.101.167.111'

# The type of the mocap system
# Valid options are: 'vicon', 'optitrack', 'optitrack_closed_source', 'qualisys', 'nokov', 'vrpn', 'motionanalysis'
mocap_system_type = 'vicon'

# The name of the rigid body that represents the Crazyflie (VICON object name)
drone_object_name = 'Drone1'
ground_object_name = 'Drone2'

logging.basicConfig(level=logging.ERROR)

class DummyCommander:
    def __init__(self, name):
        self.name = name

    def send_setpoint(self, roll, pitch, yawrate, thrust):
        pass

class DummyCallbackManager:
    def __init__(self, name):
        self.name = name

    def add_callback(self, _):
        print(f"Adding callback to {self.name}")

class DummyDrone:
    def __init__(self, name):
        self.name = name
        self.commander = DummyCommander(name)
        self.connected = DummyCallbackManager("connected")
        self.disconnected = DummyCallbackManager("disconnected")
        self.connection_failed = DummyCallbackManager("connection_failed")
        self.connection_lost = DummyCallbackManager("connection_lost")
    
    def open_link(self, uri):
        print(f"Opening link to {uri}")

    def close_link(self):
        print(f"Closing link")

class Drone:
    def __init__(self, link_uri, name, control_func, goal_func):
        self.link_uri = link_uri
        self.name = name
        self.control_func = control_func
        # control_func(x_pos, y_pos, z_pos, x_goal, y_goal, z_goal, Yaw, times): -> (theta, -phi, int(thrust))
        self.goal_func = goal_func
        # goal_func(current_time, drone_positions): -> x_goal, y_goal, z_goal


class DroneController:
    """Example that connects to a Crazyflie and ramps the motors up/down and
    the disconnects"""

    def __init__(self):
        """ Initialize and run the example with the specified link_uri """
        self._mc = motioncapture.connect(mocap_system_type, {'hostname': host_name})
        self.drones = {}
        self.latest_positions = {}
        self.control = False
        self.position_thread = Thread(target=self._read_position_data, daemon=True)

    def add_drone(self, drone):
        cache_dir = "./%scache" % drone.name
        # drone._cf = DummyDrone(drone.name) 
        drone._cf = Crazyflie(rw_cache=cache_dir)

        drone._cf.connected.add_callback(self._connected)
        drone._cf.disconnected.add_callback(self._disconnected)
        drone._cf.connection_failed.add_callback(self._connection_failed)
        drone._cf.connection_lost.add_callback(self._connection_lost)

        self.drones[drone.link_uri] = drone

    def cleanup(self):
        self.control = False
        self.key_listener.stop()

    def sig_handler(self, sig, frame):
        self.cleanup()

    def on_press(self, key):
        if key == keyboard.Key.esc:
            self.cleanup()

    def connect_drones(self):
        self.control = True
        self.position_thread.start()
        self.key_listener = keyboard.Listener(on_press=self.on_press)
        self.key_listener.start()
        signal.signal(signal.SIGINT, self.sig_handler)
        signal.signal(signal.SIGTERM, self.sig_handler)

        for uri, drone in self.drones.items():
            drone._cf.open_link(uri)
            print('Connecting to %s' % uri)

        self._control_loop()

    def _connected(self, link_uri):
        """ This callback is called form the Crazyflie API when a Crazyflie
        has been connected and the TOCs have been downloaded."""

        # Start a separate thread to do the motor test.
        # Do not hijack the calling thread!
        print('Connected to %s successfully' % (link_uri))

    def _connection_failed(self, link_uri, msg):
        """Callback when connection initial connection fails (i.e no Crazyflie
        at the specified address)"""
        print('Connection to %s failed: %s' % (link_uri, msg))

    def _connection_lost(self, link_uri, msg):
        """Callback when disconnected after a connection has been made (i.e
        Crazyflie moves out of range)"""
        print('Connection to %s lost: %s' % (link_uri, msg))

    def _disconnected(self, link_uri):
        """Callback when the Crazyflie is disconnected (called in all cases)"""
        print('Disconnected from %s' % link_uri)

    def _read_position_data(self):
        """ Reads position data from the motion capture system and returns x,y,z, yaw, and a timestamp """
        while self.control:
            self._mc.waitForNextFrame()
            for name, obj in self._mc.rigidBodies.items():
                # Position data is sent as [x, y, z]
                pos = obj.position
                # Rotation data is sent as a quaternion object with w,x,y,z values
                q_w = obj.rotation.w
                q_x = obj.rotation.x
                q_y = obj.rotation.y
                q_z = obj.rotation.z

                # Sometimes Vicon sends data packets that have x, y, and z as either extremely large values or all zero (they're floats so something like 1e-30)
                # Discard that packet and wait for the next one
                # This is a temporary solution until a more reliable way to detect those bad packets is found
                # while ((np.abs(pos[0]) < 1.0e-9 or np.abs(pos[0]) > 1.0e4) or (np.abs(pos[1]) < 1.0e-9 or np.abs(pos[1]) > 1.0e4) or (np.abs(pos[2]) < 1.0e-9 or np.abs(pos[2]) > 1.0e4)):
                if np.abs(pos[0]) < 0.000000001 or np.abs(pos[0]) > 10000 or np.abs(
                        pos[1]) < 0.000000001 or np.abs(pos[1]) > 10000 or np.abs(
                        pos[2]) < 0.000000001 or np.abs(pos[2]) > 10000:
                    continue

                yaw = math.atan2(2 * (q_w * q_z + q_x * q_y), 1 - 2 * (q_y * q_y + q_z * q_z))
                timestamp = time.time()
                self.latest_positions[name] = (pos[0], pos[1], pos[2], yaw, timestamp)
                time.sleep(0.02)

    def _get_position_data(self, name):
        if name in self.latest_positions:
            return self.latest_positions[name]
        else:
            return (0, 0, 0, 0, 0)

    def _control_loop(self):
        """ The main loop of the controller code """
        # These goals are in standard unts for mocap (should be in meters)
        self.ZeroTime = time.time()

        # Initial goal states
        x_goal = 0
        y_goal = 0
        z_goal = 0

        # Initialize position and time buffers
        all_x_pos = {}
        all_y_pos = {}
        all_z_pos = {}
        all_times = {}

        for drone in self.drones.values():
            all_x_pos[drone.name] = np.zeros(TimeSize)
            all_y_pos[drone.name] = np.zeros(TimeSize)
            all_z_pos[drone.name] = np.zeros(TimeSize)

            # Time buffers should be different so there are no divide by zero errors at startup
            all_times[drone.name] = np.array([
                self.ZeroTime - 0.07,
                self.ZeroTime - 0.05,
                self.ZeroTime - 0.04,
                self.ZeroTime - 0.02,
                self.ZeroTime - 0.01
            ])

            # Unlock startup thrust protection
            drone._cf.commander.send_setpoint(0, 0, 0, 0)

        while self.control:
            RunTime = time.time() - self.ZeroTime
            for drone in self.drones.values():
                x_pos = all_x_pos[drone.name]
                y_pos = all_y_pos[drone.name]
                z_pos = all_z_pos[drone.name]
                times = all_times[drone.name]

                x_goal, y_goal, z_goal = drone.goal_func(RunTime, self)

                X_new, Y_new, Z_new, Yaw, new_time = self._get_position_data(drone.name)
                # print(self._get_position_data(drone.name))

                # Not sure if we actually need this check
                if ((X_new != x_pos[-1]) and np.abs(X_new) <= 10) or ((Y_new != y_pos[-1]) and np.abs(Y_new) <= 10) or (
                        (Z_new != z_pos[-1]) and np.abs(X_new) <= 10) and (new_time != times[-1]):
                    for i in range(TimeSize - 1):
                        x_pos[i] = x_pos[i + 1]
                    x_pos[-1] = X_new

                    for i in range(TimeSize - 1):
                        y_pos[i] = y_pos[i + 1]
                    y_pos[-1] = Y_new

                    for i in range(TimeSize - 1):
                        z_pos[i] = z_pos[i + 1]
                    z_pos[-1] = Z_new

                    for i in range(TimeSize - 1):
                        times[i] = times[i + 1]
                    times[-1] = new_time

                pitch, roll, thrust = drone.control_func(x_pos, y_pos, z_pos, x_goal, y_goal, z_goal, Yaw, times)

                print(f"Setting (name: {drone.name}) roll {roll}, pitch {pitch}, 0, thrust {thrust}")
                drone._cf.commander.send_setpoint(roll, pitch, 0, thrust)

        # This is where we would put any code to be run before the program ends
        print("\nKill button pressed, shutting down")
        for drone in self.drones.values():
            drone._cf.commander.send_setpoint(0, 0, 0, 0)
            drone._cf.close_link()


def drone_PID(x_pos, y_pos, z_pos, x_goal, y_goal, z_goal, Yaw, times):
    """ Takes in positional data and returns control parameters (roll, pitch, thrust) """
    # Gains
    Kpx = 1.2 # 1.3291
    Kpy = Kpx
    Kpz = 80000 * 0.8
    Kdx = 1.2 # 0.8155
    Kdy = Kdx
    kdz = 80000 * 0.125 # 0.4104

    # Kpx = 1.2
    # Kpy = Kpx
    # Kdx = 1.2
    # Kdy = Kdx
    #
    # # Gains for altitude (z)
    # Kpz = 1.0   # Lowered to reduce overshoot
    # kdz = 1.0   # Increased for more damping

    # Apply Negative FB
    x_error = x_goal - x_pos
    y_error = y_goal - y_pos
    z_error = z_goal - z_pos

    cos_yaw = math.cos(Yaw)
    sin_yaw = math.sin(Yaw)

    for i in range(len(x_error)):
        global_errors = np.array([[x_error[i]], [y_error[i]], [z_error[i]]])
        RelativeErrorRotation = np.array([[cos_yaw, sin_yaw, 0], [-sin_yaw, cos_yaw, 0], [0, 0, 1]])

        Local_errors = RelativeErrorRotation @ global_errors #put errors in term of drone

        x_error[i] = Local_errors[0][0]
        y_error[i] = Local_errors[1][0]
        z_error[i] = Local_errors[2][0]
    # print(x_error[-1], "\t", y_error[-1], "\t", z_error[-1], "\t", Yaw, "          ", end="\r")

    # Calculate Derivatives
    dx = np.mean(np.gradient(x_error) / np.gradient(times))
    dy = np.mean(np.gradient(y_error) / np.gradient(times))
    dz = np.mean(np.gradient(z_error) / np.gradient(times))

    # pitch is theta (rotation about the y axis where x is pointing forwards on the aircraft)
    # roll is phi (rotation about the x axis where x is pointing forwards on the aircraft)
    theta = Kpx * x_error[-1] + Kdx * dx
    phi = Kpy * y_error[-1] + Kdy * dy
    thrust = Kpz * z_error[-1] + kdz * dz

    theta = np.rad2deg(theta)
    phi = np.rad2deg(phi)

    # Setting saturation
    if theta > 15:
        theta = 15
    elif theta < -15:
        theta = -15

    if phi > 15:
        phi = 15
    elif phi < -15:
        phi = -15

    thrust = int(thrust) + 45000
    if thrust > 0xffff:
        thrust = 0xffff
    elif thrust < 0:
        thrust = 0

    # Drone's z-axis points down, so flip the sign of the roll to compensate
    # print(thrust)
    return (theta, -phi, thrust)


def drone1_goal(run_time, controller):
    # Set goal positions as a function of time
    if run_time < 3 or run_time > 10:
        x_goal = 0
        y_goal = 0
        z_goal = 0.3
    else:
        x_goal, y_goal, z_box, _, _ = controller._get_position_data(ground_object_name)
        z_goal = z_box + 1.5

    return x_goal, y_goal, z_goal

def drone2_goal(run_time, controller):
    # Set goal positions as a function of time
    x_goal = 1.0
    y_goal = 0
    if run_time > 10:
        z_goal = 13 / 3 - run_time / 3 # 2 * (run_time * (run_time - 200)) / -100 # 1.0
    else:
        z_goal = 0.3

    return x_goal, y_goal, z_goal


if __name__ == '__main__':
    # Initialize the low-level drivers
    cflib.crtp.init_drivers()

    drone1_uri = uri_helper.uri_from_env(default='radio://0/80/2M/E7E7E7E7E7')
    drone2_uri = uri_helper.uri_from_env(default='radio://0/90/2M/E7E7E7E7E8')
    drone1 = Drone(drone1_uri, 'Drone1', drone_PID, drone1_goal)
    drone2 = Drone(drone2_uri, 'Drone2', drone_PID, drone2_goal)
    controller = DroneController()
    controller.add_drone(drone1)
    controller.add_drone(drone2)
    controller.connect_drones()
