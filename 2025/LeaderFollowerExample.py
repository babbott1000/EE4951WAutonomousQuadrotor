from pynput import keyboard

from DroneControlLib import *

MOVE_INCREMENT_SIZE = 0.25
DRONE_OFFSET = 0.5

class PositionController:
    def __init__(self, x, y, z):
        self.x = x
        self.y = y
        self.z = z
        self.key_listener = keyboard.Listener(on_press=self.on_press)
        self.key_listener.start()

    def on_press(self, key):
        try:
            if key.char == "w":
                self.y += MOVE_INCREMENT_SIZE
            elif key.char == "s":
                self.y -= MOVE_INCREMENT_SIZE
            elif key.char == "d":
                self.x += MOVE_INCREMENT_SIZE
            elif key.char == "a":
                self.x -= MOVE_INCREMENT_SIZE
            elif key.char == "e":
                self.z += MOVE_INCREMENT_SIZE
            elif key.char == "q":
                self.z -= MOVE_INCREMENT_SIZE
        except AttributeError:
            pass

    def get_target_pos(self):
        return (self.x, self.y, self.z)

def drone1_goal(run_time: float, controller: DroneController):
    # Set goal positions as a function of time
    cur_pos = controller._current_pos_offset.get_target_pos()
    return cur_pos

def drone2_goal(run_time: float, controller: DroneController):
    # Set goal positions as a function of time
    leader_x, leader_y, leader_z, _, _ = controller.get_position_data("Drone1")
    return leader_x + DRONE_OFFSET, leader_y + DRONE_OFFSET, leader_z + DRONE_OFFSET

if __name__ == '__main__':
    # Initialize the low-level drivers
    cflib.crtp.init_drivers()

    drone1_uri = uri_helper.uri_from_env(default='radio://0/80/2M/E7E7E7E7E7') # radio://USB_ID/CHANNEL/DATA_RATE/ADDRESS
    drone2_uri = uri_helper.uri_from_env(default='radio://0/90/2M/E7E7E7E7E8')
    drone1_pid = PIDControlLoop('Drone1', 0.5, 2.4, 0.0, 0.0, 0.5, 0.8)
    drone2_pid = PIDControlLoop('Drone2', 0.5, 2.4, 0.0, 0.0, 0.5, 0.8)
    drone1 = Drone(drone1_uri, 'Drone1', drone1_pid, drone1_goal)
    drone2 = Drone(drone2_uri, 'Drone2', drone2_pid, drone2_goal)
    controller = DroneController()
    start_x, start_y, start_z, _, _ = controller.get_position_data('Drone1')
    controller._current_pos_offset = PositionController(start_x, start_y, start_z)
    controller.add_drone(drone1)
    controller.add_drone(drone2)
    controller.connect_drones()
