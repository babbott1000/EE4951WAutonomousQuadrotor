import numpy as np
import math
import time
from threading import Thread
from queue import Queue
import motioncapture



TimeSize=5

# The host name or ip address of the mocap system
host_name = '128.101.167.111'

# The type of the mocap system
# Valid options are: 'vicon', 'optitrack', 'optitrack_closed_source', 'qualisys', 'nokov', 'vrpn', 'motionanalysis'
mocap_system_type = 'vicon'

# The name of the rigid body that represents the Crazyflie (VICON object name)
rigid_body_name = 'box'

class MocapWrapper(Thread):
    def __init__(self, body_name, queue):
        Thread.__init__(self)

        self.body_name = body_name
        self._stay_open = True
        self.queue = queue

        self.start()

    def close(self):
        self._stay_open = False

    def run(self):
        cur_time = None
        prev_time = None
        mc = motioncapture.connect(mocap_system_type, {'hostname': host_name})
        while self._stay_open:
            mc.waitForNextFrame()
            for name, obj in mc.rigidBodies.items():
                if name == self.body_name:
                    cur_time = time.time()
                    # Only send new data if the timestamp is different
                    if cur_time != prev_time:
                        self.queue.put((obj.position, obj.rotation.w, obj.rotation.x, obj.rotation.y, obj.rotation.z, cur_time))
                        prev_time = cur_time



def getPositionData(queue):
    pos, q_w, q_x, q_y, q_z, ts = queue.get()
    # Sometimes Vicon sends data packets that have x, y, and z as either extremely large values or all zero (they're floats so something like 1e-30)
    # Discard that packet and wait for the next one
    while (abs(pos[0]) < 1.0e-9 or abs(pos[0]) > 1.0e4) and (abs(pos[1]) < 1.0e-9 or abs(pos[1]) > 1.0e4) and (abs(pos[2]) < 1.0e-9 or abs(pos[2]) > 1.0e4):
        pos, q_w, q_x, q_y, q_z, ts = queue.get()
    print()
    print(pos)
    print(abs(pos[0]) < 1.0e-9 or abs(pos[0]) > 1.0e4)
    print(abs(pos[1]) < 1.0e-9 or abs(pos[1]) > 1.0e4)
    print(abs(pos[2]) < 1.0e-9 or abs(pos[2]) > 1.0e4)
    print((abs(pos[0]) < 1.0e-9 or abs(pos[0]) > 1.0e4) and (abs(pos[1]) < 1.0e-9 or abs(pos[1]) > 1.0e4) and (abs(pos[2]) < 1.0e-9 or abs(pos[2]) > 1.0e4))
    print(q_w, q_x, q_y, q_z)
    print(ts)
    
    yaw = math.atan2(2*(q_w*q_z + q_x*q_y), 1 - 2*(q_y*q_y + q_z*q_z))

    return pos[0], pos[1], pos[2], yaw, ts



# For the control function the yaw rotational transformation matrix should have already been applied.
# So that the x y and z axis for the drone and the goal are parallel.

# positions should be a matrix which is a rolling buffer of last positions, with the value at 0 being the most recent position
# This is for calculating the Derivative of the PID
# Times is a matrix which follows the times of the data collection of the rolling buffers in seconds

def PIDControl(x_pos, y_pos, z_pos, x_goal, y_goal, z_goal, times):
    
    #Gains
    Kpx=0
    Kpy=0
    Kpz=1.197
    Kdx=0
    Kdy=0
    kdz=0.4104

    #Apply Negative FB
    x_error=x_goal-x_pos
    y_error=y_goal-y_pos
    z_error=z_goal-z_pos
    # print("x_error:", x_error)
    # print("times:", times)

    #Calculate Derivatives
    # print("grad(error)", np.gradient(x_error))
    # print("grad(times)", np.gradient(times))
    # print("grad(error)/grad(times)", np.gradient(x_error)/np.gradient(times))
    dx=np.mean(np.gradient(x_error)/np.gradient(times))
    dy=np.mean(np.gradient(y_error)/np.gradient(times))
    dz=np.mean(np.gradient(z_error)/np.gradient(times))
    # print("dx", dx)

    #where pitch is theta (rotation about the y axis where x is pointing forwards on the aircraft)
    #where roll is phi (rotationa about the x axis where x is pointing forwards on the aircraft)

    theta = Kpx*x_error[TimeSize-1] + Kdx*dx
    phi = Kpy*y_error[TimeSize-1] + Kdy*dy
    thrust = Kpz*z_error[TimeSize-1] + kdz*dz

    #setting Saturation
    if theta > np.deg2rad( 10 ):
        theta = np.deg2rad( 10 )
    if phi > np.deg2rad( 10 ):
        phi = np.deg2rad( 10 )
    if thrust > 2.3346:
        thrust = 2.23346
    thrust=thrust*(65535/2.3346)
    
    return (theta, phi, thrust)



if __name__ == "__main__":
    control=1

    #These goals are in standard unts for mocap
    x_goal=0
    y_goal=0
    z_goal=1

    x_pos=np.zeros(TimeSize)
    y_pos=np.zeros(TimeSize)
    z_pos=np.zeros(TimeSize)
    times=np.zeros(TimeSize)

    # queue size of 1 so that we always grab the most recent data
    vicon_queue = Queue(maxsize=1)

    mocap_wrapper = MocapWrapper(rigid_body_name, vicon_queue)

    while control == 1:
        # print()
        # print()
        X_new, Y_new, Z_new, Yaw, new_time = getPositionData(vicon_queue)
        # print("X_new:", X_new)
        # print("Y_new:", Y_new)
        # print("Z_new:", Z_new)
        # print("Yaw:", Yaw)
        # print("new_time:", new_time)
        
        #       PUT YAW IN RADIANS!! 

        #IF mocapwrapper returns rotation matrix
        # R = MocapWrapper.runRotation()
        # Yaw=math.atan(R[0][1][0],R[0][0][0])

        #IF mocapwrapper returns Yaw
        # [Yaw,Pitch,Roll]=MocapWrapper.runRotation()

        #   ROTATIONS
        RelativeErrorRotation = np.array([[math.cos(Yaw), -math.sin(Yaw), 0], [math.sin(Yaw), math.cos(Yaw), 0], [0,0,1]])
        
        error_global=np.array([[X_new],[Y_new],[Z_new]])

        error_relative=RelativeErrorRotation@error_global

        X_new=error_relative[0]
        Y_new=error_relative[1]
        Z_new=error_relative[2]
        
        if ((X_new != x_pos[TimeSize-1]) and np.abs(X_new)<=10) or ((Y_new != y_pos[TimeSize-1]) and np.abs(Y_new)<=10) or ((Z_new != z_pos[TimeSize-1]) and np.abs(X_new)<=10):
            for i in range(TimeSize-1):
                x_pos[i]=x_pos[i+1]
            x_pos[TimeSize-1]=X_new
            
            for i in range(TimeSize-1):
                y_pos[i]=y_pos[i+1]
            y_pos[TimeSize-1]=Y_new

            for i in range(TimeSize-1):
                z_pos[i]=z_pos[i+1]
            z_pos[TimeSize-1]=Z_new

            for i in range(TimeSize-1):
                times[i]=times[i+1]
            times[TimeSize-1]=new_time

        theta, phi, thrust = PIDControl(x_pos, y_pos, z_pos, x_goal, y_goal, z_goal, times)

        #self._cf.commander.send_setpoint(theta, phi, 0, thrust)
        



    mocap_wrapper.close()

    
