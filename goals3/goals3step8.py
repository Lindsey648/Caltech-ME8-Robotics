'''goals3democode.py

   Demo code for Goals 3
'''

# Import useful packages
import hebi
import numpy as np              # For future use
import matplotlib.pyplot as plt

from math import pi, sin, cos, asin, acos, atan2, sqrt, inf
from time import sleep, time


#
#  HEBI Initialization
#
#  Create the motor group, and pre-allocate the command and feedback
#  data structures.  Remember to set the names list to match your
#  motor.
#
names = ['2.3']
group = hebi.Lookup().get_group_from_names(['robotlab'], names)
if group is None:
  print("Unable to find both motors " + str(names))
  raise Exception("Unable to connect to motors")

command  = hebi.GroupCommand(group.size)
feedback = hebi.GroupFeedback(group.size)

# Also read the initial position.
feedback = group.get_next_feedback(reuse_fbk=feedback)

# Set the HEBI-related constants.
DT    = 0.01                    # HEBI feedback comes in at 100Hz!
PINIT = feedback.position[0]


#
#  Define the parameters
#


T = 1.0
#calculating intital conditions (intitial position, v_max, and v_max_sim for this movement)
p_init = feedback.position[0]
v_max = 3.0
v_max_sim = 0.90 * v_max #90% of maximum velocity

#calculating first spline initial and final conditions + T_move
p0 = p_init
pf = +pi / 4
T_move = 3 /2 * abs(pf - p0) / v_max_sim
(t0, v0) = (1.0, 0.0)
(tf, vf) = (t0 + T_move, 0.0)
#calculating first spline parameters (a1, b1, c1, d1)
T_f1 = tf
a1, b1 = p0, v0
c1 = 3 * (pf - p0) * 1 / T_move**2 - vf * 1 / T_move - 2 * v0 * 1 / T_move
d1 = -2 * (pf - p0) * 1 / T_move**3 + vf * 1 / T_move**2 + v0 * 1 / T_move**2
#adding T_move to total time T
T += T_move 

#calculating second spline initial and final conditions + T_move
(t0, v0, p0) = (T_f1, 0.0, +pi / 4)
(vf, pf) = (0.0, -pi / 4)
T_move = 3 /2 * abs(pf - p0) / v_max_sim
tf = t0 + T_move
#calculating second spline parameters (a2, b2, c2, d2)
T_f2 = tf
a2, b2 = p0, v0
c2 = 3 * (pf - p0) * 1 / T_move**2 - vf * 1 / T_move - 2 * v0 * 1 / T_move
d2 = -2 * (pf - p0) * 1 / T_move**3 + vf * 1 / T_move**2 + v0 * 1 / T_move**2
#adding T_move to total time T
T += T_move                

##calculating tnird spline initial and final conditions + T_move
(t0, v0, p0) = (T_f2, 0.0, -pi / 4)
(vf , pf) = (0.0, p_init)
T_move = 3 /2 * abs(pf - p0) / v_max_sim
tf = t0 + T_move
#calculating third spline parameters (a3, b3, c3, d3)
T_f3 = tf
a3, b3 = p0, v0
c3 = 3 * (pf - p0) * 1 / T_move**2 - vf * 1 / T_move - 2 * v0 * 1 / T_move
d3 = -2 * (pf - p0) * 1 / T_move**3 + vf * 1 / T_move**2 + v0 * 1 / T_move**2
#adding T_move to total time T
T += T_move

#last segment (staying at final position for 1 sec)
T += 1.0

#
#  Do not pre-allocate the storage, just create empty lists
#
t_history    = []
pact_history = []
pcmd_history = []
vact_history = []
vcmd_history = []


#
#  Execute the movement.
#
# Initialize the time.
t = 0.0

while True:
    # Compute the commands for this time step.
    if t < 1.0:
        pcmd = p_init
        vcmd = 0.0
    elif t >= 1.0 and t < T_f1:
        t0 = 1.0
        pcmd = a1 + b1 * (t - t0) + c1 * (t - t0) ** 2 + d1 * (t - t0) ** 3
        vcmd = b1 + 2 * c1 * (t - t0) + 3 * d1 * (t - t0) ** 2
    elif t >= T_f1 and t < T_f2:
        t0 = T_f1
        pcmd = a2 + b2 * (t - t0) + c2 * (t - t0) ** 2 + d2 * (t - t0) ** 3
        vcmd = b2 + 2 * c2 * (t - t0) + 3 * d2 * (t - t0) ** 2
    elif t >= T_f2 and t < T_f3:
        t0 = T_f2
        pcmd = a3 + b3 * (t - t0) + c3 * (t - t0) ** 2 + d3 * (t - t0) ** 3
        vcmd = b3 + 2 * c3 * (t - t0) + 3 * d3 * (t - t0) ** 2
    else:
        pcmd = p_init
        vcmd = 0.0
        

    # Send the commands.  This returns immediately.
    command.position = [pcmd]
    command.velocity = [vcmd]
    group.send_command(command)

    # Read the actual data. This blocks (internally waits) 10ms for
    # the data and therefor replaces the "sleep(0.01)".
    feedback = group.get_next_feedback(reuse_fbk=feedback)
    pact = feedback.position[0]
    vact = feedback.velocity[0]

    # Store the data for this time step (at the end of the lists).
    t_history.append(t)
    pact_history.append(pact)
    pcmd_history.append(pcmd)
    vact_history.append(vact)
    vcmd_history.append(vcmd)

    # Advance the time.
    t += DT

    # Break (end) the loop, if we run out of time.
    if t >= T:
        break


#
#  Plot.
#
# Create a plot of position and velocity, actual and command!
fig, ((ax_pabs,ax_perr),(ax_vabs,ax_verr)) = plt.subplots(2, 2, sharex=True)

ax_pabs.plot(t_history, pact_history, color='blue', linestyle='-',  label='Act')
ax_pabs.plot(t_history, pcmd_history, color='blue', linestyle='--', label='Cmd')
ax_vabs.plot(t_history, vact_history, color='blue', linestyle='-',  label='Act')
ax_vabs.plot(t_history, vcmd_history, color='blue', linestyle='--', label='Cmd')

p_error = []
for i in range(len(pact_history)):
    p_error.append(pact_history[i] - pcmd_history[i])
v_error = []
for i in range(len(vact_history)):
    v_error.append(vact_history[i] - vcmd_history[i])

ax_perr.plot(t_history, p_error, color='blue', linestyle='-', label='Err')
ax_verr.plot(t_history, v_error, color='blue', linestyle='-', label='Err')

fig.suptitle("Robot position, velocity, and errors versus time")
ax_pabs.set_ylabel('Position (rad)')
ax_vabs.set_ylabel('Velocity (rad/s)')
ax_vabs.set_xlabel('Time (s)')
ax_verr.set_xlabel("Time (s)")

ax_pabs.grid()
ax_vabs.grid()
ax_perr.grid()
ax_verr.grid()

ax_pabs.legend()
ax_vabs.legend()
ax_perr.legend()
ax_verr.legend()

plt.show()
