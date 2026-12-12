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
T = 5.0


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

#calculate the constant velocity based on the initial and final positions
p_init = feedback.position[0]
if p_init < 0:
    p_final = 1.0
else:
    p_final = -1.0
velocity = (p_final - p_init) / (4.0 - 1.0)

while True:
    # Compute the commands for this time step.
    if t < 1.0: #stay at inital position
        pcmd = p_init
        vcmd = 0.0
    elif t >= 1.0 and t < 4.0: #mooe to final position with constant velocity
        pcmd = p_init + velocity * (t - 1.0)
        vcmd = velocity
    else: #stay at final position
        pcmd = p_final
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
