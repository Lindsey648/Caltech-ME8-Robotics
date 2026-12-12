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
while True:
    # Compute the commands for this time step.
    pcmd = 0
    if t < 1.0: #if 0.0 <= t < 1.0, we have 0 velocity
        vcmd = 0
    elif t < 3.0: #if 1.0 <= t < 3.0, we have 1 rad/s velocity but position 0
        vcmd = 1
    elif t >= 3.0:
        vcmd = 0 #if 3.0 <= t < 5.0, we have 0 velocity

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
fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True)

ax1.plot(t_history, pact_history, color='blue', linestyle='-',  label='Act')
ax1.plot(t_history, pcmd_history, color='blue', linestyle='--', label='Cmd')
ax2.plot(t_history, vact_history, color='blue', linestyle='-',  label='Act')
ax2.plot(t_history, vcmd_history, color='blue', linestyle='--', label='Cmd')

ax1.set_title('Robot position and velocity versus time')
ax1.set_ylabel('Position (rad)')
ax2.set_ylabel('Velocity (rad/s)')
ax2.set_xlabel('Time (s)')

ax1.grid()
ax2.grid()
ax1.legend()
ax2.legend()

plt.show()
