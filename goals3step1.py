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
T = 30.0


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
    velocity = -(2*pi) / 60 #constant velocity - should move 2 pi radians in 60 seconds
    step = int(t) % 16 #step number the code is currently on (0, 1, 2, ... , 15)
    pcmd = velocity * step #computing the position by taking velocity times step to get needed position
    vcmd = 0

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
