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
T = 5.0                         # 5 seconds total run time


#
#  Do not pre-allocate the storage, just create empty lists
#


#
#  Execute the movement.
#

Times = [T - 0.25 * t for t in range(0, 20)]

#looping through the possible times for spline movement
for Time in Times:
    #intialize lists for plotting

    t_history    = []
    pact_history = []
    pcmd_history = []
    vact_history = []
    vcmd_history = []

    #initialize time
    t = 0.0
    #calculating spline initial and final conditions
    p_init = feedback.position[0]
    (t0, v0, p0) = (1.0, 0.0, p_init)
    if p_init < 0.0:
        (tf, vf, pf) = (t0 + Time, 0.0, 1.0)
    else:
        (tf, vf, pf) = (t0 + Time, 0.0, -1.0)
    #calculating total time T, T_move, spline parameters (a, b, c, d)
    T = tf + 1.0
    T_move = tf - t0
    a, b = p0, v0
    c = 3 * (pf - p0) * 1 / T_move**2 - vf * 1 / T_move - 2 * v0 * 1 / T_move
    d = -2 * (pf - p0) * 1 / T_move**3 + vf * 1 / T_move**2 + v0 * 1 / T_move**2

    while True:
        # Compute the commands for this time step.
        if t < t0:
            pcmd = p_init
            vcmd = 0.0
        elif t >= t0 and t <= tf: #move according to the spline
            pcmd = a + b * (t - t0) + c * (t - t0) ** 2 + d * (t - t0) ** 3
            vcmd = b + 2 * c * (t - t0) + 3 * d * (t - t0) ** 2
        else:
            pcmd = pf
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

    #graphing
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

    fig.suptitle(f"Robot position, velocity, and errors versus time for {Time} for spline time")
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

#
#  Plot.
#
# Create a plot of position and velocity, actual and command!

