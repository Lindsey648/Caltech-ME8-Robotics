# Import useful packages
import hebi
import numpy as np              # For future use
import matplotlib.pyplot as plt

from math import pi, sin, cos, asin, acos, atan2, sqrt, inf
from time import sleep, time
from keycheck import kbhit, getch


#
#  HEBI Initialization
#
#  Create the motor group, and pre-allocate the command and feedback
#  data structures.  Remember to set the names list to match your
#  motor.
#

names = ['2.3', '5.5']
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

pinit_pan = feedback.position[0]
pinit_tilt = feedback.position[1]
VMAX_PAN = 3.0
VMAX_TILT = 2.5
OFFSET = -0.353457


holding = True

phold_pan = pinit_pan
p0_pan = pinit_pan
pf_pan = pinit_pan
v0_pan, vf_pan = 0.0, 0.0

phold_tilt = pinit_tilt
p0_tilt = pinit_tilt
pf_tilt = pinit_tilt
v0_tilt, vf_tilt = 0.0, 0.0

t0 = 0.0
tf = inf #holding indefinitely, not 0.0


def movetime(p0, pf, v0, vf, vmax):
    amax = vmax / 0.4
    textra_v0 = abs(v0) / amax
    textra_vf = abs(vf) / amax
    
    tm = textra_v0 + 3/2 * abs(pf - p0) / vmax + textra_vf
    return max(tm, 0.1) #minimum move time avoids divide-by-zero

def spline_params(t0, tf, p0, v0, pf, vf):
    T = tf - t0
    a = p0
    b = v0
    c = 3 * (pf - p0) * 1 / T**2 - vf * 1 / T - 2 * v0 * 1 / T
    d = -2 * (pf - p0) * 1 / T**3 + vf * 1 / T**2 + v0 * 1 / T**2
    return (a, b, c, d)

def calc_spline(t, t0, tf, p0, v0, pf, vf):
    (a, b, c, d) = spline_params(t0, tf, p0, v0, pf, vf)
    pcmd = a + b * (t - t0) + c * (t - t0) ** 2 + d * (t - t0) ** 3
    vcmd = b + 2 * c * (t - t0) + 3 * d * (t - t0) ** 2
    return (pcmd, vcmd)
    



#
#
#  Do not pre-allocate the storage, just create empty lists
#
t_history    = []
pact_pan_history, pact_tilt_history = [], []
pcmd_pan_history, pcmd_tilt_history= [], []
vact_pan_history, vact_tilt_history = [], []
vcmd_pan_history, vcmd_tilt_history = [], []


#
#  Execute the movement.
#
# Initialize the time.
t = 0.0
while True:
    # Compute the commands for this time step.

    if holding:
        pcmd_pan = phold_pan
        pcmd_tilt = phold_tilt
        vcmd_pan = 0.0
        vcmd_tilt = 0.0
    else:
        (pcmd_pan, vcmd_pan) = calc_spline(t, t0, tf, p0_pan, v0_pan, pf_pan, vf_pan)
        (pcmd_tilt, vcmd_tilt) = calc_spline(t, t0, tf, p0_tilt, v0_tilt, pf_tilt, vf_tilt)
        
        

    # Send the commands.  This returns immediately.
    command.position = [pcmd_pan + OFFSET, pcmd_tilt + OFFSET]
    command.velocity = [vcmd_pan, vcmd_tilt]
    group.send_command(command)

    # Read the actual data. This blocks (internally waits) 10ms for
    # the data and therefor replaces the "sleep(0.01)".
    feedback = group.get_next_feedback(reuse_fbk=feedback)
    pact_pan, pact_tilt = feedback.position[0], feedback.position[1]
    vact_pan, vact_tilt = feedback.velocity[0], feedback.velocity[1]

    # Store the data for this time step (at the end of the lists).
    t_history.append(t)
    pact_pan_history.append(pact_pan - OFFSET)
    pact_tilt_history.append(pact_tilt - OFFSET)

    pcmd_pan_history.append(pcmd_pan)
    pcmd_tilt_history.append(pcmd_tilt)

    vact_pan_history.append(vact_pan)
    vact_tilt_history.append(vact_tilt)

    vcmd_pan_history.append(vcmd_pan)
    vcmd_tilt_history.append(vcmd_tilt)
    
    c = getch()
    if c:
        # Report the key
        print("Saw key ’%c’" % c)
    
    if c == "q":
        break
    elif c == "a":
        holding = False
        t0 = t
        p0_pan, pf_pan = pcmd_pan, +pi/3
        p0_tilt, pf_tilt = pcmd_tilt, 0.0
        v0_pan, vf_pan = vcmd_pan, 0.0
        v0_tilt, vf_tilt = vcmd_tilt, 0.0
        tf = t0 + max(movetime(p0_pan, pf_pan, v0_pan, vf_pan, VMAX_PAN), movetime(p0_tilt, pf_tilt, v0_tilt, vf_tilt, VMAX_TILT))
    elif c == "b":
        holding = False
        t0 = t
        p0_pan, pf_pan = pcmd_pan, -pi/3
        p0_tilt, pf_tilt = pcmd_tilt, 0.0
        v0_pan, vf_pan = vcmd_pan, 0.0
        v0_tilt, vf_tilt = vcmd_tilt, 0.0
        tf = t0 + max(movetime(p0_pan, pf_pan, v0_pan, vf_pan, VMAX_PAN), movetime(p0_tilt, pf_tilt, v0_tilt, vf_tilt, VMAX_TILT))
    elif c == "c":
        holding = False
        t0 = t
        p0_pan, pf_pan = pcmd_pan, +pi/3
        p0_tilt, pf_tilt = pcmd_tilt, -pi/4
        v0_pan, vf_pan = vcmd_pan, 0.0
        v0_tilt, vf_tilt = vcmd_tilt, 0.0
        tf = t0 + max(movetime(p0_pan, pf_pan, v0_pan, vf_pan, VMAX_PAN), movetime(p0_tilt, pf_tilt, v0_tilt, vf_tilt, VMAX_TILT))
    elif c == "d":
        holding = False
        t0 = t
        p0_pan, pf_pan = pcmd_pan, 0.0
        p0_tilt, pf_tilt = pcmd_tilt, +pi/6
        v0_pan, vf_pan = vcmd_pan, 0.0
        v0_tilt, vf_tilt = vcmd_tilt, 0.0
        tf = t0 + max(movetime(p0_pan, pf_pan, v0_pan, vf_pan, VMAX_PAN), movetime(p0_tilt, pf_tilt, v0_tilt, vf_tilt, VMAX_TILT))
    elif c == "e":
        holding = False
        t0 = t
        p0_pan, pf_pan = pcmd_pan, -pi/4
        p0_tilt, pf_tilt = pcmd_tilt, -pi/6
        v0_pan, vf_pan = vcmd_pan, 0.0
        v0_tilt, vf_tilt = vcmd_tilt, 0.0
        tf = t0 + max(movetime(p0_pan, pf_pan, v0_pan, vf_pan, VMAX_PAN), movetime(p0_tilt, pf_tilt, v0_tilt, vf_tilt, VMAX_TILT))
    elif c == "z":
        holding = False
        t0 = t
        p0_pan, pf_pan = pcmd_pan, 0.0
        p0_tilt, pf_tilt = pcmd_tilt, 0.0
        v0_pan, vf_pan = vcmd_pan, 0.0
        v0_tilt, vf_tilt = vcmd_tilt, 0.0
        tf = t0 + max(movetime(p0_pan, pf_pan, v0_pan, vf_pan, VMAX_PAN), movetime(p0_tilt, pf_tilt, v0_tilt, vf_tilt, VMAX_TILT))
    elif t + DT > tf:
        holding = True
        phold_pan = pcmd_pan
        phold_tilt = pcmd_tilt
        tf = inf
    
    t += DT


#
#  Plot.
#
# Create a plot of position and velocity, actual and command!
fig, ((ax_pabs_pan,ax_vabs_pan),(ax_pabs_tilt,ax_vabs_tilt)) = plt.subplots(2, 2, sharex=True)

ax_pabs_pan.plot(t_history, pact_pan_history, color='blue', linestyle='-',  label='Act')
ax_pabs_pan.plot(t_history, pcmd_pan_history, color='blue', linestyle='--', label='Cmd')

ax_vabs_pan.plot(t_history, vact_pan_history, color='blue', linestyle='-', label='Act')
ax_vabs_pan.plot(t_history, vcmd_pan_history, color='blue', linestyle='--', label='Cmd')

ax_pabs_tilt.plot(t_history, pact_tilt_history, color='green', linestyle='-',  label='Act')
ax_pabs_tilt.plot(t_history, pcmd_tilt_history, color='green', linestyle='--',  label='Cmd')

ax_vabs_tilt.plot(t_history, vact_tilt_history, color='green', linestyle='-', label='Act')
ax_vabs_tilt.plot(t_history, vcmd_tilt_history, color='green', linestyle='--', label='Cmd')

fig.suptitle("Robot position and velocity versus time")
ax_pabs_pan.set_ylabel('Position for pan (rad)')
ax_vabs_pan.set_ylabel('Velocity for pan(rad/s)')
ax_pabs_tilt.set_ylabel('Position for tilt (rad)')
ax_vabs_tilt.set_ylabel('Velocity for tilt (rad/s)')

ax_pabs_tilt.set_xlabel('Time (s)')
ax_vabs_tilt.set_xlabel("Time (s)")

ax_pabs_pan.grid()
ax_vabs_pan.grid()
ax_pabs_tilt.grid()
ax_vabs_tilt.grid()

ax_pabs_pan.legend()
ax_vabs_pan.legend()
ax_pabs_tilt.legend()
ax_vabs_tilt.legend()

plt.show()
