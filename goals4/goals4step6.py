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

pinit = feedback.position[0]
VMAX = 3.0
VMAX_SIM = 0.90 * VMAX


holding = True
phold = pinit
p0 = pinit
pf = pinit
v0, vf = 0.0, 0.0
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
    
    if holding:
        pcmd = phold
        vcmd = 0.0
    else:
        (pcmd, vcmd) = calc_spline(t, t0, tf, p0, v0, pf, vf)
    
    if abs(vcmd) > VMAX:
        print("Exceeding max velocity!")
        
        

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
    
    c = getch()
    if c:
        # Report the key
        print("Saw key ’%c’" % c)
    
    if c == "q":
        break
    elif c == "a" or c == "b" or c == "i":
        holding = False
        t0, p0, v0 = t, pcmd, vcmd
        if c == "a":
            pf = +pi/2
        elif c == "b":
            pf = -pi/2
        else:
            pf = pinit
        tf, vf = t0 + movetime(p0, pf, v0, vf, VMAX), 0.0
    elif not holding and t + DT > tf:
        holding = True
        phold = pcmd
        tf = inf
    
    t += DT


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
