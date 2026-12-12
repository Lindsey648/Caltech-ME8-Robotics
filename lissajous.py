"""lissajous.py

   Usage:  python3 lissajous.py <Npan> <Ntilt>

   Show the Lissajous path, for Npan/Ntilt being the number of
   oscillations in pan/tilt respectively.

   Feel free to play - we generally restrict the phase shift
   parameters to get useful paths.  But try all options with
   lissajous-full.py.
"""

# Import useful packages
import sys
import numpy as np 
import matplotlib.pyplot as plt

from matplotlib.patches import Rectangle


# Set the changable parameters.
Npan  = int(sys.argv[1]) if len(sys.argv)>1 else 3
Ntilt = int(sys.argv[2]) if len(sys.argv)>2 else 5

phaseshifted = not ((Ntilt - Npan) % (2 * np.gcd(Ntilt, Npan)))
if phaseshifted:
    start = "top"
else:
    start = "center"


# Define the camera FOV (this should be 4:3 ratio).  Officially it's
# 51deg in pan, 38deg in tilt.  Let's be slighty conservative.
FOVpan  = 48
FOVtilt = 36

# Set the amplitudes to cover the requested area.
Apan  = np.radians(1.5 * FOVpan)        # 72 deg
Atilt = np.radians(1.0 * FOVtilt)       # 36 deg

# Allow only two phase options.
phipan  = 0
phitilt = np.pi/2 if phaseshifted else 0

# Set up the timing to create a full figure.
Tscan = 1.0
t0 = 0
tf = Tscan
t  = np.linspace(t0, tf, 1000)


# Compute a full cycle.
pan  = Apan  * np.sin(2*np.pi * Npan  * (t-t0)/Tscan + phipan)
tilt = Atilt * np.sin(2*np.pi * Ntilt * (t-t0)/Tscan + phitilt)


# Plot the path.
fig, ax = plt.subplots(1, 1)

ax.plot(np.degrees(pan), np.degrees(tilt), 'b-')
ax.set(xlabel='Pan (deg)')
ax.set(ylabel='Tilt (deg)')
ax.set(title=f"Npan={Npan} : Ntilt={Ntilt} -- starting at {start}")

# Set up the grid/scale to match 3*w, 2*h and show the FOV...
(w,h) = (FOVpan/2, FOVtilt/2)
ax.grid()
ax.set(xticks=(-3*w, -2*w, -w, 0, w, 2*w, 3*w))
ax.set(yticks=(      -2*h, -h, 0, h, 2*h     ))
ax.set(xlim=(-3*w-5, 3*w+5))
ax.set(ylim=(-2*h-5, 2*h+5))
ax.set(aspect='equal')
ax.add_patch(Rectangle((-w,-h), 2*w, 2*h, color='r', fc='none', ls='--', lw=2))

plt.show()
