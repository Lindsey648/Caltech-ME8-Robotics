"""lissajous-sliders.py

   Usage:  python3 lissajous-sliders.py

   Show the Lissajous path, providing sliders for
     Npan       Number of oscillations in pan
     Ntilt      Number of oscillations in tilt

   Feel free to play - we generally restrict the phase shift
   parameters to get useful paths.  But try all options with
   lissajous-full.py.
"""

# Import useful packages
import sys
import numpy as np 
import matplotlib.pyplot as plt

from matplotlib.patches import Rectangle
from matplotlib.widgets import Slider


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

line, = ax.plot(np.degrees(pan), np.degrees(tilt), 'b-')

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


#
#   Add the sliders
#

# Adjust the main plot to make room for the sliders.
fig.subplots_adjust(left=0.2, bottom=0.2)

axisNpan  = fig.add_axes([0.20, 0.05, 0.70,   0.03])
axisNtilt = fig.add_axes([0.05, 0.20, 0.0225, 0.68])

# Create the sliders.
slideNpan  = Slider(axisNpan,  "Pan",  1.0, 7.0, valstep=1.0,
                    valinit=Npan,  color="blue")
slideNtilt = Slider(axisNtilt, "Tilt", 1.0, 7.0, valstep=1.0,
                    valinit=Ntilt, color="green", orientation="vertical")

# Function to update the plot.
def update(arg):
    # Update the parameters.
    Npan  = int(slideNpan.val)
    Ntilt = int(slideNtilt.val)

    phaseshifted = not ((Ntilt - Npan) % (2 * np.gcd(Ntilt, Npan)))
    phitilt      = np.pi/2 if phaseshifted else 0
    start        = "top" if phaseshifted else "center"

    # Update the data.
    pan  = Apan  * np.sin(2*np.pi * Npan  * (t-t0)/Tscan + phipan)
    tilt = Atilt * np.sin(2*np.pi * Ntilt * (t-t0)/Tscan + phitilt)

    # Update the plot.
    line.set_xdata(np.degrees(pan))
    line.set_ydata(np.degrees(tilt))
    ax.set_title(f"Npan={Npan} : Ntilt={Ntilt} -- starting at {start}")
    fig.canvas.draw_idle()

# Enable the sliders.
slideNpan.on_changed(update)
slideNtilt.on_changed(update)

plt.show()
