# Import useful packages
import hebi
import numpy as np              # For future use
import matplotlib.pyplot as plt

from math import pi, sin, cos, asin, acos, atan2, sqrt, inf
from time import sleep, time
from keycheck import kbhit, getch
from enum import Enum


#
#  HEBI Initialization
#
#  Create the motor group, and pre-allocate the command and feedback
#  data structures.  Remember to set the names list to match your
#  motor.
#

class Traj(Enum):
    HOLD = 0
    SPLINE = 1
    SINE = 2

class Mode(Enum):
    POINTING = 0
    TRACKING = 1
    SCANNING = 2

def controller(shared):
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

    pinit_pan = feedback.position[0]
    pinit_tilt = feedback.position[1]
    VMAX_PAN = 3.0
    VMAX_TILT = 2.5
    #OFFSET = -0.353457
    #OFFSET = -2.0975
    #OFFSET = -0.0
    OFFSET = + pi / 8 - pi / 4 - pi / 4

    traj = Traj.HOLD

    phold_pan = pinit_pan
    p0_pan = pinit_pan
    pf_pan = pinit_pan
    v0_pan, vf_pan = 0.0, 0.0

    phold_tilt = pinit_tilt - OFFSET
    p0_tilt = pinit_tilt
    pf_tilt = pinit_tilt
    v0_tilt, vf_tilt = 0.0, 0.0
    
    A_pan, A_tilt = 72, 36
    N_pan, N_tilt = 3, 5
    phi_pan, phi_tilt = pi / 2, 0.0
    T_scan = 20
    

    t0 = 0.0
    tf = inf #holding indefinitely, not 0.0
    from_scanning = False
    t_scan_end = inf
    t_point_end = inf #pointing at object for 5 seconds before moving to the next
    def movetime(p0, pf, v0, vf, vmax):
        amax = vmax / 1.0
        textra_v0 = abs(v0) / amax
        textra_vf = abs(vf) / amax
    
        tm = textra_v0 + 3/2 * abs(pf - p0) / vmax + textra_vf
        return max(tm, 0.5) #minimum move time avoids divide-by-zero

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
    def calc_lissajous(t, t0, A, N, phi, T_scan):
        pcmd = A * sin(2 * pi * N / T_scan * (t - t0) + phi)
        vcmd = A * 2 * pi * N / T_scan * cos(2 * pi * N / T_scan * (t - t0) + phi)
        pcmd = pcmd * (pi / 180)
        vcmd = vcmd * (pi / 180)
        return (pcmd, vcmd)
    def dist(obj1, obj2):
        return sqrt((obj1[0]-obj2[0])**2 + (obj1[1] - obj2[1])**2)
    

    t_history    = []
    pact_pan_history, pact_tilt_history = [], []
    pcmd_pan_history, pcmd_tilt_history= [], []
    vact_pan_history, vact_tilt_history = [], []
    vcmd_pan_history, vcmd_tilt_history = [], []
    object_pan_history, object_tilt_history = [], []


    t = 0.0
    object_pan = phold_pan
    object_tilt = phold_tilt - OFFSET
    mode = Mode.POINTING
    historyofobjects = []
    detectedobjects = []
    knownobjects = []
    RMATCH = 0.2
    current_object = 0
    MU = 0.33
    C_MATCH = 0.2
    C_present = 0.6
    C_GONE = -0.1
    panrange = []
    tiltrange = []
    while True:
        # Compute the commands for this time step.
        if shared.lock.acquire():
            if len(shared.detectedobjects) > 0:
                historyofobjects.extend(shared.detectedobjects)
                detectedobjects = shared.detectedobjects.copy()
                panrange = shared.panrange.copy()
                tiltrange = shared.tiltrange.copy()
                shared.detectedobjects = []
            newdata = shared.newdata
            if shared.newdata == True:
                shared.newdata = False
            shared.lock.release()
        
        
        matched_known = []
        for i in range(len(detectedobjects)):
            match_found = False
            for j in range(len(knownobjects)):
                if dist(detectedobjects[i], knownobjects[j]) < RMATCH:
                    known_pan = knownobjects[j][0] + MU * (detectedobjects[i][0] - knownobjects[j][0])
                    known_tilt = knownobjects[j][1] + MU * (detectedobjects[i][1] - knownobjects[j][1])
                    new_conf = min(1, knownobjects[j][2] + C_MATCH)
                    knownobjects[j] = (known_pan, known_tilt, new_conf)
                    match_found = True
                    matched_known.append(j)
                    break
            if not match_found:
                knownobjects.append((detectedobjects[i][0], detectedobjects[i][1], C_MATCH))
        
        #loop through known objects, check if they were supposed to be seen but were not
        for j in range(len(knownobjects)):
            obj_pan, obj_tilt = knownobjects[j][0], knownobjects[j][1]
            if (obj_pan > panrange[0] and obj_pan < panrange[1]) and (obj_tilt > tiltrange[0] and obj_tilt < tiltrange[1]):
                if j not in matched_known:
                    new_conf = max(0, knownobjects[j][2] + C_GONE)
                    knownobjects[j] = (obj_pan, obj_tilt, new_conf)
        
        idx = 0
        while idx < len(knownobjects):
            if knownobjects[idx][2] <= 0:
                knownobjects.pop(idx)
            else:
                idx += 1
        
        #if from_scanning:
        #    if current_object < len(matched_known) and current_object not in matched_known:
        #        new_conf = max(0, knownobjects[current_object][2] + C_GONE)
        #        if new_conf <= 0:
        #            knownobjects.pop(current_object)
        #            current_object %= len(knownobjects)
        #        else:
        #            knownobjects[current_object] = (knownobjects[current_object][0], knownobjects[current_object][1], new_conf)
            
        
        if traj == Traj.HOLD:
            pcmd_pan = phold_pan
            pcmd_tilt = phold_tilt
            vcmd_pan = 0.0
            vcmd_tilt = 0.0
        elif traj == Traj.SPLINE:
            (pcmd_pan, vcmd_pan) = calc_spline(t, t0, tf, p0_pan, v0_pan, pf_pan, vf_pan)
            (pcmd_tilt, vcmd_tilt) = calc_spline(t, t0, tf, p0_tilt, v0_tilt, pf_tilt, vf_tilt)
        elif traj == Traj.SINE:
            (pcmd_pan, vcmd_pan) = calc_lissajous(t, t0, A_pan, N_pan, phi_pan, T_scan)
            (pcmd_tilt, vcmd_tilt) = calc_lissajous(t, t0, A_tilt, N_tilt, phi_tilt, T_scan)
        else:
            raise ValueError(f'Bad trajectory type {traj}')
        
        
        # Send the commands.  This returns immediately.
        command.position = [pcmd_pan, pcmd_tilt + OFFSET]
        command.velocity = [vcmd_pan, vcmd_tilt]
        group.send_command(command)

        # Read the actual data. This blocks (internally waits) 10ms for
        # the data and therefor replaces the "sleep(0.01)".
        feedback = group.get_next_feedback(reuse_fbk=feedback)
        pact_pan, pact_tilt = feedback.position[0], feedback.position[1]
        vact_pan, vact_tilt = feedback.velocity[0], feedback.velocity[1]

        # Store the data for this time step (at the end of the lists).
        t_history.append(t)
        pact_pan_history.append(pact_pan)
        pact_tilt_history.append(pact_tilt - OFFSET)

        pcmd_pan_history.append(pcmd_pan)
        pcmd_tilt_history.append(pcmd_tilt)

        vact_pan_history.append(vact_pan)
        vact_tilt_history.append(vact_tilt)

        vcmd_pan_history.append(vcmd_pan)
        vcmd_tilt_history.append(vcmd_tilt)
        
        object_pan_history.append(object_pan)
        object_tilt_history.append(object_tilt)
        
        if shared.lock.acquire():
            shared.gimbalpan = pact_pan
            shared.gimbaltilt = pact_tilt - OFFSET
            shared.lock.release()
    
        c = getch()
        if c:
            # Report the key
            print("Saw key ’%c’" % c)
    
        if c == "q":
            break
        elif c == "a" or c == "b" or c == "c" or c == "d" or c == "e" or c == "z":
            if c == "a":
                pf_pan = +pi / 6
                pf_tilt = 0.0
            elif c == "b":
                pf_pan = -pi / 3
                pf_tilt = 0.0
            elif c == "c":
                pf_pan = +pi / 3
                pf_tilt = -pi / 4
            elif c == "d":
                pf_pan = 0.0
                pf_tilt = +pi / 6
            elif c == "e":
                pf_pan = -pi / 4
                pf_tilt = -pi / 6
            else:
                pf_pan = 0.0
                pf_tilt = 0.0
            from_scanning = False
            mode = Mode.POINTING
            traj = Traj.SPLINE
            t0 = t
            p0_pan = pcmd_pan
            p0_tilt = pcmd_tilt
            v0_pan, vf_pan = vcmd_pan, 0.0
            v0_tilt, vf_tilt = vcmd_tilt, 0.0
            tf = t0 + max(movetime(p0_pan, pf_pan, v0_pan, vf_pan, VMAX_PAN), movetime(p0_tilt, pf_tilt, v0_tilt, vf_tilt, VMAX_TILT))
        elif c == "t":
            from_scanning = False
            mode = Mode.TRACKING
        elif c == "s":
            mode = Mode.SCANNING
            traj = Traj.SPLINE
            historyofobjects.clear()
            knownobjects.clear()
            
            #spline to starting position
            t0 = t
            p0_pan, pf_pan = pcmd_pan, A_pan * pi / 180
            p0_tilt, pf_tilt = pcmd_tilt, 0.0
            v0_pan, vf_pan = vcmd_pan, 0.0
            v0_tilt, vf_tilt = vcmd_tilt, (A_tilt * 2 * pi * N_tilt / T_scan) * pi / 180
            tf = t0 + max(movetime(p0_pan, pf_pan, v0_pan, vf_pan, VMAX_PAN), movetime(p0_tilt, pf_tilt, v0_tilt, vf_tilt, VMAX_TILT))
        
        if mode == Mode.POINTING:
            if t + DT > tf:
                traj = Traj.HOLD
                phold_pan = pcmd_pan
                phold_tilt = pcmd_tilt
                tf = inf
        elif mode == Mode.TRACKING:
            if from_scanning and len(knownobjects) > 0:
                curr_object = knownobjects[current_object % len(knownobjects)]
                newdata = True
            elif not from_scanning and len(detectedobjects) > 0:
                curr_object = detectedobjects[0]
            else:
                curr_object = [pcmd_pan, pcmd_tilt]
            
            object_pan = curr_object[0]
            object_tilt = curr_object[1]
            if t + DT > tf:
                traj = Traj.HOLD
                phold_pan = pcmd_pan
                phold_tilt = pcmd_tilt
                tf = inf
            elif from_scanning and t + DT > t_point_end:
                if len(knownobjects) > 0:
                    current_object = (current_object + 1) % len(knownobjects)
                    while knownobjects[current_object][2] < C_present:
                        current_object = (current_object + 1) % len(knownobjects)
                    curr_object = knownobjects[current_object]
                    object_pan = curr_object[0]
                    object_tilt = curr_object[1]
                    newdata = True
                    t_point_end = t + 5
            if newdata:
                traj = Traj.SPLINE
                t0 = t
                p0_pan, pf_pan = pcmd_pan, object_pan
                p0_tilt, pf_tilt = pcmd_tilt, object_tilt
                v0_pan, vf_pan = vcmd_pan, 0.0
                v0_tilt, vf_tilt = vcmd_tilt, 0.0
                tf = t0 + max(movetime(p0_pan, pf_pan, v0_pan, vf_pan, VMAX_PAN), movetime(p0_tilt, pf_tilt, v0_tilt, vf_tilt, VMAX_TILT))
        elif mode == Mode.SCANNING:
            if traj == Traj.SPLINE:
                if t + DT > tf:
                    t0 = t
                    tf = t0 + T_scan
                    traj = Traj.SINE
            elif traj == Traj.SINE:
                if t + DT > tf:
                    from_scanning = True
                    t_scan_end = t
                    t_point_end = t
                    current_object = -1
                    mode = Mode.TRACKING
        else:
            raise ValueError(f'Bad operation mode {mode}')
        t += DT

    fig, ((ax_pabs_pan,ax_vabs_pan, ax_object_pan),(ax_pabs_tilt,ax_vabs_tilt, ax_object_tilt)) = plt.subplots(2, 3, sharex=True)

    ax_pabs_pan.plot(t_history, pact_pan_history, color='blue', linestyle='-',  label='Act')
    ax_pabs_pan.plot(t_history, pcmd_pan_history, color='blue', linestyle='--', label='Cmd')

    ax_vabs_pan.plot(t_history, vact_pan_history, color='blue', linestyle='-', label='Act')
    ax_vabs_pan.plot(t_history, vcmd_pan_history, color='blue', linestyle='--', label='Cmd')

    ax_pabs_tilt.plot(t_history, pact_tilt_history, color='green', linestyle='-',  label='Act')
    ax_pabs_tilt.plot(t_history, pcmd_tilt_history, color='green', linestyle='--',  label='Cmd')

    ax_vabs_tilt.plot(t_history, vact_tilt_history, color='green', linestyle='-', label='Act')
    ax_vabs_tilt.plot(t_history, vcmd_tilt_history, color='green', linestyle='--', label='Cmd')
    
    ax_object_pan.plot(t_history, object_pan_history, color='red')
    ax_object_tilt.plot(t_history,object_tilt_history, color='red')
    

    fig.suptitle("Robot position and velocity versus time")
    ax_pabs_pan.set_ylabel('Position for pan (rad)')
    ax_vabs_pan.set_ylabel('Velocity for pan(rad/s)')
    ax_pabs_tilt.set_ylabel('Position for tilt (rad)')
    ax_vabs_tilt.set_ylabel('Velocity for tilt (rad/s)')
    ax_object_pan.set_ylabel("Object pan (rad)")
    ax_object_tilt.set_ylabel("Object tilt (rad)")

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
    
    print("Known objects:", ' '.join([str(x) for x in knownobjects]))
    fig, ax = plt.subplots(1, 1)
    ax.set_xlim(-1.7, 1.7)
    ax.set_ylim(-1.0, 1.0)
    for (x, y) in historyofobjects:
        ax.plot(x, y, marker='o')
    ax.set_xlabel("Pan angle (radians)")
    ax.set_ylabel("Tilt angle (radians)")
    ax.set_title("Objects detected")
    plt.show()
    

if __name__ == '__main__':
    controller(None)
