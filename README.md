# Caltech ME 8 — Autonomous Pan–Tilt Robotic Vision System

**California Institute of Technology (Caltech) · ME 8: Introduction to Robotics · Fall 2026**

A two-axis robotic camera gimbal integrating real-time motor control, classical computer vision, smooth trajectory generation, visual target tracking, workspace scanning, and confidence-based object localization. The project progresses from individual actuator experiments to a multithreaded perception-and-control system.

The final implementation is located in [`goals9/`](goals9/). Earlier milestones and experimental plots are retained to document the development process.

## 1. System overview

The robot uses two HEBI actuators to orient a camera in pan and tilt. Camera images are processed to identify color-selected objects, estimate their angular locations, and generate motion commands that point the camera toward a target. A Lissajous scan extends perception beyond the instantaneous camera field of view. The final controller also maintains a memory of candidate objects across observations.

The system combines:

- Position and velocity commands to networked HEBI actuators, with motor feedback.
- Cubic polynomial trajectories with specified endpoint positions and velocities.
- HSV color segmentation, morphological filtering, and contour-based localization.
- Calibrated image-coordinate to pan–tilt angle conversion.
- Concurrent perception and control through a lock-protected shared data object.
- Pointing, tracking, and scanning operating modes.
- Confidence-based association and updating of angular object estimates.
- Diagnostic visualization of commanded and measured motion.

## 2. System architecture

```mermaid
flowchart TD
    A[Camera] --> B[Detector thread]
    B --> C[HSV segmentation and contours]
    C --> D[Pixel-to-angle conversion]
    D --> E[Shared data with thread lock]
    E --> F[Controller main thread]
    F --> G[Object memory and mode logic]
    G --> H[Trajectory generator]
    H --> I[HEBI position and velocity commands]
    I --> J[Pan and tilt actuators]
    J --> K[Motor feedback]
    K --> F
    K --> E
    E --> D
```

| Component | Implementation | Responsibility |
| --- | --- | --- |
| System entry point | [`system.py`](goals9/system.py) | Creates shared state, starts the detector thread, runs the controller and coordinates shutdown. |
| Motion controller | [`controller.py`](goals9/controller.py) | Motor communication, trajectory generation, operating modes, object memory and plotting. |
| Vision detector | [`detector.py`](goals9/detector.py) | Camera acquisition, color segmentation, contours and angular localization. |
| Keyboard interface | [`keycheck.py`](goals9/keycheck.py) | Nonblocking terminal keyboard input. |

The controller uses a nominal 10 ms time step (100 Hz), while the camera is configured for 640 × 480 images at 30 FPS. These are configured rates, not independently measured throughput. The two threads exchange gimbal pose, object detections, field-of-view bounds and status flags through `Shared` using a `threading.Lock`.

## 3. Hardware and software

| Item | Configuration in the final source |
| --- | --- |
| Actuation | Two HEBI modules in a pan–tilt arrangement |
| Motor communication | HEBI Python API, group family `robotlab` |
| Vision | Camera device 0 through OpenCV's Linux V4L2 backend |
| Image acquisition | 640 × 480 pixels, requested 30 FPS |
| Control | Nominal 100 Hz position/velocity command and feedback loop |
| Language | Python 3 |
| Libraries | `hebi`, `opencv-python`, `numpy`, `matplotlib` |
| Interface | Terminal keyboard commands and OpenCV/Matplotlib windows |

The exact actuator model, camera model and computer specifications are not recorded in the supplied source archive. Device names and the mechanical zero offset are specific to the original lab setup.

## 4. Motion control and trajectory generation

### Cubic spline interpolation

For each axis, the controller constructs a cubic trajectory with endpoint position and velocity constraints. Let $\tau=t-t_0$, $T=t_f-t_0$ and $\Delta p=p_f-p_0$.

$$p(t)=a+b\tau+c\tau^2+d\tau^3$$

$$v(t)=b+2c\tau+3d\tau^2$$

The coefficients used in the implementation are:

$$a=p_0,\qquad b=v_0$$

$$c=\frac{3\Delta p}{T^2}-\frac{2v_0+v_f}{T}$$

$$d=-\frac{2\Delta p}{T^3}+\frac{v_0+v_f}{T^2}$$

This allows the controller to start a new trajectory from the current commanded position and velocity, rather than introducing an abrupt position step.

### Move-time estimation

The implementation estimates a move duration from displacement and endpoint velocities:

$$T_{move}=\max\left(0.5,\frac{|v_0|}{a_{max}}+\frac{3|p_f-p_0|}{2v_{max}}+\frac{|v_f|}{a_{max}}\right)$$

The acceleration parameter is set numerically to $v_{max}/1.0$ in the code. Pan and tilt share the larger of their independently estimated move times, synchronizing the two axes. The nominal velocity parameters are 3.0 rad/s (pan) and 2.5 rad/s (tilt). These are trajectory design parameters, not enforced hardware safety limits or a proof of bounded peak velocity.

The tilt command includes a mechanical offset of $-3\pi/8$ rad; feedback is corrected using the same offset. The controller supports three trajectory types: `HOLD`, `SPLINE`, and `SINE`.

## 5. Computer vision and angular localization

The final detector uses classical image processing rather than a trained neural-network detector:

1. Acquire a BGR image from the camera.
2. Convert the image to HSV color space.
3. Apply HSV thresholding to produce a binary mask.
4. Erode and dilate the mask once to suppress small regions.
5. Extract external contours and sort them by area.
6. Reject contours with an area of 800 pixels² or less.
7. Fit minimum enclosing circles and estimate each object's angular location.
8. Publish detections and camera field-of-view bounds to the shared state.

| HSV component | Minimum | Maximum |
| --- | ---: | ---: |
| Hue | 81 | 121 |
| Saturation | 115 | 185 |
| Value | 41 | 217 |

For a contour center $(x_r,y_r)$ and image dimensions $W,H$, the implementation approximates angular position using the measured gimbal pose:

$$\theta_{pan,obj}=\theta_{pan,cam}+s_{pan}(x_r-\lfloor W/2\rfloor)$$

$$\theta_{tilt,obj}=\theta_{tilt,cam}+s_{tilt}(y_r-\lfloor H/2\rfloor)$$

The calibrated scale factors in Goal 9 are $s_{pan}=-0.00153333$ rad/pixel and $s_{tilt}=0.0016186$ rad/pixel. At the requested image resolution, the implied linearized field of view is approximately 56.2° horizontally and 44.5° vertically.

This is an angular localization model, not a full camera intrinsic/extrinsic calibration or 3D position reconstruction. The largest valid contour supplies the primary target; all valid contours are included in the multi-object detection list.

## 6. Operating modes

| Mode | Behavior |
| --- | --- |
| `POINTING` | Generate a spline to a preset pan–tilt position, then hold. |
| `TRACKING` | Replan toward a detected object's estimated angular location; after scanning, use stored object estimates. |
| `SCANNING` | Move to a scan start pose using a spline, execute a Lissajous trajectory, then transition to tracking. |

### Lissajous scanning

The scanner generates coupled sinusoidal trajectories:

$$p_i(t)=A_i\sin\left(\frac{2\pi N_i}{T_{scan}}(t-t_0)+\phi_i\right)$$

$$v_i(t)=A_i\frac{2\pi N_i}{T_{scan}}\cos\left(\frac{2\pi N_i}{T_{scan}}(t-t_0)+\phi_i\right)$$

The code converts amplitudes expressed in degrees to radians before sending commands.

| Parameter | Pan | Tilt |
| --- | ---: | ---: |
| Amplitude | 72° | 36° |
| Oscillations per scan | 3 | 5 |
| Phase | π/2 | 0 |
| Scan duration | 20 s | 20 s |

The different axis frequencies produce a Lissajous pattern that sweeps the angular workspace. A spline first moves the gimbal to the initial scan pose and sets the intended initial scan velocity. The scan is designed to collect observations across a wider region than a stationary camera can see; complete workspace coverage is not guaranteed.

![Lissajous scan diagnostic](goals8/Lissajous_Scanning.png)

*Archived Goal 8 scanning diagnostic.*

## 7. Information accumulation and object memory (Goal 9)

Goal 9 extends the scanning and tracking system with a persistent list of candidate objects. Each entry stores `(pan, tilt, confidence)`.

### Data association

New detections are associated with the first stored object within an angular Euclidean distance of 0.2 rad:

$$d=\sqrt{(p_d-p_k)^2+(t_d-t_k)^2}$$

Matched locations are updated with an exponential smoothing coefficient of 0.33:

$$\boldsymbol\theta_k\leftarrow\boldsymbol\theta_k+0.33(\boldsymbol\theta_d-\boldsymbol\theta_k)$$

Unmatched detections create new candidates.

### Confidence management

| Parameter | Value | Intended function |
| --- | ---: | --- |
| `RMATCH` | 0.2 rad | Association radius |
| `MU` | 0.33 | Position update coefficient |
| `C_MATCH` | +0.2 | Confidence increase / initial confidence |
| `C_present` | 0.6 | Threshold used in target selection |
| `C_GONE` | −0.1 | Confidence reduction for an expected but unmatched observation |

Confidence is capped at 1 and entries with confidence at or below zero are removed. Negative evidence is intended to be applied only when the stored angular position lies inside the camera's estimated field of view.

After scanning, the controller is intended to revisit stored targets, with a five-second pointing interval in the target-switching logic. This behavior remains experimental (see limitations below). The resulting memory represents angular directions of candidate objects, not a metric 3D map.

## 8. Development milestones

| Directory | Development focus |
| --- | --- |
| [`goals2/`](goals2/) | Discrete and continuous HEBI motor command experiments. |
| [`goals3/`](goals3/) | Single-axis trajectory interpolation, chained spline segments and position/velocity plots. |
| [`goals4/`](goals4/) | Keyboard-driven motion, two-axis control, synchronized trajectories and calibration offsets. |
| [`goals5/`](goals5/) | OpenCV image processing and face/eye detection experiments using Haar cascades. |
| [`goals6/`](goals6/) | Live camera configuration, HSV threshold tuning, contour extraction and object center estimation. |
| [`goals7/`](goals7/) | Concurrent motor control and vision-based tracking; move-time experiments. |
| [`goals8/`](goals8/) | Lissajous trajectory generation, scanning and collection of object angle observations. |
| [`goals9/`](goals9/) | Final integration of scanning, tracking and confidence-based object memory. |

## 9. Experimental diagnostics

The repository includes plots from actuator motion and tracking experiments. The final controller records commanded and measured positions and velocities for both axes, estimated object angles, and historical detections. It displays six time-series plots and an angular scatter plot on controller exit.

| Experiment | Archived artifact |
| --- | --- |
| Single-axis trajectory development | [Goal 3, Step 8](goals3/Step_8_graph.png) |
| Pan–tilt motion development | [Goal 4, Step 7](goals4/Step_7_graph.png) |
| Tracking with 0.1 s move time | [Goal 7, 0.1 s](goals7/0.1%20Second%20Move%20Time.png) |
| Tracking with 1.0 s move time | [Goal 7, 1.0 s](goals7/1.0%20Second%20Move%20Time.png) |
| Object angle estimates | [Goal 7, Object Pan and Tilt](goals7/Object%20Pan%20and%20Tilt.png) |
| Lissajous trajectory testing | [Goal 8 testing](goals8/Lissjous_Testing.png) |
| Object observations | [Goal 8 detected objects](goals8/Objects%20Detected.png) |
| Final scanning issue | [Goal 9 diagnostic](goals9/scanning_issue.png) |

![Tracking angle diagnostic](goals7/Object%20Pan%20and%20Tilt.png)

![Detected object angles](goals8/Objects%20Detected.png)

These figures document the development experiments. No aggregate tracking RMSE, detection accuracy, measured loop-rate benchmark, or validated end-to-end success rate is provided in the archive.

## 10. Installation and usage

The original code targets a Linux lab environment with physical HEBI actuators, a camera, a graphical desktop and an interactive terminal. It is not a standalone simulator and will not run as-is on macOS because the detector explicitly selects V4L2.

Clone the repository (authorized users only):

```bash
git clone https://github.com/Lindsey648/Caltech-ME8-Robotics.git
cd Caltech-ME8-Robotics
```

Create a Python environment on the robot computer and install the required packages, subject to the lab's HEBI SDK and Python compatibility requirements:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install hebi-py numpy matplotlib opencv-python
```

The repository does not contain a pinned dependency file. The installation commands are a suggested setup, not a reproduced environment.

Before operating the system:

- Confirm network discovery of both HEBI modules and configure the family/module names in `goals9/controller.py` to match the authorized lab hardware.
- Check the camera index and supported capture settings in `goals9/detector.py`.
- Verify the mechanical zero offset, safe joint travel, commanded speed and emergency-stop procedure. The source does not implement explicit joint-limit enforcement or a hardware emergency stop.
- Recalibrate angular pixel scales and HSV thresholds for the actual camera, object and lighting conditions.
- Test the trajectory and detector logic in a safe setup before enabling physical motion.

Start the integrated program from an interactive terminal:

```bash
cd goals9
python3 system.py
```

Use `system.py`, not the standalone entry points of `controller.py` or `detector.py`, because both components require the shared state object.

### Keyboard controls

| Key | Action / target (pan, tilt) |
| --- | --- |
| `a` | Point to (+30°, 0°) |
| `b` | Point to (−60°, 0°) |
| `c` | Point to (+60°, −45°) |
| `d` | Point to (0°, +30°) |
| `e` | Point to (−45°, −30°) |
| `z` | Return to (0°, 0°) |
| `t` | Enter live tracking mode |
| `s` | Clear stored objects and initiate scanning |
| `q` | Exit the controller from the terminal; the system then requests detector shutdown |

Pressing `q` in the OpenCV image window exits the detector only. Controller exit opens diagnostic plots; close the plots to allow the main shutdown sequence to complete. Use the lab's independent safe-stop procedure if hardware motion becomes unsafe.

## 11. Repository layout

```text
Caltech-ME8-Robotics/
├── goals2/                 # Motor command experiments
├── goals3/                 # Single-axis trajectories
├── goals4/                 # Two-axis control and plots
├── goals5/goals5code/      # Image processing and Haar cascades
├── goals6/goals6code/      # Live camera and HSV detection
├── goals7/                 # Integrated tracking experiments
├── goals8/                 # Scanning and object observations
├── goals9/                 # Final implementation
│   ├── system.py
│   ├── controller.py
│   ├── detector.py
│   ├── keycheck.py
│   └── scanning_issue.png
├── .gitignore
└── README.md
```

## 12. Known limitations and future work

Goal 9 is a final course-development snapshot, not production-ready robotics software. Source inspection identifies several areas for improvement:

- **Fresh observations:** The controller can reuse stale detections and field-of-view bounds when no new nonempty detection list arrives. Confidence updates should run once per fresh camera frame, including empty frames, rather than repeatedly at the motor-loop rate.
- **Object association:** The first-within-radius matching rule is order dependent; one-to-one association or nearest-neighbor matching would improve consistency. Newly inserted candidates are not marked as matched in the current update, so they may immediately receive a confidence penalty.
- **Target cycling:** The post-scan logic initializes the target index to −1 and can continually replan toward a stored target. Target switching and the five-second dwell interval need validation; the confidence-search loop can fail to terminate when no stored candidate meets the presence threshold.
- **Timing:** Camera pose is sampled before frame acquisition; timestamped pose interpolation and measured elapsed time would improve synchronization.
- **Camera robustness:** The detector does not check the frame-read return flag before accessing the image. HSV thresholds are sensitive to illumination and camera settings.
- **Motion safety:** Add explicit joint, velocity and acceleration limits, watchdog behavior, hardware-safe shutdown and tests of all mode transitions.
- **Evaluation:** Add reproducible quantitative metrics for tracking error, scan coverage, false positives, object recall and target-switching behavior.

The four final Python files pass static Python syntax parsing; physical execution and experimental performance have not been independently verified for this README.

## 13. Contributors and acknowledgments

Developed as a collaborative Caltech ME 8 project by **Lindsey L. Niu** ([@Lindsey648](https://github.com/Lindsey648)) and **Amy** ([@amy6390](https://github.com/amy6390)). Individual task ownership is not specified here because the source snapshot does not establish each partner's exact contributions.

Course instruction: Professor Günter Niemeyer. The repository includes course-provided starter code and supporting materials alongside project development work. This personal archive does not imply sole authorship of the shared implementation.

No repository-wide license is specified in the supplied archive. Permission from the relevant authors and course staff should be obtained before public redistribution of shared code or course materials.
