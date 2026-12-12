"""camerasetup.py

   Set/Read the camera parameters via sliders.

"""

# Import OpenCV
import cv2
import numpy as np


#
#   Define the Interface
#
PROP_AUTOFOCUS  = cv2.CAP_PROP_AUTOFOCUS
PROP_FOCUS      = cv2.CAP_PROP_FOCUS
PROP_AUTOEXP    = cv2.CAP_PROP_AUTO_EXPOSURE
PROP_EXPOSURE   = cv2.CAP_PROP_EXPOSURE
PROP_GAIN       = cv2.CAP_PROP_GAIN
PROP_AUTOWB     = cv2.CAP_PROP_AUTO_WB
PROP_WB         = cv2.CAP_PROP_WB_TEMPERATURE
PROP_BRIGHTNESS = cv2.CAP_PROP_BRIGHTNESS
PROP_CONTRAST   = cv2.CAP_PROP_CONTRAST
PROP_SATURATION = cv2.CAP_PROP_SATURATION
PROP_SHARPNESS  = cv2.CAP_PROP_SHARPNESS

TEXT_AUTOFOCUS  = "Autofocus OFF (0) or ON (1)                  "
TEXT_FOCUS      = "    Focus                                            "
TEXT_AUTOEXP    = "Autoexposure OFF (1) or ON (3)            "
TEXT_EXPOSURE   = "    Exposure                                  "
TEXT_GAIN       = "    Gain                                               "
TEXT_AUTOWB     = "Autowhitebalance  OFF (0) or ON (1):  "
TEXT_WB         = "    Whitebalance                          "
TEXT_BRIGHTNESS = "Brightness                                        "
TEXT_CONTRAST   = "Contrast                                           "
TEXT_SATURATION = "Saturation                                        "
TEXT_SHARPNESS  = "Sharpness                                        "


#
#   Slider (TrackBar) Objects
#
class ValueBar():
    def __init__(self, cam, win, name, prop, low, high, step=1):
        # Store the parameters.
        self.cam  = cam
        self.win  = win
        self.name = name
        self.prop = prop
        self.low  = int(low)
        self.high = int(high)
        self.step = int(step)

        # Clear the trigger.
        self.triggers = []

        # Create the trackbar (initialized at the current value).
        cv2.createTrackbar(name, win, self.get(), high, self.set)

    def addtrigger(self, value, callback):
        # Enable an automatic callback on a particular value.
        self.triggers.append((value, callback))

    def reset(self):
        # Reset (update) the trackbar.
        cv2.setTrackbarPos(self.name, self.win, self.get())

    def get(self):
        # Read the camera property
        self.value = int(self.cam.get(self.prop))
        if cameraverbose:
            print("Reading %s as %d" % (self.name, self.value))
        return self.value

    def set(self, value):
        if value != self.value:
            # Enforce the min/max values and step size:
            value = max(self.low, min(self.high, value))
            value = self.low + self.step * int((value - self.low)/self.step)

            # Update the camera property
            if cameraverbose:
                print("Setting %s to %d" % (self.name, value))
            self.cam.set(self.prop, value)

            # Reset the trackbar (in case the camera changes the values).
            self.reset()

            # Also call the trigger callback if set.
            for (trigval, trigcb) in self.triggers:
                if value == trigval:
                    trigcb()


class OnOffBar():
    def __init__(self, cam, win, name, prop, off, on):
        # Create the bar.
        self.bar = ValueBar(cam, win, name, prop,
                               min(off, on), max(off, on), abs(on-off))

    def addtrigger(self, value, callback):
        self.bar.addtrigger(value, callback)

    def reset(self):
        self.bar.reset()


#
#   Camera Setup/Control Window
#
def CameraControl(cam, camname=None, verbose=False):
    # Save the verbosity.
    global cameraverbose
    cameraverbose = verbose

    # Choose the controls window name.
    if camname:
        name = camname + " Camera Controls"
    else:
        name = "Camera Controls"

    # Create a controls window for the bars.
    cv2.namedWindow(name, cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)

    # Set the header
    header = np.full((50, 800, 3), (235, 236, 237), np.uint8)
    cv2.putText(header, "Toggle AUTO to OFF to see the auto-tuned value",
                (25, 15), cv2.FONT_HERSHEY_COMPLEX_SMALL, 1.0, (0, 0, 0), 1)
    cv2.putText(header, "Click any name to enter, or slide the slider",
                (25, 45), cv2.FONT_HERSHEY_COMPLEX_SMALL, 1.0, (0, 0, 0), 1)

    # Show.
    cv2.imshow(name, header)

    # Add the bars.
    bar = OnOffBar(cam, name, TEXT_AUTOFOCUS,  PROP_AUTOFOCUS,  0,    1)
    val = ValueBar(cam, name, TEXT_FOCUS,      PROP_FOCUS,      0,  255, 1)
    bar.addtrigger(0, val.reset)

    bar = OnOffBar(cam, name, TEXT_AUTOEXP,    PROP_AUTOEXP,    1,    3)
    v1  = ValueBar(cam, name, TEXT_EXPOSURE,   PROP_EXPOSURE,   3, 2047, 1)
    v2  = ValueBar(cam, name, TEXT_GAIN,       PROP_GAIN,       0,  255, 1)
    bar.addtrigger(1, v1.reset)
    bar.addtrigger(1, v2.reset)

    bar = OnOffBar(cam, name, TEXT_AUTOWB,     PROP_AUTOWB,     0,    1)
    val = ValueBar(cam, name, TEXT_WB,         PROP_WB,      2000, 6500, 1)
    bar.addtrigger(0, val.reset)

    val = ValueBar(cam, name, TEXT_BRIGHTNESS, PROP_BRIGHTNESS, 0,  255, 1)
    val = ValueBar(cam, name, TEXT_CONTRAST,   PROP_CONTRAST,   0,  255, 1)
    val = ValueBar(cam, name, TEXT_SATURATION, PROP_SATURATION, 0,  255, 1)

    val = ValueBar(cam, name, TEXT_SHARPNESS,  PROP_SHARPNESS,  0,  255, 1)


#
#   Main Routine
#
#   This simply opens a camera and shows the video.
#
def main():
    # Set up video capture device (camera).  Note 0 is the camera number.
    camera = cv2.VideoCapture(0, cv2.CAP_V4L2)
    if not camera.isOpened():
        raise Exception("Could not open camera: Maybe change the cam number?")

    # Select the frame size and rate.
    camera.set(cv2.CAP_PROP_FRAME_WIDTH,  640)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    camera.set(cv2.CAP_PROP_FPS,           30)

    # Set up the controls panel for the camera.
    CameraControl(camera, None, True)
    # CameraControl(camera)

    # Keep scanning, until 'q' hit IN IMAGE WINDOW.
    while True:
        # Grab an image from the camera.
        ret, image = camera.read()

        # Show the image with the given title.  Note this won't actually
        # appear (draw on screen) until the waitKey(1) below.
        cv2.imshow('Camera Image', image)

        # Check for a key press IN THE IMAGE WINDOW: waitKey(0) blocks
        # indefinitely, waitkey(1) blocks for at most 1ms.  If 'q' break.
        # This also flushes the windows and causes it to actually appear.
        if (cv2.waitKey(1) & 0xFF) == ord('q'):
            break

    # Close everything up.
    camera.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
