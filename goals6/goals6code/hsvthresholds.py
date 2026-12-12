"""hsvthresholds.py

   Sliders to set/tune the HSV lower/upper bounds.

"""

# Import OpenCV
import cv2
import numpy as np


#
#   Lower/Upper Slider (TrackBar) Object
#
class LowerUpperBars():
    def __init__(self, win, name, thresholds, limit):
        # Store the parameters.
        self.win        = win
        self.names      = ["Lower "+name, "Upper "+name]
        self.thresholds = thresholds

        # Create the trackbars.
        cv2.createTrackbar(self.names[0], win, thresholds[0], limit, self.cb0)
        cv2.createTrackbar(self.names[1], win, thresholds[1], limit, self.cb1)

    # Callbacks: Update the thresholds and tracker position.
    # Make sure the value does not pass the other limit.
    def cb0(self, val):
        self.thresholds[0] = min(val, self.thresholds[1])
        cv2.setTrackbarPos(self.names[0], self.win, self.thresholds[0])

    def cb1(self, val):
        self.thresholds[1] = max(val, self.thresholds[0])
        cv2.setTrackbarPos(self.names[1], self.win, self.thresholds[1])


#
#   HSV Treshold Window
#
def HSVThresholds(hsvthresholds=[[0, 179], [0, 255], [0, 255]], sliders=True):
    # Choose the window  name.
    name = "HSV Thresholds"

    # Create the NumPy 3x2 array
    hsvthresholds = np.array(hsvthresholds)

    # Create the slider window, if requested
    if sliders:
        # Create the window.
        cv2.namedWindow(name, cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)

        # Set the header.
        header = np.full((25, 500, 3), (235, 236, 237), np.uint8)
        cv2.putText(header, "Click name to enter, or slide slider",
                    (25, 15), cv2.FONT_HERSHEY_COMPLEX_SMALL, 1.0, (0, 0, 0), 1)

        # Show.
        cv2.imshow(name, header)

        # Add the bars.
        LowerUpperBars(name, 'Hue', hsvthresholds[0], 179)
        LowerUpperBars(name, 'Sat', hsvthresholds[1], 255)
        LowerUpperBars(name, 'Val', hsvthresholds[2], 255)

    # Return the NumPy array.
    return hsvthresholds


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

    # Create the HSV thresholds/limits: [[Hmin,Hmax], [Smin,Smax], [Vmin,Vmax]]
    limits = HSVThresholds()
    # of specific initial values:
    # limits = HSVThresholds([[Hmin,Hmax],[Smin,Smax],[Vmin,Vmax]])
    # Or fixed thresholds:
    # limits = HSVThresholds([[Hmin,Hmax],[Smin,Smax],[Vmin,Vmax]], sliders=False)

    # Keep scanning, until 'q' hit IN IMAGE WINDOW.
    while True:
        # Grab an image from the camera.
        ret, image = camera.read()

        # Convert to HSV color space (use the regular space for testing).
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        # Threshold between [Hmin, Smin, Vmin] and [Hmax, Smax, Vmax]
        binary = cv2.inRange(hsv, limits[:,0], limits[:,1])

        # Show the image raw and thresholded images.  Note this won't
        # actually appear (draw on screen) until the waitKey(1) below.
        cv2.imshow('Camera Image', image)
        cv2.imshow('Binary Image', binary)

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
