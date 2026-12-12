"""goals5simple.py

   Read the camera image and do some simple image manipulation.

"""

# Import OpenCV
import cv2
import numpy as np


# Set up video capture device (camera).  Note 0 is the camera number -
# it is the first camera plugged in.  If things don't work, can you
# try 1 or 2?  Or remove any cameras, wait 10 seconds, plug back in.
camera = cv2.VideoCapture(0, cv2.CAP_V4L2)
if not camera.isOpened():
    raise Exception("Could not open video device: Maybe change the cam number?")

# Change the frame size and rate.  Note only some combinations of
# width x height and rate are allowed.  In particular, 1920x1080 only
# reads at 5 FPS.  To get 30FPS we downsize to 640x480.
camera.set(cv2.CAP_PROP_FRAME_WIDTH,  640)
camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
camera.set(cv2.CAP_PROP_FPS,           30)
YELLOW = [0, 255, 255]
RED = [0, 0, 255]
BLUE = [255, 0, 0]
GREEN = [0, 255, 0]


image = np.zeros((480, 640, 3), dtype=np.uint8)
CENTER = (640//2, 480//2)

while True:
    #top edge
    for i in range(640):
        B = int((0 - 255) / 640 * i + 255) #blue
        G = int((255 - 0) / 640 * i + 0) #green
        R = 0 #red
        cv2.line(image, (i, 0), CENTER, (B, G, R), 1)
    
    #right edge
    for i in range(480):
        B = 0
        G = 255
        R = int((255 - 0)/480 * i + 0)
        cv2.line(image, (639, i), CENTER, (B, G, R), 1)
    
    #bottom edge
    for i in range(640):
        B = 0
        G = int((255) / 640 * i + 0) #green
        R = 255 #red
        cv2.line(image, (i, 479), CENTER, (B, G, R), 1)
        
    #left edge
    for i in range(480):
        B = int(255 / 480 * i + 0)
        G = 0
        R = int(-255 / 480 * i + 255)
        cv2.line(image, (0, 480 - i), CENTER, (B, G, R), 1)
        
    cv2.imshow("Color-square", image)
    if (cv2.waitKey(1) & 0xFF) == ord('q'):
        exit(0)


# Close everything up.
camera.release()
cv2.destroyAllWindows()
