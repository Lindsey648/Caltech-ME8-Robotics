"""goals6simple.py

   Read the camera image in preparation for some image manipulation
   and object detection.

"""

# Import OpenCV
import cv2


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


##### SPECIFIC CAMERA SETTINGS - UNCOMMENT/SET AS YOU LIKE/NEED #####
WB = 4500 #white balance
BRIGHT = 128
CONTRAST = 32
SATURATION = 32
SHARPNESS = 22


# Change the camera settings, likely turning off the auto-features.
camera.set(cv2.CAP_PROP_AUTOFOCUS, 1)            # Enable autofocus
#camera.set(cv2.CAP_PROP_AUTOFOCUS, 0)            # Disable autofocus
#camera.set(cv2.CAP_PROP_FOCUS, focus)            # 0 - 255

camera.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3)        # Auto mode
#camera.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)        # Manual mode
#camera.set(cv2.CAP_PROP_EXPOSURE, EXPOSURE)      # 3 - 2047
#camera.set(cv2.CAP_PROP_GAIN,     gain)          # 0 - 255

camera.set(cv2.CAP_PROP_AUTO_WB, 1.0)            # Disable auto white balance
camera.set(cv2.CAP_PROP_WB_TEMPERATURE, WB)      # 2000 - 6500

camera.set(cv2.CAP_PROP_BRIGHTNESS, BRIGHT)  # 0 - 255
camera.set(cv2.CAP_PROP_CONTRAST,   CONTRAST)    # 0 - 255
camera.set(cv2.CAP_PROP_SATURATION, SATURATION)  # 0 - 255
camera.set(cv2.CAP_PROP_SHARPNESS,  SHARPNESS)   # 0 - 255



# If you want to change camera settings "on the fly", you can create
# sliders to control these settings.  Just enable:
if False:
    from cameracontrol import CameraControl
    CameraControl(camera)


# If you want to adjust HSV limits "on the fly", you can create
# sliders to change the values stored in a NumPy array as
#   limits = [[Hmin,Hmax], [Smin,Smax], [Vmin,Vmax]]
# Just enable:
if False:
    from hsvthresholds import HSVThresholds
    limits = HSVThresholds()
    # Or initialize non-default limits
    # limits = HSVThresholds([[Hmin,Hmax],[Smin,Smax],[Vmin,Vmax]])


# Keep scanning, until 'q' hit IN IMAGE WINDOW.
count = 0
while True:
    # Grab an image from the camera.  Often called a frame (part of sequence).
    ret, image = camera.read()
    count += 1

    # Grab and report the image shape.
    (H, W, D) = image.shape
    print(f"Frame #{count:3} is {W}x{H} pixels x{D} color channels.")

    # Convert the BGR image to RGB or HSV.
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)      # For other objects
    # hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)      # For red objects
    
    center_x = W//2
    center_y = H//2
    # Print color of center pixel
    print(f"BGR color at the center: {tuple(image[center_y, center_x, :])}")
    print(f"HSV color at the center: {tuple(hsv[center_y, center_x, :])}")
    # Cross hair on center pixel
    #horizontal line
    cv2.line(image, (center_x - 10, center_y), (center_x + 10, center_y), (0, 0, 255), 4)
    #vertical line
    cv2.line(image, (center_x, center_y - 10), (center_x, center_y + 10), (0, 0, 255), 4)


    
    # Show the processed image with the given title.  Note this won't
    # actually appear (draw on screen) until the waitKey(1) below.
    cv2.imshow('Processed Image', image)
    #cv2.imshow('Binary Image', binary)

    # Check for a key press IN THE IMAGE WINDOW: waitKey(0) blocks
    # indefinitely, waitkey(1) blocks for at most 1ms.  If 'q' break.
    # This also flushes the windows and causes it to actually appear.
    if (cv2.waitKey(1) & 0xFF) == ord('q'):
        break

# Close everything up.
camera.release()
cv2.destroyAllWindows()
