"""goals6simple.py

   Read the camera image in preparation for some image manipulation
   and object detection.

"""

# Import OpenCV
import cv2
from math import pi



# Set up video capture device (camera).  Note 0 is the camera number -
# it is the first camera plugged in.  If things don't work, can you
# try 1 or 2?  Or remove any cameras, wait 10 seconds, plug back in.


def detector(shared):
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
    hmin = 81
    hmax = 121

    smin = 115
    smax = 185

    vmin = 41
    vmax = 217


    # Keep scanning, until 'q' hit IN IMAGE WINDOW.
    count = 0
    (b, g, r) = (255, 255, 0)
    (b1, g1, r1) = (0, 0, 255)
    (b2, g2, r2) = (0, 255, 255)
    linewidth = 2
    MINIMUM_AREA = 800
    
    #SCALE_PAN = -0.00173333
    SCALE_PAN = -0.00153333
    SCALE_TILT = 0.0016186
    
    while True:
        # Grab an image from the camera.  Often called a frame (part of sequence).
        if shared.lock.acquire():
            camerapan = shared.gimbalpan
            cameratilt = shared.gimbaltilt
            shared.lock.release()
        
        ret, image = camera.read()
        count += 1

        # Grab and report the image shape.
        (H, W, D) = image.shape

        # Convert the BGR image to RGB or HSV.
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        binary = cv2.inRange(hsv, (hmin, smin, vmin), (hmax, smax, vmax))
    
        iter = 1
        binary = cv2.erode( binary, None, iterations=iter)
        binary = cv2.dilate(binary, None, iterations=iter)
    
        (contours, hierarchy) = cv2.findContours(binary, cv2.RETR_EXTERNAL,
                                cv2.CHAIN_APPROX_SIMPLE)
        contours = sorted(contours, key=cv2.contourArea, reverse=True)
        valid_contour = []
        detectedobjects = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if area > MINIMUM_AREA:
                valid_contour.append(contour)
                ((xr, yr), radius) = cv2.minEnclosingCircle(contour)
                delta_theta_pan = SCALE_PAN * (xr - W//2)
                delta_theta_tilt = SCALE_TILT * (yr - H//2)
                curr_object_pan = (camerapan + delta_theta_pan)
                curr_object_tilt = (cameratilt + delta_theta_tilt)
                detectedobjects.append((curr_object_pan, curr_object_tilt))
        
        full_pan = abs(SCALE_PAN) * W
        full_tilt = abs(SCALE_TILT) * H
        panrange = [camerapan - full_pan / 2, camerapan + full_pan / 2]
        tiltrange = [cameratilt - full_tilt / 2, cameratilt + full_tilt / 2]
        if shared.lock.acquire():
            shared.detectedobjects = detectedobjects.copy()
            shared.panrange = panrange.copy()
            shared.tiltrange = tiltrange.copy()
            shared.lock.release()
        
        if len(valid_contour) > 0:
            #circle bounding area
            ((xr, yr), radius) = cv2.minEnclosingCircle(valid_contour[0])
            
            cv2.circle(image, (int(xr), int(yr)), 4, (b1, g1, r1), -1)
            cv2.circle(image, (int(xr), int(yr)), int(radius), (b1, g1, r1), linewidth)
            
            delta_theta_pan = SCALE_PAN * (xr - W//2)
            delta_theta_tilt = SCALE_TILT * (yr - H//2)
            curr_object_pan = (camerapan + delta_theta_pan)
            curr_object_tilt = (cameratilt + delta_theta_tilt)
            
            if shared.lock.acquire():
                shared.objectpan = curr_object_pan
                shared.objecttilt = curr_object_tilt
                shared.newdata = True
                shared.lock.release()

        cv2.drawContours(image, valid_contour, -1, (b2,g2,r2), linewidth)

        # Show the processed image with the given title.  Note this won't
        # actually appear (draw on screen) until the waitKey(1) below.
        cv2.imshow('Processed Image', image)
        cv2.imshow('Binary Image', binary)

        # Check for a key press IN THE IMAGE WINDOW: waitKey(0) blocks
        # indefinitely, waitkey(1) blocks for at most 1ms.  If 'q' break.
        # This also flushes the windows and causes it to actually appear.
        if (cv2.waitKey(1) & 0xFF) == ord('q'):
            break
        
        if shared.lock.acquire():
            stop = shared.stop
            shared.lock.release()
            if stop:
                break

    # Close everything up.
    camera.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    detector(None)
