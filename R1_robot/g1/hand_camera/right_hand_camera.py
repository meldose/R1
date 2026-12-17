import cv2
import os

device = "/dev/v4l/by-id/usb-Abham_Abham_Image_HHW002-video-index0"

print("===== RIGHT-HAND CAMERA TEST =====")
print("Serial: HHW002")
print("Device detected:", os.path.exists(device))
print("Device path:", os.path.realpath(device))

cap = cv2.VideoCapture(device, cv2.CAP_V4L2)

print("Camera opened:", cap.isOpened())

if cap.isOpened():
    ret, frame = cap.read()

    if ret and cv2.imwrite("/tmp/right_hand_test.jpg", frame):
        print("IMAGE CAPTURE SUCCESS:", frame.shape)
    else:
        print("IMAGE CAPTURE OR SAVE FAILED")
else:
    print("CAMERA OPEN FAILED")

cap.release()
print("===== TEST COMPLETED =====")

