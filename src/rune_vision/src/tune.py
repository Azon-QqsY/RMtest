# 调阀值
import cv2
import numpy as np

img = cv2.imread('frame.png')
if img is None:
    print('no image')
    exit()

hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

cv2.namedWindow('Controls', cv2.WINDOW_NORMAL)
cv2.resizeWindow('Controls', 640, 480)

def nothing(x):
    pass

cv2.createTrackbar("H_Min", "Controls", 95, 179, nothing)
cv2.createTrackbar("S_Min", "Controls", 100, 255, nothing)
cv2.createTrackbar("V_Min", "Controls", 150, 255, nothing)
cv2.createTrackbar("H_Max", "Controls", 119, 179, nothing)
cv2.createTrackbar("S_Max", "Controls", 255, 255, nothing)
cv2.createTrackbar("V_Max", "Controls", 255, 255, nothing)

while True:
    h_min = cv2.getTrackbarPos("H_Min", "Controls")
    s_min = cv2.getTrackbarPos("S_Min", "Controls")
    v_min = cv2.getTrackbarPos("V_Min", "Controls")
    h_max = cv2.getTrackbarPos("H_Max", "Controls")
    s_max = cv2.getTrackbarPos("S_Max", "Controls")
    v_max = cv2.getTrackbarPos("V_Max", "Controls")

    lower_blue = np.array([h_min, s_min, v_min])
    upper_blue = np.array([h_max, s_max, v_max])

    mask = cv2.inRange(hsv, lower_blue, upper_blue)

    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in cnts:
        area = cv2.contourArea(c)
        if area > 100: 
            (cx, cy), (w, h), ang = cv2.minAreaRect(c)
            if w<h:w,h = h,w
            print(f'center=({cx:6.1f},{cy:6.1f}) size={w:5.1f}x={h:5.1f} aspect={w/max(h,1e-3):4.1f} area={area:5.0f}')

    cv2.imshow('mask', mask)
    cv2.imshow('img', img)
    cv2.imshow("Controls", np.zeros((50, 400, 3), np.uint8))

    key = cv2.waitKey(1) & 0xFF
    if key == 27:  
        break

cv2.destroyAllWindows()