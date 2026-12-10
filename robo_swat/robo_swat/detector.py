import cv2
import numpy as np

''' 
Ideas:
OpenCV:
- check if circle
- check size
- check if moving
- limit depth

with YOLO:
- use open cv to identify potential ball send to yolo to confirm
since sending smaller img it takes shorter (has enough time to check 2 or 3 times)

Slow:
- staight YOLO
'''

class Detector:
    def find_Pen(self, images):
        # BGR to HSV
        hsv = cv2.cvtColor(images, cv2.COLOR_BGR2HSV)

        # define the orange color range in HSV
        # lower_blue = np.array([92, 100, 55])
        # upper_blue = np.array([128, 255, 255])

        #narrower range
        lower_blue = np.array([95, 130, 70])
        upper_blue = np.array([125, 255, 255])
        lower_green = np.array([35,100,80])
        upper_green = np.array([55,255,255])

        # mask to only get orange colors
        mask_blue = cv2.inRange(hsv, lower_blue, upper_blue)
        mask_green = cv2.inRange(hsv, lower_green, upper_green)
        mask = cv2.bitwise_or(mask_blue, mask_green)

        # bitwise mask and orig image
        res = cv2.bitwise_and(images,images, mask = mask)
        return res, mask

    # join the points that have the same color or intensity
    def contour(self, mask):
        contours, hierarchy = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        approx = None
        center = None
        ellipse_contour = None
        circle_contour = []

        for c in contours:
            area = cv2.contourArea(c)
            perimeter = cv2.arcLength(c, True)

            if perimeter == 0 or area < 100:
                continue
            circularity = (4 * np.pi * area) / (perimeter ** 2)
            if circularity > 0.85:
                circle_contour.append(c)

        # contours = circle_contour

        if(contours):
            contour = max(contours, key=cv2.contourArea) #cv2.contourArea = biggest cv2.contourArea
            contour = cv2.convexHull(contour)

            if(len(contour) >= 5):
                ellipse = cv2.fitEllipse(contour)
                mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR) #elipse can't take in gray mask
                ellipse_contour = cv2.ellipse(mask_bgr, ellipse,(0,255,0),2)
                (xc, yc), (axes_width, axes_height), angle = ellipse
                center_x = int(xc)
                center_y = int(yc)
                center = (center_x, center_y)
        return contours, ellipse_contour, approx, center

    # 1.5 meters
    def process(self, frame, depth=None, far_mm=1500, near_mm=300):
        if(depth is None):
            print("oh noh:(((")
        if depth is not None:
            depth3 = np.dstack((depth,depth,depth))
            frame = np.where((depth3 < near_mm) | (depth3 > far_mm),153,frame).astype(np.uint8)

        blurred = cv2.blur(frame, (5, 5))
        result_img, mask = self.find_Pen(blurred)
        contours, ellipse_contour, approx, center_pt = self.contour(mask)

        if center_pt is not None:
            cv2.circle(result_img, center_pt, 40, (0,255,0), 3)
        return result_img, center_pt
