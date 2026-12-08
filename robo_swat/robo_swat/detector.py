import cv2
import numpy as np
from ultralytics import YOLO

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

    def __init__(self,yolo_weights='yolov8n.pt',ball_class=32,conf=0.25,crop_half=40):
        self.yolo = YOLO(yolo_weights)
        self.ball_class = ball_class #class that identifies as ball
        self.conf = conf #confidence score from YOLO (how accurate)
        self.crop_half = crop_half
        self.yolo(np.zeros((128,128,3),np.uint8),imgsz=128,verbose=False)  # warm up so the first real call isn't slow

        #to view yolo img
        self.crop_view = None

        self.locked = False
        self.last_center = None
        self.miss = 0
        self.gate_px = 250
        self.max_miss = 5

    # send only a small image around the OpenCV candidate to YOLO
    def confirm(self,frame,center):
        h,w = frame.shape[:2]
        x,y = center
        r = self.crop_half
        crop = frame[max(y-r,0):min(y+r,h),max(x-r,0):min(x+r,w)]

        if crop.size == 0:
            return False

        # A list of Results objects (one per image) 
        # .boxes -> one entry for obj found
        res = self.yolo(crop,imgsz=200,classes=[self.ball_class], conf=self.conf,verbose=False)[0]
        self.crop_view = res.plot()
        return len(res.boxes) > 0

    def find_Pen(self, images):
        # BGR to HSV
        hsv = cv2.cvtColor(images, cv2.COLOR_BGR2HSV)

        # define the orange color range in HSV
        lower_blue = np.array([95, 130, 70])
        upper_blue = np.array([125, 255, 255])

        # mask to only get orange colors
        mask = cv2.inRange(hsv, lower_blue, upper_blue)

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

        orig = frame 
        if depth is not None:
            depth3 = np.dstack((depth,depth,depth))
            frame = np.where((depth3 < near_mm) | (depth3 > far_mm),153,frame).astype(np.uint8)

        blurred = cv2.blur(frame, (5, 5))
        result_img, mask = self.find_Pen(blurred)
        contours, ellipse_contour, approx, center_pt = self.contour(mask)

        #for yolo
        # if center_pt is not None and not self.confirm(orig,center_pt):
        #     center_pt = None

        if center_pt is not None:
            if self.locked:
                d = np.hypot(center_pt[0]-self.last_center[0],center_pt[1]-self.last_center[1])
                if d > self.gate_px:
                    self.locked = False
                elif d < 5 and not self.confirm(orig,center_pt):
                    center_pt = None
                    self.locked = False
            if center_pt is not None and not self.locked:
                if self.confirm(orig,center_pt):
                    self.locked = True
                else:
                    center_pt = None

        if center_pt is not None:
            self.last_center = center_pt
            self.miss = 0
        else:
            self.miss += 1
            if self.miss > self.max_miss:
                self.locked = False

        if center_pt is not None:
            cv2.circle(result_img, center_pt, 40, (0,255,0), 3)
        return result_img, center_pt