import cv2
import numpy as np


class Detector:
    def find_Pen(self, images):
        #BGR to HSV
        hsv = cv2.cvtColor(images, cv2.COLOR_BGR2HSV)

        #define the orange color range in HSV
        lower_orange = np.array([5,150,150])
        upper_orange = np.array([20,255,255])

        #mask to only get orange colors
        mask = cv2.inRange(hsv, lower_orange, upper_orange)

        #bitwise mask and orig image
        res = cv2.bitwise_and(images,images, mask = mask)
        return res, mask

    #join the points that have the same color or intensity
    def contour(self, mask):
        contours, hierarchy = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
        approx = None
        center = None
        ellipse_contour = None

        if(contours):
            contour = max(contours, key=cv2.contourArea)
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

    def process(self, frame):
        blurred = cv2.blur(frame, (5, 5))
        result_img, mask = self.find_Pen(blurred)
        contours, ellipse_contour, approx, center_pt = self.contour(mask)

        if center_pt is not None:
            cv2.circle(result_img, center_pt, 40, (0,255,0), 3)
        return result_img, center_pt