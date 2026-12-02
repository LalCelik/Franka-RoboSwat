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
        contours, hierarchy = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        detections = []

        for i, contour in enumerate(contours):
            area = cv2.contourArea(contour)

            # Ignore small contours (noise)
            if area < 100:
                continue

            contour = cv2.convexHull(contour)

            center = None
            ellipse_contour = None

            if len(contour) >= 5:
                ellipse = cv2.fitEllipse(contour)

                (xc, yc), (axes_width, axes_height), angle = ellipse
                center = (int(xc), int(yc))

            detections.append({
                "id": i,
                "contour": contour,
                "center": center,
                "area": area
            })

        return detections

    def process(self, frame):
        blurred = cv2.blur(frame, (5, 5))
        result_img, mask = self.find_Pen(blurred)
        contours, ellipse_contour, approx, center_pt = self.contour(mask)

        if center_pt is not None:
            cv2.circle(result_img, center_pt, 40, (0,255,0), 3)
        return result_img, center_pt