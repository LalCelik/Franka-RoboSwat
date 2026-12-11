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
    def find_ball(self, images):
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
        result_img, mask = self.find_ball(blurred)
        contours, ellipse_contour, approx, center_pt = self.contour(mask)

        if center_pt is not None:
            cv2.circle(result_img, center_pt, 40, (0,255,0), 3)
        return result_img, center_pt

    def pixel_to_3d(self, u, v, depth_image, rgb_recieved, camera_model):

        if depth_image is None or not rgb_recieved:
            return None

        # check img size
        height, width = depth_image.shape[:2]
        if not (0 <= u < width and 0 <= v < height):
            return None

        # depth at pixel (u, v)
        # depth = self.depth_image[v, u]
        patch = depth_image[max(v-3,0):v+4 ,max(u-3,0):u+4]
        vals = patch[patch > 0]
        if vals.size == 0:
            return None
        depth = np.median(vals)

        # TODO to meters. not sure what type of data realsense sends so convert both. can check later
        if depth_image.dtype == np.uint16:
            depth = float(depth) * 0.001
        elif depth_image.dtype == np.float32:
            depth = float(depth)
        else:
            # self.get_logger().error("depth convert didnt work")
            return None

        # check invalid depth
        if not np.isfinite(depth) or depth <= 0:
            return None

        # pixel to 3d
        ray = camera_model.projectPixelTo3dRay((u, v))
        # depth is to the ball surface add the radius to reach the center
        X = ray[0]/ray[2] * depth
        Y = ray[1]/ray[2] * depth
        Z = depth

        return X, Y, Z
