import enum

import cv2
import numpy as np
import py_trees as pt
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from py_trees import common
from py_trees.blackboard import Blackboard
from sensor_msgs.msg import Image


class SignType(enum.Enum):
    BARRIER = "barrier"
    TRAIN = "train"
    PARK = "park"


class SignDetection(pt.behaviour.Behaviour):
    def __init__(self):
        super(SignDetection, self).__init__("SignDetector")
        self.blackboard = Blackboard()

        # load reference images
        dir_path = get_package_share_directory("autorace_autonome_systeme")
        self.reference_images = {
            "construct1": cv2.imread(f"{dir_path}/reference_images/construct_side.png"),
            "construct2": cv2.imread(
                f"{dir_path}/reference_images/construct_side2.png"
            ),
            "construct3": cv2.imread(
                f"{dir_path}/reference_images/construct_side3.png"
            ),
            # "train1": cv2.imread("%s/reference_images/train.png" % dir_path),
            # "train2": cv2.imread("%s/reference_images/train2.png" % dir_path),
            # "train3": cv2.imread("%s/reference_images/train3.png" % dir_path),
            "park1": cv2.imread(f"{dir_path}/reference_images/parking.png"),
            "park2": cv2.imread(f"{dir_path}/reference_images/parking2.png"),
            "park3": cv2.imread(f"{dir_path}/reference_images/parking3.png"),
            "traffic_light_gazebo1": cv2.imread(f"{dir_path}/reference_images/traffic_light_gazebo.png"),
            "traffic_light_gazebo2": cv2.imread(f"{dir_path}/reference_images/traffic_light_gazebo.png"),
            "traffic_light_gazebo3": cv2.imread(f"{dir_path}/reference_images/traffic_light_gazebo.png"),
            "left1": cv2.imread(f"{dir_path}/reference_images/left.png"),
            "left2": cv2.imread(f"{dir_path}/reference_images/left2.png"),
            "right1": cv2.imread(f"{dir_path}/reference_images/right.png"),
            "right2": cv2.imread(f"{dir_path}/reference_images/right2.png"),
            "intersec1": cv2.imread(f"{dir_path}/reference_images/intersec.png"),
            "intersec2": cv2.imread(f"{dir_path}/reference_images/intersec2.png"),
            "intersec3": cv2.imread(f"{dir_path}/reference_images/intersec3.png"),
        }

        self.min_match_count = 5
        self.wait_ticks = 5
        self.ticks = self.wait_ticks

    def setup(self, **kwargs):
        try:
            self.node = kwargs["node"]
        except KeyError as e:
            print(kwargs)
            error_message = "didn't find 'node' in setup's kwargs [{}][{}]".format(
                self.qualified_name
            )
            raise KeyError(error_message) from e  # 'direct cause' traceability

        self.image_sub = self.node.create_subscription(
            Image, "/camera/image_raw", self.image_callback, 10
        )
        self.cv_bridge = CvBridge()
        self.cv_image = None
        self.last_found_sign = ""

    def update(self):
        if self.blackboard.get(disable_sign_detection):
            return common.Status.RUNNING

        current_image = self.cv_image
        # sign detectiong only every 5 images
        if self.ticks > 0:
            self.ticks -= 1
            return common.Status.RUNNING
        else:
            self.ticks = self.wait_ticks

            # start of sign detection
            detected_sign = self.detect_sign(current_image)

            if detected_sign is not None:
                # remove last char from string
                self.last_found_sign = detected_sign[:-1]

        # Output image of found Sign

        if self.last_found_sign is not None:
            # show video stream with found point
            resize_img = cv2.resize(current_image, (800, 600))
            cv2.putText(
                resize_img,
                self.last_found_sign,
                (25, 50),
                fontFace=cv2.FONT_HERSHEY_SIMPLEX,
                fontScale=1.5,
                color=(0, 0, 0),
                thickness=4,
                lineType=3,
            )
            cv2.imshow("Sign Detection", resize_img)
            cv2.waitKey(1)

        return common.Status.RUNNING

    def image_callback(self, msg):

        try:
            # convert "/image_raw" stream to image with is compatible to open-cv
            self.cv_image = self.cv_bridge.imgmsg_to_cv2(msg, "bgr8")

        except Exception as e:
            print(str(e))

    def detect_sign(self, image):
        # Initialize SIFT
        sift = cv2.SIFT_create()

        # Define ROI
        h, w = image.shape[:2]
        # roi = image[h // 4:3 * h // 4, w // 4:3 * w // 4] #ROI in the center of the image
        roi = image[h // 4 : 3 * h // 4, w // 4 : w]  # ROI in center right of the image

        # For loop for every reference image
        for sign_name, reference_image in self.reference_images.items():
            # Detection with SIFT
            kp1, des1 = sift.detectAndCompute(reference_image, None)
            kp2, des2 = sift.detectAndCompute(roi, None)

            # Matching with FLANN
            FLANN_INDEX_KDTREE = 1
            index_params = dict(algorithm=FLANN_INDEX_KDTREE, trees=5)
            search_params = dict(checks=50)
            flann = cv2.FlannBasedMatcher(index_params, search_params)
            matches = flann.knnMatch(des1, des2, k=2)

            # Filter matches using the Lowe's ratio test
            good_matches = [m for m, n in matches if m.distance < 0.7 * n.distance]

            # If enough good matches, estimate homography
            # print(len(good_matches))
            if len(good_matches) >= self.min_match_count:
                src_pts = np.float32(
                    [kp1[m.queryIdx].pt for m in good_matches]
                ).reshape(-1, 1, 2)
                dst_pts = np.float32(
                    [kp2[m.trainIdx].pt for m in good_matches]
                ).reshape(-1, 1, 2)

                M, mask = cv2.findHomography(src_pts, dst_pts, cv2.RANSAC, 5.0)
                matchesMask = mask.ravel().tolist()
                # print(len(M))

                if M is not None:
                    # Paint matches into the image
                    for i, match in enumerate(good_matches):
                        if matchesMask[i]:
                            # Get coordinates
                            (x1, y1) = kp1[match.queryIdx].pt
                            (x2, y2) = kp2[match.trainIdx].pt

                            # Paint matches
                            cv2.circle(
                                image,
                                (int(x2 + w // 4), int(y2 + h // 4)),
                                5,
                                (0, 255, 0),
                                2,
                            )
                    return sign_name

        return None
