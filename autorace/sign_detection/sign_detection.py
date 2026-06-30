"""
Hier wird der Grundlegende Code für die Schilderkennung gegeben, sowie die Nodes entsprechend der Schilder "angesprochen" indem Blackboard Ewinträge gesetzt werden.
@author: Jonas Ehrich, Jason Schnurbusch, Torsten Wieck
@date: ?
@change:30.06.2026
@ide: PyCharm, ROS2, Gazebo
"""
import enum

import cv2
import numpy as np
import py_trees as pt
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from py_trees import common
from py_trees.blackboard import Blackboard
from sensor_msgs.msg import Image
from std_msgs.msg import String

#Wofür ist diese enum gut? Wird nirgendswo genutzt, im Lab fragen,ob sie gelöscht werden kann.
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
            "construct2": cv2.imread(f"{dir_path}/reference_images/construct_side2.png"),
            "construct3": cv2.imread(f"{dir_path}/reference_images/construct_side3.png"),
            "park1": cv2.imread(f"{dir_path}/reference_images/parking.png"),
            "park2": cv2.imread(f"{dir_path}/reference_images/parking2.png"),
            "park3": cv2.imread(f"{dir_path}/reference_images/parking3.png"),
            "traffic_light_gazebo1": cv2.imread(f"{dir_path}/reference_images/traffic_light_gazebo.png"),
            "traffic_light_gazebo2": cv2.imread(f"{dir_path}/reference_images/traffic_light_gazebo.png"),
            "traffic_light_gazebo3": cv2.imread(f"{dir_path}/reference_images/traffic_light_gazebo.png"),
            # left/right werden von DirectionSignDetection per Farbanalyse erkannt
            # und sind daher hier nicht mehr aufgeführt
            "intersection1": cv2.imread(f"{dir_path}/reference_images/intersec.png"),
            "intersection2": cv2.imread(f"{dir_path}/reference_images/intersec2.png"),
            "intersection3": cv2.imread(f"{dir_path}/reference_images/intersec3.png"),
        }

        self.min_match_count = 10
        self.wait_ticks = 4
        self.ticks = self.wait_ticks
        
        # Variable die sicherstellt, dass nur einmal pro Kreuzung ein rechts/links Schild erkannt wird
        self._direction_sent = False
        # Variable die sicherstellt, dass "intersection" nur einmal published wird
        self._intersection_sent = False

        # Variuable für Reset Ticks
        self._reset_ticks = 200
        self._reset_counter = 0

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
        self.sign_publisher = self.node.create_publisher(
            String, "/detected_traffic_sign", 10
        )
        self.cv_bridge = CvBridge()
        self.cv_image = None
        self.last_found_sign = ""

    def update(self):
        if self.blackboard.get("disable_sign_detection"):
            return common.Status.RUNNING

        current_image = self.cv_image
        
        if current_image is None:
            return common.Status.RUNNING
            
        # Nach dem Abbiegen wird nach X Ticks automatisch zurück auf follow_white geschaltet umd Fehler zu vermeiden
        if self._reset_counter > 0:
            self._reset_counter -= 1
            if self._reset_counter == 0:
                self.blackboard.set("follow_line_white", True)
                self._direction_sent = False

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
                
                # Blackboard-Zustand für is_at_intersection updaten
                if self.last_found_sign == "intersection" and not self._intersection_sent:
                    self.blackboard.set("is_at_intersection", True)
                    self.blackboard.set("disable_traffic_light_detection", True)
                    self.blackboard.set("last_detected_sign", "intersection")
                    self._direction_sent = False
                    self._intersection_sent = True
                    msg = String()
                    msg.data = self.last_found_sign
                    self.sign_publisher.publish(msg)
                    

                elif self.last_found_sign not in ("left", "right", "intersection"):
                    self.blackboard.set("last_detected_sign", self.last_found_sign)
                    msg = String()
                    msg.data = self.last_found_sign
                    self.sign_publisher.publish(msg)
                    # Baustelle erreicht, zurück auf weiße Linie
                    if self.last_found_sign == "construct":
                        self.blackboard.set("follow_line_white", True)
                        self.blackboard.set("must_follow_yellow", False)
                    

        # Output image of found Sign, angepasst für dauerhafte Sichtbarkeit des ROI
        resize_img = cv2.resize(current_image, (800, 600))
        roi_y = int(600 // 2)
        roi_x1 = int(800 // 6)
        roi_x2 = int(800 * 5 // 6)
        cv2.line(resize_img, (0, roi_y), (800, roi_y), (0, 255, 255), 2)
        cv2.line(resize_img, (roi_x1, 0), (roi_x1, roi_y), (0, 255, 255), 2)
        cv2.line(resize_img, (roi_x2, 0), (roi_x2, roi_y), (0, 255, 255), 2)

        # Zeigt sowohl SIFT-Erkennung als auch Richtungserkennung
        display_sign = self.blackboard.get("last_detected_sign") or ""
        if display_sign:
            cv2.putText(
                resize_img,
                display_sign,
                (25, 50),
                fontFace=cv2.FONT_HERSHEY_SIMPLEX,
                fontScale=1.5,
                color=(0, 255, 0),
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
        # ROI ist die obere Bildhälfte und mittlere zwei drittel, da Schilder in Gazebo rechts mittig oder links sein können
        roi = image[0: h // 2, w // 6: w * 5 // 6]

        # For loop for every reference image
        for sign_name, reference_image in self.reference_images.items():
            # Detection with SIFT, addon eines Schutzes gegen leere Übergaben
            if reference_image is None:
                continue
                
            kp1, des1 = sift.detectAndCompute(reference_image, None)
            kp2, des2 = sift.detectAndCompute(roi, None)
            
            #Schutz gegen FLANN Absturz, wenn nicht genug Matches vorliegen
            if des1 is None or des2 is None or len(des1) < 2 or len(des2) < 2:
                continue

            # Matching with FLANN
            FLANN_INDEX_KDTREE = 1
            index_params = dict(algorithm=FLANN_INDEX_KDTREE, trees=5)
            search_params = dict(checks=50)
            flann = cv2.FlannBasedMatcher(index_params, search_params)
            matches = flann.knnMatch(des1, des2, k=2)

            # Filter matches using the Lowe's ratio test
            good_matches = [m for m, n in matches if m.distance < 0.7 * n.distance]
            
            # Debug Info, wie viele Matches gefunden wurden
            if len(good_matches) > 0:
                print(f"[SignDetection] {sign_name}: {len(good_matches)} gute Matches")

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
                # print(len(M))
    
                if M is not None:
                    matchesMask = mask.ravel().tolist()
                    for i, match in enumerate(good_matches):
                        if matchesMask[i]:
                            (x2, y2) = kp2[match.trainIdx].pt
                            cv2.circle(
                                image,
                                (int(x2), int(y2)),
                                5,
                                (0, 255, 0),
                                2,
                            )
                    return sign_name

        return None
