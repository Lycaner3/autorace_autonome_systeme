"""
DirectionSignDetection
======================
Erkennt Links-/Rechtsabbiegen-Schilder anhand von Farbe und Pfeilrichtung.

Strategie:
  1. Blauen Kreis per HoughCircles + HSV-Maske lokalisieren
  2. Weißen Pfeil innerhalb des Kreises maskieren
  3. Schwerpunkt der weißen Pixel berechnen
  4. Liegt Schwerpunkt links der Kreismitte → "left"
     Liegt Schwerpunkt rechts der Kreismitte → "right"

Ist nur aktiv wenn is_at_intersection == True, um Falscherkennungen
auf dem restlichen Kurs zu vermeiden.

Publisht auf /detected_traffic_sign, genau wie SignDetection.

@author: Jonas Ehrich
@date: 03.06.2026
@ide: PyCharm, ROS2, Gazebo
"""

import cv2
import numpy as np
import py_trees
from cv_bridge import CvBridge
from py_trees import common
from py_trees.blackboard import Blackboard
from sensor_msgs.msg import Image
from std_msgs.msg import String


# ---------------------------------------------------------------------------
# HSV-Farbbereiche
# ---------------------------------------------------------------------------

# Blauer Schildhintergrund
BLUE_LOWER = np.array([100, 100,  50])
BLUE_UPPER = np.array([130, 255, 255])

# Weißer Pfeil
WHITE_LOWER = np.array([0,   0,  180])
WHITE_UPPER = np.array([180, 60, 255])

# ---------------------------------------------------------------------------
# Parameter
# ---------------------------------------------------------------------------

# ROI: obere Hälfte, mittlere 2/3 (analog zu sign_detection)
ROI_Y = 0.5
ROI_X1 = 1 / 6
ROI_X2 = 5 / 6

# Kreisparameter
CIRCLE_MIN_RADIUS = 5
CIRCLE_MAX_RADIUS = 80

# Mindestanzahl weißer Pixel im Kreis damit ein Pfeil angenommen wird
MIN_WHITE_PIXELS = 20


class DirectionSignDetection(py_trees.behaviour.Behaviour):

    def __init__(self, name: str = "DirectionSignDetection"):
        super().__init__(name)
        self.blackboard = Blackboard()
        self.cv_image = None
        self.cv_bridge = None
        self.publisher = None
        self._direction_sent = False
        self.last_found_direction: str = ""
        self.wait_ticks = 5
        self.ticks = self.wait_ticks
        # Reset-Counter: nach dem Abbiegen zurück auf weiße Linie
        # Bei 100ms Tick-Rate: 30 Ticks ≈ 3 Sekunden
        self._reset_ticks = 30
        self._reset_counter = 0

    def setup(self, **kwargs):
        try:
            self.node = kwargs["node"]
        except KeyError as e:
            raise KeyError(
                "didn't find 'node' in setup's kwargs [{}]".format(self.qualified_name)
            ) from e

        self.cv_bridge = CvBridge()
        self.image_sub = self.node.create_subscription(
            Image, "/camera/image_raw", self._image_callback, 10
        )
        self.publisher = self.node.create_publisher(
            String, "/detected_traffic_sign", 10
        )

    def update(self) -> common.Status:
        # Nur aktiv wenn Kreuzungsschild erkannt wurde
        if not self.blackboard.get("is_at_intersection"):
            self._direction_sent = False
            self.feedback_message = "Nicht an Kreuzung"
            return common.Status.RUNNING

        # Richtung bereits gesendet → warten
        if self._direction_sent:
            self.feedback_message = "Richtung bereits gesendet"
            return common.Status.RUNNING

        if self.cv_image is None:
            self.feedback_message = "Warte auf Kamerabild …"
            return common.Status.RUNNING

        # Reset-Counter: nach dem Abbiegen zurück auf weiße Linie schalten
        if self._reset_counter > 0:
            self._reset_counter -= 1
            if self._reset_counter == 0:
                self.blackboard.set("follow_line_white", True)
                self.blackboard.set("must_follow_yellow", False)
                self._direction_sent = False

        # Throttle: nur alle wait_ticks Ticks auswerten
        if self.ticks > 0:
            self.ticks -= 1
            return common.Status.RUNNING
        self.ticks = self.wait_ticks

        direction = self._detect(self.cv_image)

        if direction:
            msg = String()
            msg.data = direction
            self.publisher.publish(msg)
            self._direction_sent = True
            self.last_found_direction = direction
            self.blackboard.set("is_at_intersection", False)
            self.blackboard.set("last_detected_sign", direction)
            self._reset_counter = self._reset_ticks
            # Drehung in entsprechende Richtung starten
            if direction == "left":
                self.blackboard.set("is_turning_left", True)
                self.blackboard.set("must_follow_yellow", True)
            elif direction == "right":
                self.blackboard.set("is_turning_right", True)
            self.feedback_message = f"Richtung erkannt: {direction}"
        else:
            self.feedback_message = "Suche Richtungsschild …"

        return common.Status.RUNNING

    # ------------------------------------------------------------------
    # Erkennung
    # ------------------------------------------------------------------

    def _detect(self, image: np.ndarray) -> str:
        h, w = image.shape[:2]

        x1 = int(w * ROI_X1)
        x2 = int(w * ROI_X2)
        y2 = int(h * ROI_Y)
        roi = image[0:y2, x1:x2]

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        blue_mask = cv2.inRange(hsv, BLUE_LOWER, BLUE_UPPER)

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        blue_mask = cv2.morphologyEx(blue_mask, cv2.MORPH_CLOSE, kernel)

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (7, 7), 2)

        circles = cv2.HoughCircles(
            blurred,
            cv2.HOUGH_GRADIENT,
            dp=1.0,
            minDist=10,
            param1=50,
            param2=15,
            minRadius=CIRCLE_MIN_RADIUS,
            maxRadius=CIRCLE_MAX_RADIUS,
        )

        if circles is None:
            self._draw_debug(roi, None, None, None, "kein Kreis")
            return ""

        # Kreis mit dem höchsten Blauanteil wählen
        best_circle = None
        best_blue = 0

        for cx, cy, r in np.round(circles[0]).astype(int):
            circle_mask = np.zeros(roi.shape[:2], dtype=np.uint8)
            cv2.circle(circle_mask, (cx, cy), r, 255, -1)

            blue_in = int(np.sum(cv2.bitwise_and(blue_mask, circle_mask) > 0))
            circle_area = int(np.sum(circle_mask > 0))

            if circle_area == 0:
                continue

            blue_ratio = blue_in / circle_area
            if blue_ratio > 0.3 and blue_in > best_blue:
                best_blue = blue_in
                best_circle = (cx, cy, r)

        if best_circle is None:
            self._draw_debug(roi, circles, None, None, "kein blauer Kreis")
            return ""

        cx, cy, r = best_circle

        # Weißen Pfeil innerhalb des Kreises auswerten
        circle_mask = np.zeros(roi.shape[:2], dtype=np.uint8)
        cv2.circle(circle_mask, (cx, cy), r, 255, -1)

        white_mask = cv2.inRange(hsv, WHITE_LOWER, WHITE_UPPER)
        white_in_circle = cv2.bitwise_and(white_mask, circle_mask)

        white_pixels = int(np.sum(white_in_circle > 0))

        if white_pixels < MIN_WHITE_PIXELS:
            self._draw_debug(roi, circles, best_circle, None, "zu wenig weiß")
            return ""

        # Nur obere Kreishälfte auswerten – dort befindet sich der Pfeilkopf
        # Der Pfeilschaft dominiert die untere Hälfte und verfälscht die Zählung
        top_mask = np.zeros(roi.shape[:2], dtype=np.uint8)
        top_mask[:cy, :] = circle_mask[:cy, :]
        white_in_top = cv2.bitwise_and(white_in_circle, top_mask)

        # Linke und rechte Hälfte der oberen Kreishälfte zählen
        left_mask  = np.zeros(roi.shape[:2], dtype=np.uint8)
        right_mask = np.zeros(roi.shape[:2], dtype=np.uint8)
        left_mask[:, :cx]  = top_mask[:, :cx]
        right_mask[:, cx:] = top_mask[:, cx:]

        white_left  = int(np.sum(cv2.bitwise_and(white_in_top, left_mask)  > 0))
        white_right = int(np.sum(cv2.bitwise_and(white_in_top, right_mask) > 0))

        self._draw_debug(roi, circles, best_circle, cx, f"L:{white_left} R:{white_right}")

        if white_left == 0 and white_right == 0:
            return ""

        if white_left > white_right:
            return "left"
        elif white_right > white_left:
            return "right"

        return ""

    # ------------------------------------------------------------------
    # Debug
    # ------------------------------------------------------------------

    def _draw_debug(self, roi, circles, best_circle, cx, info):
        debug = roi.copy()

        if circles is not None:
            for c_x, c_y, r in np.round(circles[0]).astype(int):
                cv2.circle(debug, (c_x, c_y), r, (128, 128, 128), 1)

        if best_circle is not None:
            c_x, c_y, r = best_circle
            cv2.circle(debug, (c_x, c_y), r, (255, 255, 0), 2)
            # Kreismitte – Trennlinie links/rechts
            if cx is not None:
                cv2.line(debug, (cx, 0), (cx, debug.shape[0]), (0, 0, 255), 2)

        cv2.putText(debug, info, (5, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        cv2.imshow("Direction Sign Detection", debug)
        cv2.waitKey(1)

    def _image_callback(self, msg: Image) -> None:
        try:
            self.cv_image = self.cv_bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.node.get_logger().error(
                f"[DirectionSignDetection] Bildfehler: {e}"
            )
