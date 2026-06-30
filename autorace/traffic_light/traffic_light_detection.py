"""
Diese Klasse stellt die Ampelerkennung, momentan primär für die Gazebo Ampel.
Dafür wird per HSV-Farbmaske der Rot- und Grünanteil der Ampel ausgewertet.
Basierend auf dem Ergebnis der Erkennung wird mittels BOT_STOP oder BOT_GO auf /move_command zugegriffen. Wird keine Ampel erkannt, so bleibt die Node zwar RUNNING,
published jedoch nicht auf /move_command. Die Reaktion auf /move_command läuft weiterhin über den LineFollower.
@author: Jonas Ehrich
@date: 26.05.2026
@change: 30.06.2026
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

# HSV-Farbbereiche für Rot/Grün
RED_LOWER_1 = np.array([0,   80,  50]) #gazebo: np.array([0,   120,  80]) labor: np.array([0,   80,  50])
RED_UPPER_1 = np.array([10,   255,  255]) #gazebo: np.array([10,  255, 255]) labor: np.array([10,   255,  255])
RED_LOWER_2 = np.array([155,   80,  50]) #gazebo: np.array([155, 120,  80]) labor: np.array([155,   80,  50])
RED_UPPER_2 = np.array([180,   255,  255]) #gazebo: np.array([180, 255, 255]) labor: np.array([180,   255,  255])

GREEN_LOWER = np.array([55,   150,  150]) #gazebo: np.array([55,  100,  80]) labor: np.array([55,   150,  150])
GREEN_UPPER = np.array([85,   255,  255]) #gazebo: np.array([85, 255, 255]) labor: np.array([85,   255,  255])

# Definierung des ROI für die Ampel
ROI_X1 = 0.5
ROI_X2 = 1.0
ROI_Y1 = 0.0
ROI_Y2 = 0.5

# Parameter für Kreisradius, mindestfarbanteil und den Grenzwert für fremdfarbige Pixel
CIRCLE_MIN_RADIUS = 1
CIRCLE_MAX_RADIUS = 80 #50

MIN_COLOR_FILL_RATIO = 0.20#0.15

MAX_OTHER_COLOR_RATIO = 0.30#0.20

#Parameter für das abwarten nachdem das letzte Mal eine rote Ampel gesehen wurde, bevor der Bot weiterfährt

NO_LIGHT_TICKS_UNTIL_GO = 2


class TrafficLightDetection(py_trees.behaviour.Behaviour):

    def __init__(self, name: str = "TrafficLightDetection"):
        super().__init__(name)
        self.blackboard = Blackboard()
        self.cv_image = None
        self.cv_bridge = None
        self.publisher = None
        self.last_command: str = ""
        self.wait_ticks: int = 3
        self.ticks_until_next: int = 0
        self.no_light_counter: int = 0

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
        self.publisher = self.node.create_publisher(String, "/move_command", 10)


    def update(self) -> common.Status:
        if self.cv_image is None:
            self.feedback_message = "Warte auf Kamerabild …"
            return common.Status.RUNNING
            
        # Deaktiviert Ampelerkennung sobald das Kreuzungschild erkannt wurde
        if self.blackboard.get("disable_traffic_light_detection"):
            self.feedback_message = "Deaktiviert (Kreuzung)"
            return common.Status.RUNNING

        if self.ticks_until_next > 0:
            self.ticks_until_next -= 1
            return common.Status.RUNNING
        self.ticks_until_next = self.wait_ticks

        command = self._detect(self.cv_image)

        if command != self.last_command:
            msg = String()
            msg.data = command
            self.publisher.publish(msg)
            self.last_command = command

        self.feedback_message = f"Ampel → {self.last_command}"
        return common.Status.RUNNING

    # Erkennung der farbigen Pixelkreise im ROI
    def _detect(self, image: np.ndarray) -> str:
        h, w = image.shape[:2]

        x1 = int(w * ROI_X1)
        x2 = int(w * ROI_X2)
        y1 = int(h * ROI_Y1)
        y2 = int(h * ROI_Y2)
        roi = image[y1:y2, x1:x2]

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        red_mask = cv2.bitwise_or(
            cv2.inRange(hsv, RED_LOWER_1, RED_UPPER_1),
            cv2.inRange(hsv, RED_LOWER_2, RED_UPPER_2),
        )
        green_mask = cv2.inRange(hsv, GREEN_LOWER, GREEN_UPPER)

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        red_mask   = cv2.morphologyEx(red_mask,   cv2.MORPH_CLOSE, kernel)
        green_mask = cv2.morphologyEx(green_mask, cv2.MORPH_CLOSE, kernel)

        circles = self._find_circles(roi)

        if circles is None:
            self.no_light_counter += 1
            self._draw_debug(roi, red_mask, green_mask, None, 0, 0)
            if self.no_light_counter >= NO_LIGHT_TICKS_UNTIL_GO:
                return "BOT_GO"
            return self.last_command if self.last_command else "BOT_GO"

        # Nur Kreise akzeptieren die eine ausreichende Farbfüllung haben
        valid_circles, red_pixels, green_pixels = self._filter_by_color_fill(
            circles, red_mask, green_mask, roi.shape
        )

        self._draw_debug(roi, red_mask, green_mask, valid_circles, red_pixels, green_pixels)

        if valid_circles is None:
            self.no_light_counter += 1
            if self.no_light_counter >= NO_LIGHT_TICKS_UNTIL_GO:
                return "BOT_GO"
            return self.last_command if self.last_command else "BOT_GO"

        # Zurücksetzen des Zählers, wenn ein valider Kreis erkannt wird
        self.no_light_counter = 0

        return "BOT_STOP" if red_pixels >= green_pixels else "BOT_GO"

    # Kreiserkennung

    def _find_circles(self, roi: np.ndarray):
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (7, 7), 2)

        circles = cv2.HoughCircles(
            blurred,
            cv2.HOUGH_GRADIENT,
            dp=1.0,
            minDist=8,
            param1=30, #50
            param2=8, #12
            minRadius=CIRCLE_MIN_RADIUS,
            maxRadius=CIRCLE_MAX_RADIUS,
        )
        return circles

   # Akzeptiert den Kreise, die großflächig rot oder grün sind und nur wenige fremdfarbige Pixel enthalten.
    def _filter_by_color_fill(self, circles, red_mask, green_mask, shape):
        best_circle = None
        best_red = 0
        best_green = 0

        for cx, cy, r in np.round(circles[0]).astype(int):
            circle_mask = np.zeros(shape[:2], dtype=np.uint8)
            cv2.circle(circle_mask, (cx, cy), r, 255, -1)

            circle_area = int(np.sum(circle_mask > 0))
            if circle_area == 0:
                continue

            red_in   = int(np.sum(cv2.bitwise_and(red_mask,   circle_mask) > 0))
            green_in = int(np.sum(cv2.bitwise_and(green_mask, circle_mask) > 0))

            color_pixels = red_in + green_in
            fill_ratio = color_pixels / circle_area

            # erste Check: ausreichender Anteil? (für Warnschilder uä.)
            if fill_ratio < MIN_COLOR_FILL_RATIO:
                continue

            # zweiter Check: keine andersfarbigen Fremdpixel? (zum Auschluss des "Durchfahrt verboten" Schildes, dieses wird nicht mehr durchgehend erkannt)
            other_pixels = circle_area - color_pixels
            other_ratio = other_pixels / circle_area

            if other_ratio > MAX_OTHER_COLOR_RATIO:
                continue

            if best_circle is None or fill_ratio > (best_red + best_green) / circle_area:
                best_circle = [cx, cy, r]
                best_red = red_in
                best_green = green_in

        if best_circle is None:
            return None, 0, 0

        return np.array([[best_circle]], dtype=np.float32), best_red, best_green

    # Debugmethoden zur Veranschaulichung
    
    def _draw_debug(self, roi, red_mask, green_mask, circles, red_px, green_px):
        debug = roi.copy()
        debug[red_mask   > 0] = (0,   0, 255)
        debug[green_mask > 0] = (0, 255,   0)

        if circles is not None:
            for cx, cy, r in np.round(circles[0]).astype(int):
                cv2.circle(debug, (cx, cy), r, (255, 255, 0), 2)

        label = self.last_command if self.last_command else "---"
        color = (0, 255, 0) if self.last_command == "BOT_GO" else (0, 0, 255)
        cv2.putText(
            debug,
            f"{label}  R:{red_px} G:{green_px}",
            (5, 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            color,
            2,
        )
        cv2.imshow("Traffic Light Detection", debug)
        cv2.waitKey(1)

    def _image_callback(self, msg: Image) -> None:
        try:
            self.cv_image = self.cv_bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.node.get_logger().error(f"[TrafficLightDetection] Bildfehler: {e}")
