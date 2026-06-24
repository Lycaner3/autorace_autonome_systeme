"""
Knoten für das anhalten vor der Schranke. Dieser ist nur aktiv, wenn is_barrier_zone True ist.
Dabei wird im unteren Bildbereich des Roboters nach roten Pixeln gesucht. Überschreiten diese einen Grenzwert
(Schranke erreicht), hält er an, bis dies nicht mehr der Fall ist (Schranke wieder oben). Nachdem die
 Schranke für einige Sekunden nicht erkannt wird, wird der Knoten wieder deaktiviert.
@author: Jonas Ehrich
@date: 07.06.2026
@change: 07.06.2026
@ide: PyCharm, ROS2, Gazebo
BarrierDetection
"""

import cv2
import numpy as np
import py_trees
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist, Vector3
from py_trees.blackboard import Blackboard
from py_trees.common import Status
from sensor_msgs.msg import Image

# HSV-Farbbereich für Rot (rot-weiße Schranke)
RED_LOWER_1 = np.array([0,   100,  80])
RED_UPPER_1 = np.array([10,  255, 255])
RED_LOWER_2 = np.array([155, 100,  80])
RED_UPPER_2 = np.array([180, 255, 255])

# ROI: unterer Bildbereich, da die Schranke quer über die Fahrbahn schwenkt
ROI_Y1 = 0.4  
ROI_Y2 = 1.0  
ROI_X1 = 0.3
ROI_X2 = 0.6

# Mindestanzahl roter Pixel damit die Schranke als unten detektiert wird
RED_PIXEL_THRESHOLD = 500

# Anzahl Ticks ohne Schrankenerkennung bis die Erkennung deaktiviert wird
BARRIER_TIMEOUT_TICKS = 150


class BarrierDetection(py_trees.behaviour.Behaviour):

    def __init__(self, name: str = "BarrierDetection"):
        super().__init__(name)
        self.blackboard = Blackboard()
        self.cv_image = None
        self.cv_bridge = None
        self.publisher = None

        self._barrier_ever_seen: bool = False
        self._ticks_since_last_barrier: int = 0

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
        self.publisher = self.node.create_publisher(Twist, "/cmd_vel", 10)

    def update(self) -> Status:
        # Falls nicht im Schrankenbereich wird kein Eingriff vorgenommen
        if not self.blackboard.get("is_barrier_zone"):
            self._barrier_ever_seen = False
            self._ticks_since_last_barrier = 0
            self.feedback_message = "Inaktiv"
            return Status.SUCCESS

        if self.cv_image is None:
            self.feedback_message = "Warte auf Kamerabild …"
            return Status.SUCCESS

        red_pixels = self._count_red_pixels(self.cv_image)
        barrier_down = red_pixels >= RED_PIXEL_THRESHOLD

        if barrier_down:
            self._barrier_ever_seen = True
            self._ticks_since_last_barrier = 0
            self._publish_stop()
            self.feedback_message = f"Schranke unten (R:{red_pixels}) – warte"
            return Status.RUNNING

        # Falls Schranke nicht erkannt wird
        if self._barrier_ever_seen:
            self._ticks_since_last_barrier += 1
            if self._ticks_since_last_barrier >= BARRIER_TIMEOUT_TICKS:
                # Lange genug keine Schranke mehr gesehen → Erkennung deaktivieren
                self.blackboard.set("is_barrier_zone", False)
                self._barrier_ever_seen = False
                self._ticks_since_last_barrier = 0
                self.feedback_message = "Schranke endgültig oben – Erkennung deaktiviert"
                return Status.SUCCESS

        self.feedback_message = f"Schranke oben (R:{red_pixels}) – fahre weiter"
        return Status.SUCCESS

    # Rotanteil im unteren Bildbereich auswerten
    def _count_red_pixels(self, image: np.ndarray) -> int:
        h, w = image.shape[:2]

        y1 = int(h * ROI_Y1)
        y2 = int(h * ROI_Y2)
        x1 = int(w * ROI_X1)
        x2 = int(w * ROI_X2)
        roi = image[y1:y2, x1:x2]

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        red_mask = cv2.bitwise_or(
            cv2.inRange(hsv, RED_LOWER_1, RED_UPPER_1),
            cv2.inRange(hsv, RED_LOWER_2, RED_UPPER_2),
        )

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_CLOSE, kernel)

        red_pixels = int(np.sum(red_mask > 0))

        self._draw_debug(roi, red_mask, red_pixels)
        return red_pixels

    def _publish_stop(self) -> None:
        cmd = Twist()
        cmd.linear  = Vector3(x=0.0, y=0.0, z=0.0)
        cmd.angular = Vector3(x=0.0, y=0.0, z=0.0)
        self.publisher.publish(cmd)

    def _draw_debug(self, roi: np.ndarray, red_mask: np.ndarray, red_px: int) -> None:
        debug = roi.copy()
        debug[red_mask > 0] = (0, 0, 255)

        label = "SCHRANKE UNTEN" if red_px >= RED_PIXEL_THRESHOLD else "frei"
        color = (0, 0, 255) if red_px >= RED_PIXEL_THRESHOLD else (0, 255, 0)
        cv2.putText(
            debug, f"{label}  R:{red_px}", (5, 20),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2
        )

        cv2.imshow("Barrier Detection", debug)
        cv2.waitKey(1)

    def _image_callback(self, msg: Image) -> None:
        try:
            self.cv_image = self.cv_bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.node.get_logger().error(f"[BarrierDetection] Bildfehler: {e}")
