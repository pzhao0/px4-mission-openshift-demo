"""Score the newest distinct camera frame on the mission CPU."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
import time
from pathlib import Path

import cv2
import numpy as np
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String

from model_release import ModelRelease
from stop_sign import StopSignDetector, inspection_point
from mission_demo.msg import SurveyObservation


class SurveyDetector(Node):
    def __init__(self, worker):
        super().__init__("survey_detector")
        self.models = ModelRelease(Path("/survey-models"), Path(os.environ["SURVEY_MODEL_SELECTION"]),
                                   StopSignDetector, worker)
        self.last_frame = None
        self.next_refresh = 0
        self.intrinsics = None
        self.model_status = self.create_publisher(String, "/mission/survey_model", 1)
        self.bridge = CvBridge()
        self.worker = worker
        self.job = None
        self.latest = None
        self.last_seen = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.create_publisher(SurveyObservation, "/mission/survey_observation", qos)
        self.preview = self.create_publisher(CompressedImage, "/mission/survey_preview", 5)
        self.camera = self.create_subscription(Image, "/camera", self.receive, qos)
        self.create_subscription(CameraInfo, "/camera_info", self.camera_info, qos)
        self.create_timer(0.01, self.poll)

    def camera_info(self, info):
        if info.k[0] > 0 and info.k[4] > 0:
            self.intrinsics = np.array(info.k, dtype=np.float64).reshape(3, 3)

    def receive(self, image):
        stamp = image.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if ns > self.last_seen:
            self.last_seen = ns
            self.latest = image

    def score(self, image):
        frame = self.bridge.imgmsg_to_cv2(image, "bgr8")
        score, box = self.models.detector.detect(frame)
        pose = inspection_point(frame, box, self.intrinsics)
        decision = SurveyObservation(stamp=image.header.stamp, model_sha256=self.models.digest, confidence=score,
                                     sign_detected=box is not None, face_valid=pose is not None)
        if pose is not None:
            decision.box_midpoint_on_sign_m = pose
        if box is not None:
            h, w = frame.shape[:2]
            decision.box_offset = [((box[0]+box[2])/w - 1)/2, ((box[1]+box[3])/h - 1)/2]
        return decision, frame, box, score, image.header

    def publish_preview(self, frame, box, score, header):
        height, width = frame.shape[:2]
        canvas = frame.copy()
        cv2.drawMarker(canvas, (width // 2, height // 2), (255, 255, 255),
                       cv2.MARKER_CROSS, 11, 1, cv2.LINE_AA)
        if box is not None:
            x1, y1, x2, y2 = box
            color = (121, 245, 167)
            cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 2)
            midpoint = (round((x1 + x2) / 2), round((y1 + y2) / 2))
            cv2.circle(canvas, midpoint, 3, color, 1, cv2.LINE_AA)
            x = max(0, min(x1, width - 120))
            y = y1 - 4 if y1 >= 18 else min(height - 4, y2 + 16)
            label = f"stop sign {score:.2f}"
            cv2.putText(canvas, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, .48, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(canvas, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, .48, color, 1, cv2.LINE_AA)
        msg = self.bridge.cv2_to_compressed_imgmsg(canvas, dst_format="jpg")
        msg.header = header
        self.preview.publish(msg)

    def poll(self):
        if self.job is not None:
            if not self.job.done():
                return
            try:
                decision, frame, box, score, header = self.job.result()
                self.publisher.publish(decision)
                self.models.frame_scored(decision.model_sha256)
                self.last_frame = frame
                if self.preview.get_subscription_count():
                    self.publish_preview(frame, box, score, header)
            except Exception as exc:
                self.get_logger().error(f"Survey inference failed: {exc}", throttle_duration_sec=5)
            self.job = None
        now = time.monotonic()
        if now >= self.next_refresh:
            if self.models.detector is None and self.latest is not None:
                # Before the first activation there are no scored frames to use for validation.
                self.last_frame = self.bridge.imgmsg_to_cv2(self.latest, "bgr8")
                self.latest = None
            self.models.refresh(self.last_frame)
            self.model_status.publish(String(data=json.dumps(self.models.status())))
            self.next_refresh = now + 0.5
        if self.models.detector is not None and self.latest is not None:
            self.job = self.worker.submit(self.score, self.latest)
            self.latest = None


def main():
    rclpy.init()
    try:
        with ThreadPoolExecutor(max_workers=2) as worker:
            node = SurveyDetector(worker)
            try:
                rclpy.spin(node)
            except KeyboardInterrupt:
                pass
            finally:
                node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
