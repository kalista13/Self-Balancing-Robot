"""Find a bright green target and provide a detector-independent observation."""

import sys
import threading
import time

import cv2
import numpy as np


class GreenTargetDetector:
    def __init__(self, lower=(40, 100, 90), upper=(85, 255, 255), min_area=300):
        self.lower = np.array(lower, dtype=np.uint8)
        self.upper = np.array(upper, dtype=np.uint8)
        self.min_area = min_area
        self.kernel = np.ones((5, 5), dtype=np.uint8)

    def detect(self, frame):
        """Return target geometry in pixels for an unmirrored BGR frame."""
        height, width = frame.shape[:2]
        result = dict(detected=False, center_x=0, center_y=0, width=0, height=0,
                      frame_width=width, frame_height=height)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower, self.upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        target = max(contours, key=cv2.contourArea, default=None)
        if target is not None and cv2.contourArea(target) >= self.min_area:
            x, y, w, h = cv2.boundingRect(target)
            result.update(detected=True, center_x=x + w / 2, center_y=y + h / 2,
                          width=w, height=h)
        return result


def camera_authorized(stop, publish):
    """Request macOS permission without asking OpenCV to run a UI loop."""
    if sys.platform != "darwin":
        return True
    import AVFoundation as av

    status = av.AVCaptureDevice.authorizationStatusForMediaType_(av.AVMediaTypeVideo)
    if status == av.AVAuthorizationStatusNotDetermined:
        completed = threading.Event()
        publish(None, "Waiting for macOS Camera permission…")
        av.AVCaptureDevice.requestAccessForMediaType_completionHandler_(
            av.AVMediaTypeVideo, lambda granted: completed.set()
        )
        while not completed.wait(0.1):
            if stop.is_set():
                return False
        status = av.AVCaptureDevice.authorizationStatusForMediaType_(av.AVMediaTypeVideo)
    return status == av.AVAuthorizationStatusAuthorized


def camera_frames(stop, publish, source=0):
    """Capture and process frames on a worker thread, publishing only the latest."""
    if isinstance(source, int) and not camera_authorized(stop, publish):
        if not stop.is_set():
            publish(None, "Camera permission denied. Check macOS Privacy & Security → Camera.")
        return
    if stop.is_set():
        return
    detector = GreenTargetDetector()
    if isinstance(source, str):
        while not stop.is_set():
            error = read_camera(stop, publish, source, detector)
            if stop.is_set():
                return
            publish(None, f"{error} Reconnecting to the Pi camera…")
            stop.wait(1)
    else:
        error = read_camera(stop, publish, source, detector)
        if error and not stop.is_set():
            publish(None, error)


def read_camera(stop, publish, source, detector):
    if isinstance(source, str):
        camera = cv2.VideoCapture(source, cv2.CAP_FFMPEG, [
            cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 2000,
            cv2.CAP_PROP_READ_TIMEOUT_MSEC, 2000,
        ])
    else:
        camera = cv2.VideoCapture(source)
    try:
        if not camera.isOpened():
            return "Camera unavailable."
        while not stop.is_set():
            ok, frame = camera.read()
            captured = time.monotonic()
            if not ok:
                return "Camera stopped delivering frames."
            height, width = frame.shape[:2]
            if width > 480:
                frame = cv2.resize(frame, (480, round(480 * height / width)),
                                   interpolation=cv2.INTER_AREA)
            target = detector.detect(frame)
            mid = (target["frame_width"] // 2, target["frame_height"] // 2)
            cv2.drawMarker(frame, mid, (255, 255, 255), cv2.MARKER_CROSS, 18, 2)
            if target["detected"]:
                cx, cy = target["center_x"], target["center_y"]
                w, h = target["width"], target["height"]
                cv2.rectangle(frame, (int(cx - w / 2), int(cy - h / 2)),
                              (int(cx + w / 2), int(cy + h / 2)), (0, 255, 0), 2)
                cv2.circle(frame, (int(cx), int(cy)), 4, (0, 255, 0), -1)
            # Tk can display PPM directly, without another imaging dependency.
            _, preview = cv2.imencode(".ppm", frame)
            publish((captured, target, preview.tobytes()), None)
    finally:
        camera.release()
