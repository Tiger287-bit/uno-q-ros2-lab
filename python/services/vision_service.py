"""
@description : UNO Q视觉物体识别服务
             : Arduino官方Video Object Detection Brick
             : 检测结果缓存、过期清理及置信度调整
"""

import logging
import math
import cv2
import time

from pathlib import Path
from threading import Lock

from arduino.app_peripherals.camera import Camera

from arduino.app_bricks.video_objectdetection import (
    VideoObjectDetection
)


logger = logging.getLogger(__name__)


CAMERA_WIDTH = 1280
CAMERA_HEIGHT = 720

CAMERA_FPS = 10

DEFAULT_CONFIDENCE = 0.5

RESULT_TIMEOUT_S = 2.5


class VisionService:

    def __init__(self, camera_device):
        """
        @description : 初始化摄像头和物体检测Brick
        @param camera_device : V4L2摄像头设备路径
        """

        self.lock = Lock()

        self.threshold_lock = Lock()

        self.camera_device = camera_device

        self.confidence = DEFAULT_CONFIDENCE

        self.results = []

        self.sequence = 0

        self.last_detection_at = None

        self.error = None

        self.detector = None

        try:

            self.camera = Camera(
                camera_device,
                resolution=(
                    CAMERA_WIDTH,
                    CAMERA_HEIGHT
                ),
                fps=CAMERA_FPS,

                # 摄像头画面顺时针旋转90度。
                adjustments=lambda frame: cv2.rotate(
                    frame,
                    cv2.ROTATE_90_CLOCKWISE
                )
            )

            self.detector = VideoObjectDetection(
                camera=self.camera,
                confidence=DEFAULT_CONFIDENCE,
                debounce_sec=0.0,
                camera_preview=False
            )

            # 使用普通函数作为官方Brick回调，
            # 兼容对回调类型存在严格检查的版本。
            def on_detections(detections):

                self.update_detections(detections)

            self.detector.on_detect_all(
                on_detections
            )

            logger.info(
                "Vision initialized: %s",
                camera_device
            )

        except Exception as error:

            self.detector = None

            self.error = str(error)

            logger.exception(
                "Vision initialization failed"
            )

    def update_detections(self, detections):
        """
        @description : 更新最近一帧物体识别结果
        @param detections : 官方Brick检测结果字典
        """

        if not isinstance(detections, dict):

            return

        results = []

        # 兼容新版检测框结构及旧版置信度结构。
        for label, values in detections.items():

            if not isinstance(label, str):

                continue

            if not isinstance(values, (list, tuple)):

                values = [values]

            for item in values:

                if isinstance(item, dict):

                    confidence = item.get("confidence")

                    bbox = item.get(
                        "bounding_box_xyxy"
                    )

                else:

                    confidence = item

                    bbox = None

                if (
                    type(confidence) not in (int, float)
                    or not math.isfinite(confidence)
                    or not 0 <= confidence <= 1
                ):

                    continue

                if not (
                    isinstance(bbox, (list, tuple))
                    and len(bbox) == 4
                    and all(
                        type(v) in (int, float)
                        and math.isfinite(v)
                        for v in bbox
                    )
                ):

                    bbox = None

                results.append({
                    "label": label,
                    "confidence": round(
                        float(confidence), 4
                    ),
                    "bbox": (
                        list(bbox)
                        if bbox is not None
                        else None
                    )
                })

        results.sort(
            key=lambda item: item["confidence"],
            reverse=True
        )

        with self.lock:

            self.results = results[:100]

            self.sequence += 1

            self.last_detection_at = time.monotonic()

    def status(self):
        """
        @description : 返回视觉服务及实时识别结果
        @return : JSON兼容的状态字典
        """

        try:
            node = Path(self.camera_device).resolve(strict=True)
            camera_device_node = str(node) if node.is_char_device() else None
        except (OSError, RuntimeError):
            camera_device_node = None

        with self.lock:

            age = (
                time.monotonic() - self.last_detection_at
                if self.last_detection_at is not None
                else None
            )

            fresh = (
                age is not None
                and age <= RESULT_TIMEOUT_S
            )

            results = [
                dict(item)
                for item in self.results
                if item["confidence"] >= self.confidence
            ] if fresh else []

            phase = (
                "error"
                if self.error
                else "detected"
                if results
                else "waiting"
            )

            return {
                "success": True,
                "initialized": (
                    self.detector is not None
                ),
                "phase": phase,
                "error": self.error,
                "camera_device": self.camera_device,
                "camera_device_node": camera_device_node,
                "resolution": [
                    CAMERA_WIDTH,
                    CAMERA_HEIGHT
                ],
                "requested_fps": CAMERA_FPS,
                "confidence": self.confidence,
                "sequence": self.sequence,
                "last_detection_age_s": (
                    round(age, 3)
                    if age is not None
                    else None
                ),
                "fresh": fresh,
                "count": len(results),
                "detections": results,
                "preview_port": 4912
            }

    def set_confidence(self, payload):
        """
        @description : 请求更新模型置信度阈值
        @param payload : confidence字段，范围0.1至0.95
        @return : 参数更新结果
        """

        if not isinstance(payload, dict):

            return {
                "success": False,
                "message": "Invalid request"
            }

        value = payload.get("confidence")

        if (
            type(value) not in (int, float)
            or not math.isfinite(value)
            or not 0.1 <= value <= 0.95
        ):

            return {
                "success": False,
                "message": "置信度必须在0.1至0.95之间"
            }

        if self.detector is None:

            return {
                "success": False,
                "message": "视觉检测器尚未初始化"
            }

        if not self.threshold_lock.acquire(
            blocking=False
        ):

            return {
                "success": False,
                "message": "正在更新置信度"
            }

        try:

            self.detector.override_threshold(
                float(value)
            )

            with self.lock:

                self.confidence = float(value)

                # 避免参数修改后继续显示旧结果。
                self.results = []

            return {
                "success": True,
                "confidence": float(value),
                "message": "已提交模型阈值更新请求"
            }

        except Exception as error:

            return {
                "success": False,
                "message": str(error)
            }

        finally:

            self.threshold_lock.release()
