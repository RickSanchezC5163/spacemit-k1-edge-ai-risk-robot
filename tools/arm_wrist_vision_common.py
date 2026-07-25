"""Shared lazy-loaded camera and detector helpers for wrist-camera tools."""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any


def open_camera(camera: dict[str, Any]):
    import cv2

    device = camera["device"]
    capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, int(camera["width"]))
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, int(camera["height"]))
    capture.set(cv2.CAP_PROP_FPS, int(camera["fps"]))
    fourcc = str(camera.get("fourcc") or "")
    if len(fourcc) == 4:
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    if not capture.isOpened():
        raise RuntimeError(f"cannot open wrist camera {device}")
    return capture


class HsvDetector:
    def __init__(self, config: dict[str, Any]) -> None:
        self.config = config

    def detect(self, frame: Any) -> list[dict[str, Any]]:
        import cv2
        import numpy as np

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower = np.asarray(self.config["hsv_lower"], dtype=np.uint8)
        upper = np.asarray(self.config["hsv_upper"], dtype=np.uint8)
        mask = cv2.inRange(hsv, lower, upper)
        kernel = np.ones((3, 3), dtype=np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        detections = []
        for contour in contours:
            area = float(cv2.contourArea(contour))
            if area < float(self.config.get("hsv_min_area_px", 300)):
                continue
            x, y, width, height = cv2.boundingRect(contour)
            detections.append(
                {
                    "class_name": str(self.config.get("target_class", "blockage")),
                    "confidence": 1.0,
                    "bbox_xywh": [x, y, width, height],
                    "area_px": area,
                }
            )
        return sorted(detections, key=lambda item: float(item["area_px"]), reverse=True)


class YoloDetector:
    def __init__(self, config: dict[str, Any], root: Path) -> None:
        import onnxruntime as ort

        if str(config.get("provider", "cpu")) in ("auto", "cuda") and hasattr(ort, "preload_dlls"):
            ort.preload_dlls()

        from tools.run_k1_d435_yolo_realtime_display import (
            resolve_model_input_size,
            select_ort_providers,
        )

        model = Path(str(config["model"]))
        if not model.is_absolute():
            model = root / model
        provider_mode = str(config.get("provider", "cpu"))
        providers = select_ort_providers(provider_mode)
        self.session = ort.InferenceSession(str(model), providers=providers)
        self.active_providers = self.session.get_providers()
        self.last_latency_ms: float | None = None
        self.input_name = self.session.get_inputs()[0].name
        self.output_name = self.session.get_outputs()[0].name
        self.args = argparse.Namespace(
            model_input_size_hw=resolve_model_input_size(
                self.session, int(config.get("imgsz", 640))
            ),
            conf=float(config.get("inference_confidence_floor", 0.15)),
            iou=float(config.get("iou", 0.45)),
            max_det=int(config.get("max_det", 10)),
        )

    def detect(self, frame: Any) -> list[dict[str, Any]]:
        from tools.run_k1_d435_yolo_realtime_display import run_inference

        detections, self.last_latency_ms = run_inference(
            self.session, self.input_name, self.output_name, frame, self.args
        )
        return detections


def make_detector(config: dict[str, Any], root: Path):
    mode = str(config.get("mode", "yolo")).lower()
    if mode == "hsv":
        return HsvDetector(config)
    if mode == "yolo":
        return YoloDetector(config, root)
    raise ValueError(f"unsupported detector mode: {mode}")


def select_target_detection(
    detections: list[dict[str, Any]], detector_config: dict[str, Any]
) -> tuple[dict[str, Any] | None, str]:
    target_class = str(detector_config.get("target_class", "blockage"))
    confidence = float(detector_config.get("confidence_min", 0.6))
    matches = [
        item
        for item in detections
        if str(item.get("class_name")) == target_class
        and float(item.get("confidence", 0.0)) >= confidence
    ]
    if not matches:
        return None, "target_not_detected"
    if detector_config.get("require_single_detection", True) and len(matches) != 1:
        return None, f"multiple_targets:{len(matches)}"
    return max(matches, key=lambda item: float(item.get("confidence", 0.0))), "accepted"
