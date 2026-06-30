"""Hailo-8L YOLOv8n detector for button / valve_body / valve_handle.

Ported as-is from robot_pipeline/hailo_detector.py. Runs the .hef compiled
model through HailoRT and does the post-processing the chip doesn't do
(DFL decoding + sigmoid + NMS) here in numpy.

BBox/Detection/DetectionResult intentionally don't import anything from an
ultralytics-based detector module: that would pull in torch, which is too
heavy for the Pi. RobotDetector keeps the same class name/interface an
ultralytics-based detector would have, so callers (tasks/motion_sequences.py)
don't need to know which backend is in use.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Optional

import cv2
import numpy as np

from hailo_platform import (
    HEF,
    VDevice,
    InputVStreamParams,
    OutputVStreamParams,
    InferVStreams,
    FormatType,
)


CLASS_NAMES = {0: "button", 1: "valve_body", 2: "valve_handle"}
CLASS_COLORS = {0: (0, 255, 0), 1: (255, 120, 0), 2: (0, 0, 255)}
CONF_THRESH = 0.5

STRIDES = [8, 16, 32]
REG_MAX = 16
NUM_CLASSES = 3
# Confirmed via `hailortcli parse-hef` - (box, cls, stride) vstream names per scale.
SCALE_OUTPUTS = [
    ("robot_detect/conv41", "robot_detect/conv42", 8),
    ("robot_detect/conv52", "robot_detect/conv53", 16),
    ("robot_detect/conv62", "robot_detect/conv63", 32),
]


@dataclass
class BBox:
    x_min: int
    y_min: int
    x_max: int
    y_max: int

    @property
    def cx(self) -> int:
        return (self.x_min + self.x_max) // 2

    @property
    def cy(self) -> int:
        return (self.y_min + self.y_max) // 2

    @property
    def width(self) -> int:
        return self.x_max - self.x_min

    @property
    def height(self) -> int:
        return self.y_max - self.y_min

    @property
    def area(self) -> int:
        return self.width * self.height

    def to_dict(self) -> dict:
        return {
            "x_min": self.x_min, "y_min": self.y_min,
            "x_max": self.x_max, "y_max": self.y_max,
            "cx": self.cx, "cy": self.cy,
            "width": self.width, "height": self.height,
        }


@dataclass
class Detection:
    class_id: int
    class_name: str
    confidence: float
    bbox: BBox
    angle_deg: Optional[float] = None

    def to_dict(self) -> dict:
        return {
            "class_id": self.class_id,
            "class_name": self.class_name,
            "confidence": round(self.confidence, 4),
            "bbox": self.bbox.to_dict(),
            "angle_deg": self.angle_deg,
        }


@dataclass
class DetectionResult:
    detections: list = field(default_factory=list)
    frame_shape: tuple = (0, 0)
    inference_ms: float = 0.0

    @property
    def buttons(self) -> list:
        return [d for d in self.detections if d.class_id == 0]

    @property
    def valve_bodies(self) -> list:
        return [d for d in self.detections if d.class_id == 1]

    @property
    def valve_handles(self) -> list:
        return [d for d in self.detections if d.class_id == 2]

    def best(self, class_id: int) -> Optional[Detection]:
        candidates = [d for d in self.detections if d.class_id == class_id]
        return max(candidates, key=lambda d: d.confidence) if candidates else None

    def best_button(self) -> Optional[Detection]:
        return self.best(0)

    def best_valve_handle(self) -> Optional[Detection]:
        return self.best(2)

    def to_dict(self) -> dict:
        return {
            "frame_shape": self.frame_shape,
            "inference_ms": round(self.inference_ms, 2),
            "count": len(self.detections),
            "detections": [d.to_dict() for d in self.detections],
        }


def _letterbox(img: np.ndarray, size: int = 640, color=(114, 114, 114)):
    h, w = img.shape[:2]
    scale = min(size / h, size / w)
    nh, nw = int(round(h * scale)), int(round(w * scale))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((size, size, 3), color, dtype=np.uint8)
    top, left = (size - nh) // 2, (size - nw) // 2
    canvas[top:top + nh, left:left + nw] = resized
    return canvas, scale, left, top


def _softmax(x: np.ndarray, axis: int) -> np.ndarray:
    e = np.exp(x - np.max(x, axis=axis, keepdims=True))
    return e / np.sum(e, axis=axis, keepdims=True)


def _decode_scale(box_out: np.ndarray, cls_out: np.ndarray, stride: int):
    h, w, _ = box_out.shape
    box = box_out.reshape(h, w, 4, REG_MAX).astype(np.float32)
    probs = _softmax(box, axis=-1)
    bins = np.arange(REG_MAX, dtype=np.float32)
    dist = probs @ bins

    yv, xv = np.meshgrid(np.arange(h), np.arange(w), indexing="ij")
    anchor_x = (xv + 0.5) * stride
    anchor_y = (yv + 0.5) * stride

    x1 = anchor_x - dist[..., 0] * stride
    y1 = anchor_y - dist[..., 1] * stride
    x2 = anchor_x + dist[..., 2] * stride
    y2 = anchor_y + dist[..., 3] * stride
    boxes = np.stack([x1, y1, x2, y2], axis=-1).reshape(-1, 4)

    scores = 1 / (1 + np.exp(-cls_out.astype(np.float32)))
    scores = scores.reshape(-1, NUM_CLASSES)
    return boxes, scores


def _nms(boxes: np.ndarray, scores: np.ndarray, iou_threshold: float):
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = (x2 - x1) * (y2 - y1)
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(i)
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        inter = np.maximum(0, xx2 - xx1) * np.maximum(0, yy2 - yy1)
        iou = inter / (areas[i] + areas[order[1:]] - inter)
        order = order[1:][iou <= iou_threshold]
    return keep


def _postprocess(outputs: dict, conf_threshold: float, iou_threshold: float):
    all_boxes, all_scores = [], []
    for box_name, cls_name, stride in SCALE_OUTPUTS:
        b, s = _decode_scale(outputs[box_name][0], outputs[cls_name][0], stride)
        all_boxes.append(b)
        all_scores.append(s)

    boxes = np.concatenate(all_boxes, axis=0)
    scores = np.concatenate(all_scores, axis=0)

    class_ids = np.argmax(scores, axis=1)
    confidences = scores[np.arange(len(scores)), class_ids]
    mask = confidences >= conf_threshold
    boxes, confidences, class_ids = boxes[mask], confidences[mask], class_ids[mask]

    final = []
    for c in np.unique(class_ids):
        idx = np.where(class_ids == c)[0]
        keep = _nms(boxes[idx], confidences[idx], iou_threshold)
        for k in keep:
            final.append((boxes[idx][k], confidences[idx][k], c))
    return final


class RobotDetector:
    """
    Usage:
        detector = RobotDetector('robot_detect.hef')
        result = detector.detect(frame)
        target = result.best_valve_handle()

    model_path is a .hef path, not .pt. device is accepted for interface
    compatibility and ignored (Hailo always runs on the Hailo-8L chip).
    """

    def __init__(
        self,
        model_path: str = "robot_detect.hef",
        conf: float = CONF_THRESH,
        iou: float = 0.45,
        device: str = "0",
        img_size: int = 640,
    ):
        self.conf = conf
        self.iou = iou
        self.img_size = img_size

        self.hef = HEF(str(model_path))
        self.vdevice = VDevice()
        self.network_group = self.vdevice.configure(self.hef)[0]
        self.input_info = self.hef.get_input_vstream_infos()[0]

        input_params = InputVStreamParams.make(self.network_group, format_type=FormatType.UINT8)
        output_params = OutputVStreamParams.make(self.network_group, format_type=FormatType.FLOAT32)

        self._pipeline_cm = InferVStreams(self.network_group, input_params, output_params)
        self.pipeline = self._pipeline_cm.__enter__()
        self._activate_cm = self.network_group.activate()
        self._activate_cm.__enter__()

        print(f"[INFO] Hailo model loaded: {model_path}")

    def close(self) -> None:
        self._activate_cm.__exit__(None, None, None)
        self._pipeline_cm.__exit__(None, None, None)

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def detect(self, frame: np.ndarray) -> DetectionResult:
        t0 = time.perf_counter()
        h, w = frame.shape[:2]

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        img, scale, pad_x, pad_y = _letterbox(rgb, self.img_size)

        outputs = self.pipeline.infer({self.input_info.name: img[None, ...]})
        raw_dets = _postprocess(outputs, self.conf, self.iou)
        elapsed_ms = (time.perf_counter() - t0) * 1000

        detections = []
        for box, conf, cls_id in raw_dets:
            x1, y1, x2, y2 = box
            x1, x2 = (x1 - pad_x) / scale, (x2 - pad_x) / scale
            y1, y2 = (y1 - pad_y) / scale, (y2 - pad_y) / scale
            bbox = BBox(x_min=int(x1), y_min=int(y1), x_max=int(x2), y_max=int(y2))

            angle = None
            if int(cls_id) == 2:
                angle = self._estimate_handle_angle(frame, bbox)

            detections.append(Detection(
                class_id=int(cls_id),
                class_name=CLASS_NAMES.get(int(cls_id), f"class_{cls_id}"),
                confidence=float(conf),
                bbox=bbox,
                angle_deg=angle,
            ))

        return DetectionResult(detections=detections, frame_shape=(h, w), inference_ms=elapsed_ms)

    def _estimate_handle_angle(self, frame: np.ndarray, bbox: BBox) -> float:
        roi = frame[bbox.y_min:bbox.y_max, bbox.x_min:bbox.x_max]
        if roi.size == 0:
            return 0.0

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 50, 150)
        lines = cv2.HoughLines(edges, 1, np.pi / 180, threshold=20)

        if lines is not None and len(lines) > 0:
            angles = [np.degrees(line[0][1]) - 90 for line in lines[:5]]
            return round(float(np.median(angles)), 2)

        _, binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            largest = max(contours, key=cv2.contourArea)
            if len(largest) >= 5:
                _, _, angle = cv2.minAreaRect(largest)
                return round(float(angle), 2)

        return 90.0 if bbox.height > bbox.width else 0.0

    def visualize(
        self,
        frame: np.ndarray,
        result: DetectionResult,
        show_angle: bool = True,
        show_center: bool = True,
        show_info: bool = True,
    ) -> np.ndarray:
        vis = frame.copy()
        h, w = vis.shape[:2]

        for det in result.detections:
            b = det.bbox
            color = CLASS_COLORS.get(det.class_id, (200, 200, 200))
            thickness = 3 if det.class_id == 2 else 2
            cv2.rectangle(vis, (b.x_min, b.y_min), (b.x_max, b.y_max), color, thickness)

            label = f"{det.class_name} {det.confidence:.2f}"
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
            label_y = max(b.y_min - 5, th + 5)
            cv2.rectangle(vis, (b.x_min, label_y - th - 4), (b.x_min + tw + 4, label_y + 2), color, -1)
            cv2.putText(vis, label, (b.x_min + 2, label_y - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)

            if show_center:
                cv2.circle(vis, (b.cx, b.cy), 5, color, -1)
                cv2.circle(vis, (b.cx, b.cy), 8, (255, 255, 255), 1)

            if show_angle and det.class_id == 2 and det.angle_deg is not None:
                angle_rad = np.radians(det.angle_deg)
                length = max(b.width, b.height) // 2
                ex = int(b.cx + length * np.cos(angle_rad))
                ey = int(b.cy + length * np.sin(angle_rad))
                cv2.arrowedLine(vis, (b.cx, b.cy), (ex, ey), (0, 255, 255), 2, tipLength=0.3)
                cv2.putText(vis, f"{det.angle_deg:.1f}deg", (b.x_min, b.y_max + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        if show_info:
            panel_h = 90
            overlay = vis.copy()
            cv2.rectangle(overlay, (0, 0), (310, panel_h), (15, 15, 15), -1)
            cv2.addWeighted(overlay, 0.75, vis, 0.25, 0, vis)

            cv2.putText(vis, f"FPS: {1000/max(result.inference_ms,1):.1f}  ({result.inference_ms:.1f}ms)", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)
            cv2.putText(vis, f"Detected: {len(result.detections)} objects", (8, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)

            summary_parts = []
            if result.buttons: summary_parts.append(f"BTN:{len(result.buttons)}")
            if result.valve_bodies: summary_parts.append(f"VLV:{len(result.valve_bodies)}")
            if result.valve_handles: summary_parts.append(f"HDL:{len(result.valve_handles)}")
            cv2.putText(vis, "  ".join(summary_parts) if summary_parts else "No target", (8, 66), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 220, 100) if summary_parts else (100, 100, 100), 1)

            cv2.line(vis, (w // 2 - 20, h // 2), (w // 2 + 20, h // 2), (80, 80, 80), 1)
            cv2.line(vis, (w // 2, h // 2 - 20), (w // 2, h // 2 + 20), (80, 80, 80), 1)

        return vis
