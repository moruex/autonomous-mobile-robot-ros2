"""OpenCV visualization utilities for YOLO11n + ByteTrack outputs."""

from typing import Iterable, Optional, Tuple

import cv2
import numpy as np

from robot_perception.perception_engine import TrackedObject


def _color_for_id(track_id: str, class_id: int) -> Tuple[int, int, int]:
    """Generate a deterministic high-contrast BGR color per track ID or class."""
    key = track_id if track_id else f"cls_{class_id}"
    h = 2166136261
    for ch in key:
        h = ((h ^ ord(ch)) * 16777619) & 0xFFFFFFFF
    r = 60 + (h & 0xBF)
    g = 60 + ((h >> 8) & 0xBF)
    b = 60 + ((h >> 16) & 0xBF)
    return (int(b), int(g), int(r))


def draw_tracked_objects(
    bgr_image: np.ndarray,
    tracked_objects: Iterable[TrackedObject],
    pipeline_fps: Optional[float] = None,
) -> np.ndarray:
    """Draw bounding boxes, class names, confidence scores, and tracking IDs onto a BGR copy."""
    canvas = bgr_image.copy()
    img_h, img_w = canvas.shape[:2]
    count = 0

    for obj in tracked_objects:
        count += 1
        color = _color_for_id(obj.track_id, obj.class_id)
        x1 = max(0, min(img_w - 1, int(round(obj.x1))))
        y1 = max(0, min(img_h - 1, int(round(obj.y1))))
        x2 = max(0, min(img_w - 1, int(round(obj.x2))))
        y2 = max(0, min(img_h - 1, int(round(obj.y2))))

        cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 2)

        id_prefix = f"ID:{obj.track_id} " if obj.track_id else ""
        label = f"{id_prefix}{obj.class_name} {obj.confidence:.2f}"
        (tw, th), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)

        text_y = y1 - 6
        box_top = y1 - th - baseline - 8
        if box_top < 0:
            box_top = y1
            text_y = y1 + th + 4
        box_right = min(img_w, x1 + tw + 8)
        box_bottom = min(img_h, box_top + th + baseline + 8)

        cv2.rectangle(canvas, (x1, box_top), (box_right, box_bottom), color, -1)
        cv2.putText(
            canvas,
            label,
            (x1 + 4, text_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )

    hud = f"Objs: {count}" if pipeline_fps is None else f"Objs: {count} | {pipeline_fps:.1f} FPS"
    cv2.putText(
        canvas,
        hud,
        (8, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (0, 255, 0),
        2,
        cv2.LINE_AA,
    )
    return canvas
