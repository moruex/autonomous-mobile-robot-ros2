"""ByteTrack configuration management and ROS 2 Detection2DArray conversion."""

import os
from pathlib import Path
from typing import Iterable, Set

from std_msgs.msg import Header
import ultralytics
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from robot_perception.perception_engine import TrackedObject


def resolve_tracker_config(tracker_cfg: str) -> str:
    """Resolve tracker YAML config path (built-in Ultralytics name or explicit file)."""
    cfg = (tracker_cfg or "bytetrack.yaml").strip()
    expanded = Path(os.path.expanduser(cfg))
    if expanded.is_file():
        return str(expanded)

    builtin_dir = Path(ultralytics.__file__).parent / "cfg" / "trackers"
    builtin = builtin_dir / cfg
    if builtin.is_file():
        return cfg

    raise FileNotFoundError(
        f"Tracker config '{cfg}' not found at '{expanded}' or '{builtin}'."
    )


class ByteTrackManager:
    """Tracks multi-frame ByteTrack statistics and encodes ROS Detection2DArray messages."""

    def __init__(self, tracker_cfg: str = "bytetrack.yaml") -> None:
        self.tracker_cfg = resolve_tracker_config(tracker_cfg)
        self.total_frames = 0
        self.total_detections = 0
        self.unique_track_ids: Set[str] = set()

    def to_detection2d_array(
        self, tracked_objects: Iterable[TrackedObject], source_header: Header
    ) -> Detection2DArray:
        """Convert tracked pixel-space detections into a vision_msgs/Detection2DArray."""
        msg = Detection2DArray()
        msg.header.stamp = source_header.stamp
        msg.header.frame_id = source_header.frame_id

        self.total_frames += 1
        for obj in tracked_objects:
            det = Detection2D()
            det.header.stamp = source_header.stamp
            det.header.frame_id = source_header.frame_id
            det.id = obj.track_id

            det.bbox.center.position.x = float(obj.cx)
            det.bbox.center.position.y = float(obj.cy)
            det.bbox.center.theta = 0.0
            det.bbox.size_x = float(obj.width)
            det.bbox.size_y = float(obj.height)

            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = obj.class_name
            hyp.hypothesis.score = float(obj.confidence)
            det.results.append(hyp)

            msg.detections.append(det)
            self.total_detections += 1
            if obj.track_id:
                self.unique_track_ids.add(obj.track_id)

        return msg
