"""ROS 2 latest-frame YOLO11n + ByteTrack perception node."""

import threading
import time
from typing import Optional

from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray

from robot_perception.perception_engine import PerceptionEngine
from robot_perception.tracker import ByteTrackManager
from robot_perception.visualization import draw_tracked_objects


class DetectorNode(Node):
    """Subscribes to RGB camera frames with depth=1 and runs latest-frame YOLO+ByteTrack."""

    def __init__(self) -> None:
        super().__init__("detector_node")
        self._declare_parameters()
        cfg = self._read_parameters()

        self._bridge = CvBridge()
        self._publish_debug_image = cfg["publish_debug_image"]
        self._stats_interval = cfg["stats_log_interval_sec"]
        self._timeout_warn = cfg["frame_timeout_warn_sec"]

        self._engine = PerceptionEngine(
            model_path=cfg["model_path"],
            device=cfg["device"],
            imgsz=cfg["imgsz"],
            half=cfg["half"],
            conf=cfg["conf"],
            iou=cfg["iou"],
            max_det=cfg["max_det"],
            warn_fn=self.get_logger().warn,
            info_fn=self.get_logger().info,
        )
        self._tracker = ByteTrackManager(tracker_cfg=cfg["tracker"])
        self._engine.warmup()

        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        det_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        debug_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._det_pub = self.create_publisher(Detection2DArray, cfg["detection_topic"], det_qos)
        self._debug_pub = (
            self.create_publisher(Image, cfg["debug_image_topic"], debug_qos)
            if self._publish_debug_image
            else None
        )
        self._img_sub = self.create_subscription(
            Image, cfg["image_topic"], self._image_callback, sub_qos
        )

        # Latest-frame buffer protected by lock
        self._frame_lock = threading.Lock()
        self._frame_event = threading.Event()
        self._stop_event = threading.Event()
        self._pending_msg: Optional[Image] = None
        self._pending_rx_wall: float = 0.0
        self._last_rx_wall: float = time.monotonic()
        self._warned_no_frames: bool = False

        # Runtime statistics
        self._received_frames = 0
        self._processed_frames = 0
        self._dropped_frames = 0
        self._sum_inf_ms = 0.0
        self._sum_pipe_ms = 0.0
        self._sum_e2e_wall_ms = 0.0
        self._last_stats_wall = time.monotonic()
        self._last_stats_proc = 0
        self._current_fps = 0.0

        self._worker_thread = threading.Thread(
            target=self._worker_loop, name="yolo_bytetrack_worker", daemon=True
        )
        self._worker_thread.start()
        self._watchdog_timer = self.create_timer(1.0, self._check_stream_health)

        self.get_logger().info(
            f"Perception node ready: sub='{cfg['image_topic']}', "
            f"pub='{cfg['detection_topic']}', debug='{cfg['debug_image_topic']}' "
            f"(enabled={self._publish_debug_image}), tracker='{self._tracker.tracker_cfg}'"
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter("model_path", "yolo11n.pt")
        self.declare_parameter("device", "cuda")
        self.declare_parameter("imgsz", 480)
        self.declare_parameter("half", True)
        self.declare_parameter("conf", 0.35)
        self.declare_parameter("iou", 0.45)
        self.declare_parameter("max_det", 50)
        self.declare_parameter("tracker", "bytetrack.yaml")
        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter("debug_image_topic", "/yolo/debug_image")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("detection_topic", "/tracked_objects")
        self.declare_parameter("stats_log_interval_sec", 10.0)
        self.declare_parameter("frame_timeout_warn_sec", 5.0)

    def _read_parameters(self) -> dict:
        return {
            "model_path": str(self.get_parameter("model_path").value),
            "device": str(self.get_parameter("device").value),
            "imgsz": int(self.get_parameter("imgsz").value),
            "half": bool(self.get_parameter("half").value),
            "conf": float(self.get_parameter("conf").value),
            "iou": float(self.get_parameter("iou").value),
            "max_det": int(self.get_parameter("max_det").value),
            "tracker": str(self.get_parameter("tracker").value),
            "publish_debug_image": bool(self.get_parameter("publish_debug_image").value),
            "debug_image_topic": str(self.get_parameter("debug_image_topic").value),
            "image_topic": str(self.get_parameter("image_topic").value),
            "detection_topic": str(self.get_parameter("detection_topic").value),
            "stats_log_interval_sec": float(self.get_parameter("stats_log_interval_sec").value),
            "frame_timeout_warn_sec": float(self.get_parameter("frame_timeout_warn_sec").value),
        }

    def _image_callback(self, msg: Image) -> None:
        if msg.width == 0 or msg.height == 0 or not msg.data:
            self.get_logger().warn(
                f"Received empty/invalid Image message (w={msg.width}, h={msg.height}); skipping.",
                throttle_duration_sec=2.0,
            )
            return

        now_wall = time.monotonic()
        with self._frame_lock:
            self._received_frames += 1
            self._last_rx_wall = now_wall
            self._warned_no_frames = False
            if self._pending_msg is not None:
                self._dropped_frames += 1
            self._pending_msg = msg
            self._pending_rx_wall = now_wall
        self._frame_event.set()

    def _check_stream_health(self) -> None:
        with self._frame_lock:
            idle_s = time.monotonic() - self._last_rx_wall
            warned = self._warned_no_frames
            rx = self._received_frames
        if not warned and idle_s >= self._timeout_warn:
            with self._frame_lock:
                self._warned_no_frames = True
            self.get_logger().warn(
                f"No camera frames received for {idle_s:.1f}s (total received={rx})."
            )

    def _worker_loop(self) -> None:
        while not self._stop_event.is_set():
            triggered = self._frame_event.wait(timeout=0.5)
            if self._stop_event.is_set():
                break
            if not triggered:
                continue

            with self._frame_lock:
                msg = self._pending_msg
                rx_wall = self._pending_rx_wall
                self._pending_msg = None
                self._frame_event.clear()

            if msg is None:
                continue

            self._process_frame(msg, rx_wall)

    def _process_frame(self, msg: Image, rx_wall: float) -> None:
        pipe_start = time.perf_counter()

        try:
            bgr_img = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            self.get_logger().warn(f"cv_bridge conversion error: {exc}", throttle_duration_sec=2.0)
            return

        if bgr_img is None or bgr_img.ndim != 3 or bgr_img.size == 0:
            self.get_logger().warn("Decoded OpenCV frame is invalid or empty; skipping.", throttle_duration_sec=2.0)
            return

        try:
            tracked_objs, inf_ms = self._engine.infer_and_track(
                bgr_img, tracker_cfg=self._tracker.tracker_cfg
            )
        except Exception as exc:
            self.get_logger().error(
                f"Perception/tracker execution error: {exc}", throttle_duration_sec=2.0
            )
            return

        det_msg = self._tracker.to_detection2d_array(tracked_objs, msg.header)
        self._det_pub.publish(det_msg)

        if self._debug_pub is not None:
            annotated = draw_tracked_objects(
                bgr_img,
                tracked_objs,
                pipeline_fps=self._current_fps if self._current_fps > 0.0 else None,
            )
            try:
                debug_msg = self._bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
                debug_msg.header = msg.header
                self._debug_pub.publish(debug_msg)
            except CvBridgeError as exc:
                self.get_logger().warn(
                    f"Debug image encoding failed: {exc}", throttle_duration_sec=2.0
                )

        now_end_perf = time.perf_counter()
        now_end_wall = time.monotonic()
        pipe_ms = (now_end_perf - pipe_start) * 1000.0
        e2e_wall_ms = (now_end_wall - rx_wall) * 1000.0

        self._processed_frames += 1
        self._sum_inf_ms += inf_ms
        self._sum_pipe_ms += pipe_ms
        self._sum_e2e_wall_ms += e2e_wall_ms

        elapsed = now_end_wall - self._last_stats_wall
        if elapsed >= self._stats_interval:
            delta_proc = self._processed_frames - self._last_stats_proc
            self._current_fps = delta_proc / elapsed if elapsed > 0 else 0.0
            n = max(1, self._processed_frames)
            with self._frame_lock:
                rx_total = self._received_frames
                drop_total = self._dropped_frames
            alloc_mb, res_mb = self._engine.gpu_memory_mb()
            sim_lat_ms = self._compute_sim_latency_ms(msg)
            self.get_logger().info(
                f"Stats | rx={rx_total} proc={self._processed_frames} drop={drop_total} "
                f"fps={self._current_fps:.2f} avg_inf={self._sum_inf_ms/n:.2f}ms "
                f"avg_pipe={self._sum_pipe_ms/n:.2f}ms avg_e2e_wall={self._sum_e2e_wall_ms/n:.2f}ms "
                f"sim_lat={sim_lat_ms:.1f}ms unique_ids={len(self._tracker.unique_track_ids)} "
                f"vram={alloc_mb:.1f}/{res_mb:.1f}MB"
            )
            self._last_stats_wall = now_end_wall
            self._last_stats_proc = self._processed_frames

    def _compute_sim_latency_ms(self, msg: Image) -> float:
        now_ns = self.get_clock().now().nanoseconds
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        if now_ns <= 0 or stamp_ns <= 0:
            return -1.0
        return (now_ns - stamp_ns) / 1e6

    def shutdown(self) -> None:
        """Stop background inference thread cleanly before node teardown."""
        self._stop_event.set()
        self._frame_event.set()
        if self._worker_thread.is_alive():
            self._worker_thread.join(timeout=3.0)


def main(args=None) -> None:
    rclpy.init(args=args)
    node: Optional[DetectorNode] = None
    try:
        node = DetectorNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except FileNotFoundError as exc:
        print(f"[robot_perception] Configuration error: {exc}", flush=True)
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
