"""YOLO11n inference and Ultralytics ByteTrack engine wrapper."""

from dataclasses import dataclass
import os
from pathlib import Path
import time
from typing import Callable, List, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
import numpy as np
import torch
from ultralytics import YOLO


@dataclass(frozen=True)
class TrackedObject:
    """Single detected and tracked 2D object in pixel coordinates."""

    track_id: str
    class_id: int
    class_name: str
    confidence: float
    cx: float
    cy: float
    width: float
    height: float
    x1: float
    y1: float
    x2: float
    y2: float


def resolve_model_path(model_path: str) -> Path:
    """Resolve a YOLO model path without depending on current working directory."""
    if not model_path or not model_path.strip():
        raise FileNotFoundError("Parameter 'model_path' is empty.")

    expanded = Path(os.path.expanduser(model_path.strip()))
    if expanded.is_absolute() or len(expanded.parts) > 1:
        if expanded.is_file():
            return expanded
        raise FileNotFoundError(f"YOLO model file not found at explicit path: '{expanded}'")

    candidates: List[Path] = []
    try:
        pkg_share = Path(get_package_share_directory("robot_perception"))
        candidates.append(pkg_share / "models" / expanded.name)
    except Exception:
        pass

    candidates.append(Path.home() / ".cache" / "yolo_weights" / expanded.name)

    try:
        from ultralytics.utils import SETTINGS

        weights_dir = SETTINGS.get("weights_dir")
        if weights_dir:
            candidates.append(Path(weights_dir) / expanded.name)
    except Exception:
        pass

    for candidate in candidates:
        if candidate.is_file():
            return candidate

    searched = ", ".join(str(c) for c in candidates)
    raise FileNotFoundError(
        f"YOLO model '{expanded.name}' could not be found in known locations ({searched})."
    )


class PerceptionEngine:
    """Loads YOLO11n once and runs GPU/CPU inference with Ultralytics ByteTrack."""

    def __init__(
        self,
        model_path: str,
        device: str = "cuda",
        imgsz: int = 480,
        half: bool = True,
        conf: float = 0.35,
        iou: float = 0.45,
        max_det: int = 50,
        warn_fn: Optional[Callable[[str], None]] = None,
        info_fn: Optional[Callable[[str], None]] = None,
    ) -> None:
        self._warn = warn_fn or (lambda msg: None)
        self._info = info_fn or (lambda msg: None)

        self.imgsz = int(imgsz)
        self.conf = float(conf)
        self.iou = float(iou)
        self.max_det = int(max_det)

        self.resolved_model_path = resolve_model_path(model_path)
        self.active_device, self.device_arg = self._select_device(device)
        self.active_half = self._select_half(half, self.active_device)
        self._precision_kwargs = {"quantize": 16} if self.active_half else {}

        t0 = time.perf_counter()
        self._model = YOLO(str(self.resolved_model_path))
        self.model_load_sec = time.perf_counter() - t0
        self.warmup_sec = 0.0

        self._info(
            f"Loaded model '{self.resolved_model_path}' in {self.model_load_sec:.3f}s "
            f"(device={self.active_device}, half={self.active_half}, imgsz={self.imgsz})"
        )

    def _select_device(self, requested_device: str) -> Tuple[str, object]:
        req = (requested_device or "cuda").strip().lower()
        if req == "cpu":
            return "cpu", "cpu"

        if not torch.cuda.is_available():
            self._warn(
                f"CUDA requested ('{requested_device}') but torch.cuda.is_available() is False; "
                "falling back to CPU inference."
            )
            return "cpu", "cpu"

        if req in ("cuda", "gpu", "0", "cuda:0"):
            return "cuda:0", 0

        if req.startswith("cuda:"):
            try:
                idx = int(req.split(":", 1)[1])
                if idx < torch.cuda.device_count():
                    return f"cuda:{idx}", idx
                self._warn(
                    f"Requested CUDA device '{req}' exceeds device_count={torch.cuda.device_count()}; "
                    "using cuda:0."
                )
                return "cuda:0", 0
            except ValueError:
                pass

        self._warn(f"Unrecognized device '{requested_device}'; falling back to cuda:0.")
        return "cuda:0", 0

    def _select_half(self, requested_half: bool, active_device: str) -> bool:
        if not requested_half:
            return False
        if active_device == "cpu":
            self._warn("FP16 half precision is unsupported on CPU; using FP32.")
            return False
        return True

    def warmup(self) -> float:
        """Warm up the model once with a dummy image to compile CUDA/FP16 kernels."""
        dummy = np.zeros((self.imgsz, self.imgsz, 3), dtype=np.uint8)
        t0 = time.perf_counter()
        with torch.inference_mode():
            self._model.predict(
                source=dummy,
                imgsz=self.imgsz,
                conf=self.conf,
                iou=self.iou,
                max_det=self.max_det,
                device=self.device_arg,
                verbose=False,
                **self._precision_kwargs,
            )
            if self.active_device != "cpu":
                torch.cuda.synchronize()
        self.warmup_sec = time.perf_counter() - t0
        self._info(f"Model warm-up completed in {self.warmup_sec:.3f}s")
        return self.warmup_sec

    def infer_and_track(
        self, bgr_image: np.ndarray, tracker_cfg: str
    ) -> Tuple[List[TrackedObject], float]:
        """Run YOLO11n + ByteTrack on a single BGR frame and return tracked objects + inference ms."""
        if bgr_image is None or bgr_image.size == 0:
            return [], 0.0

        try:
            with torch.inference_mode():
                results = self._model.track(
                    source=bgr_image,
                    persist=True,
                    tracker=tracker_cfg,
                    imgsz=self.imgsz,
                    conf=self.conf,
                    iou=self.iou,
                    max_det=self.max_det,
                    device=self.device_arg,
                    verbose=False,
                    **self._precision_kwargs,
                )
                if self.active_device != "cpu":
                    torch.cuda.synchronize()
        except torch.cuda.OutOfMemoryError as exc:
            torch.cuda.empty_cache()
            self._warn(f"CUDA out of memory during inference; emptied cache and skipped frame: {exc}")
            return [], 0.0

        if not results:
            return [], 0.0

        res = results[0]
        inf_ms = float(res.speed.get("inference", 0.0)) if getattr(res, "speed", None) else 0.0
        boxes = res.boxes
        if boxes is None or len(boxes) == 0:
            return [], inf_ms

        xyxy = boxes.xyxy.detach().cpu().numpy()
        cls_ids = boxes.cls.detach().cpu().numpy().astype(int)
        confs = boxes.conf.detach().cpu().numpy().astype(float)
        if boxes.id is not None:
            track_ids = boxes.id.detach().cpu().numpy().astype(int)
        else:
            track_ids = None

        names = res.names or getattr(self._model, "names", {})
        tracked: List[TrackedObject] = []
        for idx in range(len(xyxy)):
            x1, y1, x2, y2 = (float(v) for v in xyxy[idx])
            cid = int(cls_ids[idx])
            cname = str(names.get(cid, str(cid))) if isinstance(names, dict) else str(cid)
            tid = str(int(track_ids[idx])) if track_ids is not None else ""
            cx = 0.5 * (x1 + x2)
            cy = 0.5 * (y1 + y2)
            w = max(0.0, x2 - x1)
            h = max(0.0, y2 - y1)
            tracked.append(
                TrackedObject(
                    track_id=tid,
                    class_id=cid,
                    class_name=cname,
                    confidence=float(confs[idx]),
                    cx=cx,
                    cy=cy,
                    width=w,
                    height=h,
                    x1=x1,
                    y1=y1,
                    x2=x2,
                    y2=y2,
                )
            )
        return tracked, inf_ms

    def gpu_memory_mb(self) -> Tuple[float, float]:
        """Return (allocated_mb, reserved_mb) on active CUDA device, or (0.0, 0.0) on CPU."""
        if self.active_device == "cpu" or not torch.cuda.is_available():
            return 0.0, 0.0
        dev = self.device_arg if isinstance(self.device_arg, int) else 0
        alloc = torch.cuda.memory_allocated(dev) / (1024.0 * 1024.0)
        res = torch.cuda.memory_reserved(dev) / (1024.0 * 1024.0)
        return alloc, res
