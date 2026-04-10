import threading
import time
from copy import deepcopy
from pathlib import Path
from uuid import uuid4

import cv2

from mqtt_settings import (
    DEFAULT_KEYFRAME_INTERVAL_MS,
    DEFAULT_VIDEO_BLUR_THRESHOLD,
    DEFAULT_VIDEO_BRIGHT_THRESHOLD,
    DEFAULT_VIDEO_CHANGE_THRESHOLD,
    DEFAULT_VIDEO_DARK_THRESHOLD,
    DEFAULT_VIDEO_SAMPLE_INTERVAL_MS,
    DEFAULT_VIDEO_SCENE,
    DEFAULT_VIDEO_STREAM_URL,
    MAX_CAPTURE_FRAMES,
)


class VideoCaptureManager:
    def __init__(self, output_dir, state_callback=None, logger=None):
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.state_callback = state_callback or (lambda snapshot: None)
        self.logger = logger or (lambda message, level="info": None)

        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = None
        self.capture = None
        self.capture_url = None
        self.last_warning_at = 0.0

        self.last_frame = None
        self.last_frame_at = 0.0
        self.last_processed_at = 0.0
        self.last_saved_gray = None
        self.last_saved_at = 0.0

        self.state = {
            "stream_url": DEFAULT_VIDEO_STREAM_URL,
            "capture_active": False,
            "scene": DEFAULT_VIDEO_SCENE,
            "sample_interval_ms": DEFAULT_VIDEO_SAMPLE_INTERVAL_MS,
            "keyframe_interval_ms": DEFAULT_KEYFRAME_INTERVAL_MS,
            "change_threshold": DEFAULT_VIDEO_CHANGE_THRESHOLD,
            "blur_threshold": DEFAULT_VIDEO_BLUR_THRESHOLD,
            "dark_threshold": DEFAULT_VIDEO_DARK_THRESHOLD,
            "bright_threshold": DEFAULT_VIDEO_BRIGHT_THRESHOLD,
            "last_frame_at": 0.0,
            "last_capture_at": 0.0,
            "last_capture_reason": "待机",
            "last_capture_path": "",
            "capture_count": 0,
            "saved_frames": [],
        }

    def _snapshot(self):
        with self.lock:
            return deepcopy(self.state)

    def get_state(self):
        return self._snapshot()

    def _notify(self):
        self.state_callback(self._snapshot())

    def _log(self, message, level="info"):
        self.logger(message, level)

    def _sanitize_float(self, value, default, minimum, maximum):
        try:
            number = float(value)
        except (TypeError, ValueError):
            number = float(default)
        return max(minimum, min(maximum, number))

    def _sanitize_int(self, value, default, minimum, maximum):
        try:
            number = int(float(value))
        except (TypeError, ValueError):
            number = int(default)
        return max(minimum, min(maximum, number))

    def _ensure_thread(self):
        if self.thread and self.thread.is_alive():
            return
        self.stop_event.clear()
        self.thread = threading.Thread(target=self._run, daemon=True, name="video-capture")
        self.thread.start()

    def _release_capture(self):
        if self.capture is not None:
            try:
                self.capture.release()
            except Exception:
                pass
        self.capture = None
        self.capture_url = None

    def _open_capture(self, stream_url):
        self._release_capture()
        cap = cv2.VideoCapture(stream_url)
        if not cap.isOpened():
            self._log(f"视频流打开失败: {stream_url}", "warning")
            self._release_capture()
            return False
        try:
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:
            pass
        self.capture = cap
        self.capture_url = stream_url
        self._log("视频流已接入，开始关键帧筛选", "success")
        return True

    def update_config(self, **kwargs):
        with self.lock:
            stream_url = str(kwargs.get("stream_url") or self.state["stream_url"]).strip()
            self.state["stream_url"] = stream_url or DEFAULT_VIDEO_STREAM_URL
            scene = str(kwargs.get("scene") or self.state["scene"]).strip()
            self.state["scene"] = scene or DEFAULT_VIDEO_SCENE
            self.state["sample_interval_ms"] = self._sanitize_int(
                kwargs.get("sample_interval_ms"),
                self.state["sample_interval_ms"],
                40,
                2000,
            )
            self.state["keyframe_interval_ms"] = self._sanitize_int(
                kwargs.get("keyframe_interval_ms"),
                self.state["keyframe_interval_ms"],
                200,
                10000,
            )
            self.state["change_threshold"] = self._sanitize_float(
                kwargs.get("change_threshold"),
                self.state["change_threshold"],
                1.0,
                80.0,
            )
            self.state["blur_threshold"] = self._sanitize_float(
                kwargs.get("blur_threshold"),
                self.state["blur_threshold"],
                1.0,
                200.0,
            )
            self.state["dark_threshold"] = self._sanitize_float(
                kwargs.get("dark_threshold"),
                self.state["dark_threshold"],
                1.0,
                120.0,
            )
            self.state["bright_threshold"] = self._sanitize_float(
                kwargs.get("bright_threshold"),
                self.state["bright_threshold"],
                120.0,
                255.0,
            )
        self._notify()
        return self.get_state()

    def start(self, **kwargs):
        self.update_config(**kwargs)
        with self.lock:
            self.state["capture_active"] = True
            self.state["last_capture_reason"] = "视频截帧启动中"
        self._ensure_thread()
        self._notify()
        return self.get_state()

    def stop(self):
        with self.lock:
            self.state["capture_active"] = False
            self.state["last_capture_reason"] = "视频截帧已停止"
        self._release_capture()
        self._notify()
        return self.get_state()

    def _save_frame(self, frame, reason, metrics, scene=None):
        now = time.time()
        timestamp = time.localtime(now)
        day_dir = self.output_dir / time.strftime("%Y%m%d", timestamp)
        day_dir.mkdir(parents=True, exist_ok=True)
        filename = f"{time.strftime('%H%M%S', timestamp)}_{int((now % 1) * 1000):03d}_{uuid4().hex[:8]}.jpg"
        file_path = day_dir / filename
        cv2.imwrite(str(file_path), frame)

        entry = {
            "id": uuid4().hex,
            "timestamp": now,
            "scene": scene or self.state["scene"],
            "reason": reason,
            "metrics": metrics,
            "web_path": f"/captures/{file_path.relative_to(self.output_dir).as_posix()}",
            "filename": filename,
        }

        with self.lock:
            self.state["last_capture_at"] = now
            self.state["last_capture_reason"] = reason
            self.state["last_capture_path"] = entry["web_path"]
            self.state["capture_count"] += 1
            self.state["saved_frames"] = ([entry] + self.state["saved_frames"])[:MAX_CAPTURE_FRAMES]

        return entry

    def _frame_metrics(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        brightness = float(gray.mean())
        blur = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        diff = 0.0
        if self.last_saved_gray is not None:
            diff = float(cv2.absdiff(gray, self.last_saved_gray).mean())
        return gray, {"brightness": round(brightness, 2), "blur": round(blur, 2), "change": round(diff, 2)}

    def _detect_reason(self, metrics, now):
        keyframe_due = self.last_saved_at <= 0 or ((now - self.last_saved_at) * 1000.0) >= self.state["keyframe_interval_ms"]
        anomaly = (
            metrics["brightness"] <= self.state["dark_threshold"]
            or metrics["brightness"] >= self.state["bright_threshold"]
            or metrics["blur"] <= self.state["blur_threshold"]
        )
        changed = metrics["change"] >= self.state["change_threshold"]

        if self.last_saved_at <= 0:
            return "初始关键画面"
        if anomaly:
            return "异常画面"
        if changed and metrics["change"] >= self.state["change_threshold"] * 1.6:
            return "关键画面"
        if keyframe_due and changed:
            return "关键画面"
        if keyframe_due:
            return "巡检重点画面"
        return None

    def _run(self):
        while not self.stop_event.is_set():
            with self.lock:
                active = self.state["capture_active"]
                stream_url = self.state["stream_url"]
                sample_interval_ms = self.state["sample_interval_ms"]

            if not active:
                self._release_capture()
                time.sleep(0.2)
                continue

            if self.capture is None or self.capture_url != stream_url:
                if not self._open_capture(stream_url):
                    time.sleep(1.0)
                    continue

            ok, frame = self.capture.read()
            if not ok or frame is None:
                now = time.time()
                if now - self.last_warning_at >= 3.0:
                    self._log("视频流读取失败，正在重试", "warning")
                    self.last_warning_at = now
                self._release_capture()
                time.sleep(0.6)
                continue

            now = time.time()
            with self.lock:
                self.last_frame = frame.copy()
                self.last_frame_at = now
                self.state["last_frame_at"] = now

            if ((now - self.last_processed_at) * 1000.0) < sample_interval_ms:
                time.sleep(0.01)
                continue

            self.last_processed_at = now
            gray, metrics = self._frame_metrics(frame)
            reason = self._detect_reason(metrics, now)
            if reason:
                entry = self._save_frame(frame, reason, metrics)
                self.last_saved_at = now
                self.last_saved_gray = gray
                self._log(f"已截取{reason}: {entry['filename']}", "info")
                self._notify()

            time.sleep(0.01)

    def manual_capture(self, scene=None):
        with self.lock:
            frame = None if self.last_frame is None else self.last_frame.copy()
            scene_name = scene or self.state["scene"]
            stream_url = self.state["stream_url"]

        if frame is None:
            cap = cv2.VideoCapture(stream_url)
            ok, temp_frame = cap.read()
            cap.release()
            if not ok or temp_frame is None:
                raise RuntimeError("当前无法从视频流抓取画面")
            frame = temp_frame

        gray, metrics = self._frame_metrics(frame)
        entry = self._save_frame(frame, "手动抓拍", metrics, scene=scene_name)
        self.last_saved_at = time.time()
        self.last_saved_gray = gray
        self._log(f"已手动抓拍: {entry['filename']}", "success")
        self._notify()
        return entry
