#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Unitree B2 / TeamHD ARM ROS 2 Bag Web Recorder & Navigation Diagnostic Server
- Specifically tailored for Unitree B2 & Jetson/ARM architecture.
- Full ROS 2 Humble container integration with FastDDS profile support.
- Live 2D navigation radar telemetry + AI bag diagnostic analysis + scene tagging.
- Zero external pip dependencies (Standard Library only).
"""

import os
import re
import sys
import math
import time
import json
import signal
import shutil
import struct
import sqlite3
import zipfile
import tempfile
import threading
import subprocess
from pathlib import Path
from urllib.parse import urlparse, parse_qs
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from perf_monitor import PerfLogRecorder

# Configuration
DEFAULT_PORT = 8080
DOCKER_CONTAINER = os.environ.get("BAG_DOCKER_CONTAINER", "ros2_humble_navigation_release_ws")

HOST_WS = Path(os.environ.get("BAG_HOST_WS", "/root/WorkSpace/3D_Navigation/jezetek_navigation_release_ws"))
CONTAINER_WS = Path("/release_workspace/jezetek_navigation_ws")

DEFAULT_BAG_DIR = Path(os.environ.get("BAG_RECORDINGS_DIR", str(HOST_WS / "pcds" / "recordings")))
CONTAINER_BAG_DIR = "/release_workspace/jezetek_navigation_ws/pcds/recordings"

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
STATIC_DIR = os.path.join(BASE_DIR, "static")
SYMLINK_ROSBAGS = Path(BASE_DIR) / "recordings"

# Anti-drop recording defaults
DEFAULT_SPLIT_SIZE_GB = 2.0        # Split bag every 2 GB to avoid huge single SQLite stalls
DEFAULT_CACHE_SIZE_MB = 256        # 256 MB per double-buffer (512 MB max) to absorb I/O spikes
SQLITE_FAST_CONFIG_NAME = ".rosbag2_fast_sqlite.yaml"
SQLITE_FAST_CONFIG_CONTENT = """write:
  pragmas:
    - "journal_mode = MEMORY"
    - "synchronous = OFF"
    - "temp_store = MEMORY"
    - "cache_size = -65536"
"""

HEAVY_DERIVED_TOPICS = {
    "/cloud_dynamic_map",
    "/Laser_map",
    "/pgo/combined_cloud",
    "/cloud_registered",
    "/cloud_registered_body",
    "/lio_sam_ros2/mapping/cloud_registered",
    "/lio_sam_ros2/mapping/map_local",
    "/front_videohub/videostream",
    "/back_videohub/videostream",
    "/panorama_videohub/videostream",
    "/front_camera/image",
    "/rear_camera/image",
    "/lidar_fused_full",
    "/point_in_map",
}

LIDAR_TOPIC_CANDIDATES = (
    "/lidar_transfer",
    "/front_lidar",
    "/rear_lidar",
    "/rslidar_points",
)

IMU_TOPIC_CANDIDATES = (
    "/imu_driver/imu_central",
    "/imu_shm_publisher/imu_central",
    "/front_lidar/imu",
    "/rear_lidar/imu",
    "/dog_imu_raw",
)

RTK_TOPIC_CANDIDATES = (
    "/rtk_pvh",
    "/uni_best_nav",
    "/uni_heading",
    "/QXWZ/BESTPOSA",
    "/QXWZ/NAVSATFIX",
    "/QXWZ/HEADING2",
    "/QXWZ/RTK_INPUT_DATA",
)

ODOM_TOPIC_CANDIDATES = (
    "/dog_odom",
    "/odom/current_pose",
    "/aft_mapped_to_init",
)

SLAM_PROCESS_KEYWORDS = (
    "pointlio",
    "fast_lio",
    "lio_sam",
    "pgo_receive",
    "pgo_node",
    "mapping_lio",
)

FASTDDS_PROFILE_FILE = "/release_workspace/jezetek_navigation_ws/third-party/should_commit/fastdds_eth0.xml"
# Preserve the container's native RMW (e.g. rmw_zenoh_cpp + ROS_DOMAIN_ID=24) unless FastDDS is explicitly requested.
if os.environ.get("BAG_FORCE_FASTDDS") == "1":
    ROS_SETUP_CMD = (
        f"source /opt/ros/humble/setup.bash && "
        f"if [ -f {CONTAINER_WS}/install/setup.bash ]; then source {CONTAINER_WS}/install/setup.bash; fi && "
        f"export RMW_IMPLEMENTATION=rmw_fastrtps_cpp && unset ZENOH_ROUTER_CONFIG_URI && "
        f"export FASTRTPS_DEFAULT_PROFILES_FILE={FASTDDS_PROFILE_FILE}"
    )
else:
    ROS_SETUP_CMD = (
        f"source /opt/ros/humble/setup.bash && "
        f"if [ -f {CONTAINER_WS}/install/setup.bash ]; then source {CONTAINER_WS}/install/setup.bash; fi"
    )


class UnitreeB2BagRecorderManager:
    def __init__(self, bag_dir=DEFAULT_BAG_DIR):
        self.bag_dir = Path(bag_dir)
        self.bag_dir.mkdir(parents=True, exist_ok=True)
        
        # Ensure convenience symlink /home/teamhd/rosbags -> recordings
        try:
            if not SYMLINK_ROSBAGS.exists() and not SYMLINK_ROSBAGS.is_symlink():
                SYMLINK_ROSBAGS.symlink_to(self.bag_dir)
        except Exception as e:
            print(f"[Init] Symlink notice: {e}")

        self.lock = threading.RLock()
        self.process = None
        self.current_bag_name = None
        self.current_bag_path = None
        self.current_topics = []
        self.current_storage = None
        self.current_split_gb = DEFAULT_SPLIT_SIZE_GB
        self.current_cache_mb = DEFAULT_CACHE_SIZE_MB
        self.start_time = None
        self.recent_logs = []

        # Live write-rate tracking during recording
        self._last_size_bytes = 0
        self._last_size_ts = 0.0
        self._live_write_rate_mb_s = 0.0

        self.topics_cache = []
        self.last_refresh = 0

        # Storage plugin & SLAM process detection cache
        self._mcap_available = None
        self._last_storage_probe = 0.0
        self._slam_procs_cache = []
        self._last_slam_probe = 0.0

        self._ensure_sqlite_fast_config()

    def _log(self, msg):
        timestamp = time.strftime("%H:%M:%S")
        print(f"[{timestamp}] {msg}", flush=True)

    def _ensure_sqlite_fast_config(self):
        cfg_path = self.bag_dir / SQLITE_FAST_CONFIG_NAME
        try:
            if not cfg_path.exists() or cfg_path.read_text(encoding="utf-8") != SQLITE_FAST_CONFIG_CONTENT:
                cfg_path.write_text(SQLITE_FAST_CONFIG_CONTENT, encoding="utf-8")
        except Exception as e:
            self._log(f"[Config] Warning writing {cfg_path}: {e}")
        return f"{CONTAINER_BAG_DIR}/{SQLITE_FAST_CONFIG_NAME}"

    def detect_storage_capabilities(self, force=False):
        now = time.time()
        if not force and self._mcap_available is not None and (now - self._last_storage_probe < 120):
            return {
                "mcap_available": self._mcap_available,
                "recommended_storage": "mcap" if self._mcap_available else "sqlite3",
                "default_split_gb": DEFAULT_SPLIT_SIZE_GB,
                "default_cache_mb": DEFAULT_CACHE_SIZE_MB,
            }
        mcap_ok = False
        try:
            res = subprocess.run(
                [
                    "docker", "exec", DOCKER_CONTAINER, "bash", "-c",
                    "source /opt/ros/humble/setup.bash && ros2 bag record --help 2>&1"
                ],
                capture_output=True, text=True, timeout=6
            )
            help_text = res.stdout + "\n" + res.stderr
            m = re.search(r"-s\s+\{([^}]+)\}", help_text)
            if m:
                plugins = [p.strip() for p in m.group(1).split(",")]
                mcap_ok = "mcap" in plugins
        except Exception as e:
            self._log(f"[Storage] Probe error: {e}")

        self._mcap_available = mcap_ok
        self._last_storage_probe = now
        return {
            "mcap_available": mcap_ok,
            "recommended_storage": "mcap" if mcap_ok else "sqlite3",
            "default_split_gb": DEFAULT_SPLIT_SIZE_GB,
            "default_cache_mb": DEFAULT_CACHE_SIZE_MB,
        }

    def get_active_slam_processes(self, force=False):
        now = time.time()
        if not force and (now - self._last_slam_probe < 4.0):
            return list(self._slam_procs_cache)
        active = []
        try:
            res = subprocess.run(
                ["docker", "exec", DOCKER_CONTAINER, "ps", "-eo", "pid=,stat=,comm=,args="],
                capture_output=True, text=True, timeout=3
            )
            if res.returncode == 0:
                for line in res.stdout.splitlines():
                    parts = line.strip().split(None, 3)
                    if len(parts) < 3:
                        continue
                    pid, stat, comm = parts[0], parts[1], parts[2]
                    args = parts[3] if len(parts) > 3 else comm
                    # Ignore zombie / defunct processes
                    if stat.startswith("Z") or "<defunct>" in args:
                        continue
                    low = (comm + " " + args).lower()
                    if "ros2 bag" in low or "server.py" in low or "mqtt_bridge" in low:
                        continue
                    # pointlio_mapping binary is shared by mapping and localization modes;
                    # exclude localization mode (*_localizer.yaml / localizer_lio_*.py).
                    if "localizer" in low:
                        continue
                    for kw in SLAM_PROCESS_KEYWORDS:
                        if kw in low:
                            label = "pointlio_mapping" if "pointlio_mapping" in low else (comm if len(comm) > 2 else kw)
                            if label not in active:
                                active.append(label)
                            break
        except Exception:
            pass
        self._slam_procs_cache = active
        self._last_slam_probe = now
        return list(active)

    def is_container_recording(self):
        try:
            res = subprocess.run(
                ["docker", "exec", DOCKER_CONTAINER, "bash", "-c", "pgrep -f 'ros2 bag record'"],
                capture_output=True, text=True, timeout=3
            )
            return (res.returncode == 0 and bool(res.stdout.strip()))
        except Exception:
            return False

    def get_topics(self, force_refresh=False):
        now = time.time()
        with self.lock:
            if not force_refresh and self.topics_cache and (now - self.last_refresh < 10):
                return self.topics_cache
            try:
                cmd = [
                    "docker", "exec", DOCKER_CONTAINER,
                    "bash", "-c",
                    f"{ROS_SETUP_CMD} && ros2 topic list -t"
                ]
                res = subprocess.run(cmd, capture_output=True, text=True, timeout=8)
                topics = []
                for line in res.stdout.splitlines():
                    line = line.strip()
                    if not line:
                        continue
                    parts = line.split(maxsplit=1)
                    name = parts[0]
                    t_type = parts[1].strip("[]") if len(parts) > 1 else "未知"
                    topics.append({"name": name, "type": t_type})
                topics.sort(key=lambda x: x["name"])
                self.topics_cache = topics
                self.last_refresh = now
                return topics
            except Exception as e:
                self._log(f"[Topics] Error fetching topics: {e}")
                return self.topics_cache

    def start_recording(self, bag_name, topics, storage="auto", split_size_gb=DEFAULT_SPLIT_SIZE_GB, cache_size_mb=DEFAULT_CACHE_SIZE_MB):
        with self.lock:
            if self.is_container_recording():
                return False, "已有录包正在进行中，请先停止当前录包！", None

            if not topics:
                return False, "未指定任何录制话题！", None

            # Clean & deduplicate topics while preserving order
            clean_topics = []
            for t in topics:
                ts_item = str(t).strip()
                if ts_item and ts_item not in clean_topics:
                    clean_topics.append(ts_item)
            if not clean_topics:
                return False, "未指定任何有效录制话题！", None

            ts = time.strftime("%Y%m%d_%H%M%S")
            if not bag_name:
                bag_name = f"agibot_bag_{ts}"
            else:
                bag_name = "".join(c for c in bag_name if c.isalnum() or c in ("_", "-"))

            bag_path = self.bag_dir / bag_name
            if bag_path.exists():
                bag_name = f"{bag_name}_{int(time.time())}"
                bag_path = self.bag_dir / bag_name

            # Resolve storage engine (prefer mcap if installed, otherwise optimized sqlite3)
            caps = self.detect_storage_capabilities()
            req_storage = (storage or "auto").strip().lower()
            if req_storage == "mcap" and caps["mcap_available"]:
                use_storage = "mcap"
            elif req_storage == "auto" and caps["mcap_available"]:
                use_storage = "mcap"
            else:
                use_storage = "sqlite3"

            try:
                split_gb = float(split_size_gb)
            except Exception:
                split_gb = DEFAULT_SPLIT_SIZE_GB
            split_gb = max(0.0, min(16.0, split_gb))

            try:
                cache_mb = int(cache_size_mb)
            except Exception:
                cache_mb = DEFAULT_CACHE_SIZE_MB
            cache_mb = max(32, min(1024, cache_mb))

            container_target = f"{CONTAINER_BAG_DIR}/{bag_name}"
            topics_str = " ".join(clean_topics)

            record_flags = [f"--storage {use_storage}"]
            if use_storage == "sqlite3":
                cfg_container_path = self._ensure_sqlite_fast_config()
                record_flags.append(f"--storage-config-file {cfg_container_path}")
            else:
                record_flags.append("--storage-preset-profile fastwrite")

            if split_gb > 0:
                max_bag_bytes = int(split_gb * 1024 * 1024 * 1024)
                record_flags.append(f"--max-bag-size {max_bag_bytes}")

            max_cache_bytes = int(cache_mb * 1024 * 1024)
            record_flags.append(f"--max-cache-size {max_cache_bytes}")

            flags_str = " ".join(record_flags)
            cmd = [
                "docker", "exec", "-i", DOCKER_CONTAINER,
                "bash", "-c",
                f"{ROS_SETUP_CMD} && exec ros2 bag record {flags_str} -o {container_target} {topics_str}"
            ]

            self._log(f"Starting ros2 bag record ({use_storage}, split={split_gb}GB, cache={cache_mb}MB): {' '.join(cmd)}")
            try:
                self.process = subprocess.Popen(
                    cmd,
                    start_new_session=True,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1
                )
                self.current_bag_name = bag_name
                self.current_bag_path = str(bag_path)
                self.current_topics = clean_topics
                self.current_storage = use_storage
                self.current_split_gb = split_gb
                self.current_cache_mb = cache_mb
                self.start_time = time.time()
                self.recent_logs = []
                self._last_size_bytes = 0
                self._last_size_ts = time.time()
                self._live_write_rate_mb_s = 0.0

                def log_reader(proc, log_list):
                    for line in iter(proc.stdout.readline, ''):
                        if not line:
                            break
                        line_s = line.strip()
                        log_list.append(line_s)
                        if len(log_list) > 100:
                            log_list.pop(0)
                    proc.stdout.close()

                threading.Thread(target=log_reader, args=(self.process, self.recent_logs), daemon=True).start()

                heavy_selected = [t for t in clean_topics if t in HEAVY_DERIVED_TOPICS]
                active_slam = self.get_active_slam_processes(force=True)
                return True, "录包启动成功", {
                    "bag_name": bag_name,
                    "bag_path": str(bag_path),
                    "pid": self.process.pid,
                    "storage": use_storage,
                    "split_size_gb": split_gb,
                    "cache_size_mb": cache_mb,
                    "heavy_topics": heavy_selected,
                    "active_slam_processes": active_slam,
                }
            except Exception as e:
                self.process = None
                return False, f"启动录包失败: {e}", None

    def add_scene_tag(self, distance_m="", tag="", notes=""):
        with self.lock:
            if not self.current_bag_path:
                return False, "当前未在录包中"
            target_dir = Path(self.current_bag_path)
            target_dir.mkdir(parents=True, exist_ok=True)
            csv_path = target_dir / "scene_log.csv"
            rel_sec = round(time.time() - self.start_time, 2) if self.start_time else 0.0
            ts_str = time.strftime("%Y-%m-%d %H:%M:%S")
            line = f'"{ts_str}",{rel_sec},"{distance_m}","{tag}","{notes}"\n'
            try:
                with open(csv_path, "a", encoding="utf-8") as f:
                    f.write(line)
                self._log(f"Tagged: dist={distance_m}m, tag={tag}, notes={notes}")
                return True, "场景标签已记录"
            except Exception as e:
                return False, f"记录标签失败: {e}"

    def stop_recording(self):
        with self.lock:
            saved_name = self.current_bag_name
            saved_path = self.current_bag_path
            saved_topics = list(self.current_topics)
            saved_storage = self.current_storage
            saved_split_gb = self.current_split_gb
            saved_cache_mb = self.current_cache_mb
            record_duration = int(time.time() - self.start_time) if self.start_time else 0

            self._log(f"Stopping recording inside container for session: {saved_name}...")
            # Send a single graceful SIGINT inside container so rosbag2 flushes its cache cleanly
            try:
                subprocess.run(
                    ["docker", "exec", DOCKER_CONTAINER, "pkill", "-2", "-f", "ros2 bag record"],
                    timeout=5
                )
            except Exception as e:
                self._log(f"Docker pkill error: {e}")

            # Wait up to 30s for large write cache (256MB+) to flush & write metadata.yaml
            flushed = False
            for _ in range(60):
                if not self.is_container_recording():
                    flushed = True
                    break
                time.sleep(0.5)

            if self.process is not None:
                try:
                    self.process.wait(timeout=5 if flushed else 10)
                except Exception:
                    try:
                        os.killpg(self.process.pid, signal.SIGTERM)
                        self.process.wait(timeout=3)
                    except Exception:
                        pass

            quality_report = None

            # Fix permissions & attach diagnostics + auto quality check
            if saved_name:
                try:
                    container_target = f"{CONTAINER_BAG_DIR}/{saved_name}"
                    subprocess.run(
                        ["docker", "exec", "-u", "0", DOCKER_CONTAINER, "chmod", "-R", "777", container_target],
                        timeout=8
                    )
                except Exception as e:
                    self._log(f"Chmod warning: {e}")

                try:
                    target_dir = Path(saved_path)
                    if target_dir.exists() and target_dir.is_dir():
                        # 1. Copy unitree_b2_planner.log if exists
                        p_check = subprocess.run(
                            ["docker", "exec", DOCKER_CONTAINER, "test", "-f", "/tmp/unitree_b2_planner.log"],
                            timeout=3
                        )
                        if p_check.returncode == 0:
                            subprocess.run(
                                ["docker", "cp", f"{DOCKER_CONTAINER}:/tmp/unitree_b2_planner.log", str(target_dir / "unitree_b2_planner.log")],
                                timeout=5
                            )
                        # 2. Copy unitree_b2_localizer.log
                        l_check = subprocess.run(
                            ["docker", "exec", DOCKER_CONTAINER, "test", "-f", "/tmp/unitree_b2_localizer.log"],
                            timeout=3
                        )
                        if l_check.returncode == 0:
                            subprocess.run(
                                ["docker", "cp", f"{DOCKER_CONTAINER}:/tmp/unitree_b2_localizer.log", str(target_dir / "unitree_b2_localizer.log")],
                                timeout=5
                            )
                        # 3. Copy active robot navigation yaml config (Agibot D1 Max first, fallback to Unitree B2)
                        for cfg_name in ("config_agibot_d1_max.yaml", "config_unitree_b2.yaml"):
                            c_yaml = f"/release_workspace/jezetek_navigation_ws/install/jezetek_plan_and_controller/share/jezetek_plan_and_controller/config/{cfg_name}"
                            y_check = subprocess.run(
                                ["docker", "exec", DOCKER_CONTAINER, "test", "-f", c_yaml],
                                timeout=3
                            )
                            if y_check.returncode == 0:
                                subprocess.run(
                                    ["docker", "cp", f"{DOCKER_CONTAINER}:{c_yaml}", str(target_dir / cfg_name)],
                                    timeout=5
                                )
                                break
                        # 4. Run automatic fast bag quality inspection (lidar drop check + initial IMU tilt)
                        try:
                            quality_report = self.inspect_bag_quality(target_dir, force=True)
                            self._log(
                                f"Auto quality check for {saved_name}: status={quality_report.get('status')} "
                                f"summary={quality_report.get('summary')}"
                            )
                        except Exception as qe:
                            self._log(f"Auto quality check warning: {qe}")

                        # 5. Write diagnostic summary metadata
                        diag_meta = {
                            "robot": "Agibot D1 Max / Orin NX",
                            "bag_name": saved_name,
                            "recorded_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                            "duration_seconds": record_duration,
                            "topics": saved_topics,
                            "storage": saved_storage or "sqlite3",
                            "split_size_gb": saved_split_gb,
                            "cache_size_mb": saved_cache_mb,
                            "quality": quality_report,
                        }
                        with open(target_dir / "diag_meta.json", "w", encoding="utf-8") as f:
                            json.dump(diag_meta, f, indent=2, ensure_ascii=False)
                        self._log(f"Diagnostic bundle attached to {target_dir}")
                except Exception as e:
                    self._log(f"Diagnostic bundle warning: {e}")

            self.process = None
            self.current_bag_name = None
            self.current_bag_path = None
            self.current_topics = []
            self.current_storage = None
            self.start_time = None
            self._last_size_bytes = 0
            self._live_write_rate_mb_s = 0.0

            return True, "录包已停止并保存", {
                "saved_name": saved_name or "rosbag",
                "saved_path": saved_path or str(self.bag_dir),
                "quality": quality_report,
            }

    def get_status(self):
        with self.lock:
            is_rec = self.is_container_recording()
            elapsed = 0
            rec_stats = None
            if is_rec:
                elapsed = int(time.time() - self.start_time) if self.start_time else 0
                if self.current_bag_path:
                    bdir = Path(self.current_bag_path)
                    if bdir.exists():
                        cur_bytes = 0
                        split_files = 0
                        for f in bdir.iterdir():
                            if f.is_file():
                                try:
                                    cur_bytes += f.stat().st_size
                                    if f.suffix in (".db3", ".mcap"):
                                        split_files += 1
                                except OSError:
                                    pass
                        now_ts = time.time()
                        dt = now_ts - self._last_size_ts
                        if dt >= 0.8:
                            delta_mb = max(0, cur_bytes - self._last_size_bytes) / (1024 * 1024)
                            self._live_write_rate_mb_s = round(delta_mb / dt, 2)
                            self._last_size_bytes = cur_bytes
                            self._last_size_ts = now_ts
                        rec_stats = {
                            "size_bytes": cur_bytes,
                            "size_str": self._format_size(cur_bytes),
                            "write_rate_mb_s": self._live_write_rate_mb_s,
                            "split_count": split_files,
                            "storage": self.current_storage or "sqlite3",
                            "split_size_gb": self.current_split_gb,
                            "cache_size_mb": self.current_cache_mb,
                            "heavy_topics": [t for t in self.current_topics if t in HEAVY_DERIVED_TOPICS],
                        }
            else:
                if self.current_bag_name is not None and self.process is None:
                    self.current_bag_name = None

            total, used, free = shutil.disk_usage(self.bag_dir)
            total_gb = round(total / (1024**3), 1)
            used_gb = round(used / (1024**3), 1)
            free_gb = round(free / (1024**3), 1)
            percent_used = round((used / total) * 100, 1)
            # Estimate remaining recordable minutes at ~15 MB/s (raw lidar + imu + odom + rtk)
            est_minutes = int((free / (15 * 1024 * 1024)) / 60)

            caps = self.detect_storage_capabilities()
            active_slam = self.get_active_slam_processes()

            return {
                "robot": "Agibot D1 Max",
                "bag_dir": str(self.bag_dir),
                "is_recording": is_rec,
                "bag_name": self.current_bag_name,
                "bag_path": self.current_bag_path,
                "topics": self.current_topics,
                "elapsed_seconds": elapsed,
                "recent_logs": self.recent_logs[-10:],
                "recording_stats": rec_stats,
                "storage_capabilities": caps,
                "active_slam_processes": active_slam,
                "heavy_topics_list": sorted(HEAVY_DERIVED_TOPICS),
                "storage": {
                    "total_gb": total_gb,
                    "used_gb": used_gb,
                    "free_gb": free_gb,
                    "percent_used": percent_used,
                    "est_minutes_at_15mbs": est_minutes,
                }
            }

    def _parse_metadata_counts(self, bag_path):
        """Parse topic message counts, storage_identifier, and duration from metadata.yaml."""
        info = {"storage_id": "unknown", "duration_s": None, "topic_counts": {}}
        meta_yaml = bag_path / "metadata.yaml"
        if not meta_yaml.exists():
            for sub in bag_path.glob("**/metadata.yaml"):
                meta_yaml = sub
                break
        if not meta_yaml.exists():
            return info
        try:
            text = meta_yaml.read_text(encoding="utf-8", errors="ignore")
            m_st = re.search(r"storage_identifier:\s*(\S+)", text)
            if m_st:
                info["storage_id"] = m_st.group(1).strip()
            m_dur = re.search(r"duration:\s*\n\s*nanoseconds:\s*(\d+)", text)
            if m_dur:
                info["duration_s"] = round(int(m_dur.group(1)) / 1e9, 2)
            # Match each topic_metadata block and its message_count
            cur_topic = None
            for line in text.splitlines():
                s = line.strip()
                if s.startswith("name:") and "/" in s:
                    cur_topic = s.split("name:", 1)[1].strip()
                elif s.startswith("message_count:") and cur_topic:
                    try:
                        info["topic_counts"][cur_topic] = int(s.split("message_count:", 1)[1].strip())
                    except Exception:
                        pass
                    cur_topic = None
        except Exception:
            pass
        return info

    def _natural_sort_key(self, p):
        return [int(tok) if tok.isdigit() else tok.lower() for tok in re.split(r"(\d+)", p.name)]

    def inspect_bag_quality(self, bag_path, force=False):
        """Fast quality check (<0.5s even on 16GB bags):
        - Scans /rslidar_points timestamp gaps across all .db3 split files
        - Computes initial roll/pitch tilt from first 50 /dog_imu_raw CDR messages
        - Summarizes RTK/odom coverage, heavy derived topics, and PASS/WARN/FAIL verdict
        """
        bag_path = Path(bag_path)
        cache_file = bag_path / "bag_quality.json"
        if not force and cache_file.exists():
            try:
                cached = json.loads(cache_file.read_text(encoding="utf-8"))
                if cached.get("schema_version") == 1:
                    return cached
            except Exception:
                pass

        t0 = time.time()
        meta_info = self._parse_metadata_counts(bag_path)
        db3_files = sorted(bag_path.glob("*.db3"), key=self._natural_sort_key)
        if not db3_files:
            db3_files = sorted(bag_path.glob("**/*.db3"), key=self._natural_sort_key)
        mcap_files = sorted(bag_path.glob("*.mcap"), key=self._natural_sort_key)
        if not mcap_files:
            mcap_files = sorted(bag_path.glob("**/*.mcap"), key=self._natural_sort_key)

        split_count = len(db3_files) if db3_files else len(mcap_files)
        storage_id = meta_info["storage_id"]
        if storage_id == "unknown":
            if mcap_files:
                storage_id = "mcap"
            elif db3_files:
                storage_id = "sqlite3"

        lidar_ts = []
        lidar_topic_used = None
        imu_rolls = []
        imu_pitches = []
        imu_acc_norms = []
        imu_sampled = False
        imu_topic_used = None
        db_topic_names = set(meta_info["topic_counts"].keys())

        for cand in LIDAR_TOPIC_CANDIDATES:
            if cand in db_topic_names:
                lidar_topic_used = cand
                break
        for cand in IMU_TOPIC_CANDIDATES:
            if cand in db_topic_names:
                imu_topic_used = cand
                break

        for db in db3_files:
            try:
                conn = sqlite3.connect(f"file:{db}?mode=ro", uri=True, timeout=3.0)
                cur = conn.cursor()
                cur.execute("SELECT id, name FROM topics")
                tmap = {name: tid for tid, name in cur.fetchall()}
                db_topic_names.update(tmap.keys())

                if lidar_topic_used is None:
                    for cand in LIDAR_TOPIC_CANDIDATES:
                        if cand in tmap:
                            lidar_topic_used = cand
                            break
                if imu_topic_used is None:
                    for cand in IMU_TOPIC_CANDIDATES:
                        if cand in tmap:
                            imu_topic_used = cand
                            break

                # 1. Fast timestamp-only scan for primary lidar topic
                lidar_tid = tmap.get(lidar_topic_used) if lidar_topic_used else None
                if lidar_tid is not None:
                    cur.execute("SELECT timestamp FROM messages WHERE topic_id=? ORDER BY timestamp", (lidar_tid,))
                    lidar_ts.extend(r[0] for r in cur.fetchall())

                # 2. Sample first 50 IMU frames to check initial horizontal stillness / tilt
                if not imu_sampled and imu_topic_used and imu_topic_used in tmap:
                    imu_tid = tmap[imu_topic_used]
                    cur.execute(
                        "SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp LIMIT 50",
                        (imu_tid,)
                    )
                    rows = cur.fetchall()
                    if rows:
                        imu_sampled = True
                        for (blob,) in rows:
                            try:
                                if not blob or len(blob) < 260:
                                    continue
                                flen = struct.unpack_from("<I", blob, 12)[0]
                                if flen > 256:
                                    continue
                                off = 16 + flen
                                rem = (off - 4) % 8
                                if rem:
                                    off += (8 - rem)
                                # orientation(32) + cov(72) + angular_vel(24) + cov(72) = 200 bytes -> linear_acceleration
                                if off + 224 > len(blob):
                                    continue
                                ax, ay, az = struct.unpack_from("<ddd", blob, off + 200)
                                g = math.sqrt(ax * ax + ay * ay + az * az)
                                # Support both m/s^2 (~9.81) and normalized g (~1.0), plus upside-down IMU mounting (az < 0)
                                if 0.5 < g < 30.0:
                                    pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
                                    roll = math.degrees(math.atan2(ay if az >= 0 else -ay, abs(az)))
                                    imu_rolls.append(roll)
                                    imu_pitches.append(pitch)
                                    imu_acc_norms.append(g)
                            except Exception:
                                continue
                conn.close()
            except Exception as e:
                self._log(f"[Quality] SQLite inspect error on {db.name}: {e}")

        # Compute lidar drop statistics
        lidar_stats = {
            "topic": lidar_topic_used,
            "present": (lidar_topic_used is not None and lidar_topic_used in db_topic_names),
            "frames": len(lidar_ts) if lidar_ts else (meta_info["topic_counts"].get(lidar_topic_used, 0) if lidar_topic_used else 0),
            "duration_s": meta_info["duration_s"] or 0.0,
            "avg_hz": 0.0,
            "max_dt_s": None,
            "gt_025s": 0,
            "gt_100s": 0,
            "est_dropped": 0,
            "max_gap_at_s": None,
            "top_gaps": [],
            "scanned_timestamps": bool(lidar_ts),
        }

        if len(lidar_ts) >= 2:
            lidar_ts.sort()
            t_start = lidar_ts[0]
            dur_s = (lidar_ts[-1] - t_start) / 1e9
            lidar_stats["duration_s"] = round(dur_s, 1)
            lidar_stats["avg_hz"] = round(len(lidar_ts) / dur_s, 2) if dur_s > 0.1 else 0.0
            expected = max(len(lidar_ts), int(round(dur_s * 10.0)) + 1)
            lidar_stats["est_dropped"] = max(0, expected - len(lidar_ts))

            max_dt = 0.0
            max_gap_at = 0.0
            gt025 = 0
            gt100 = 0
            gaps = []
            for i in range(1, len(lidar_ts)):
                dt = (lidar_ts[i] - lidar_ts[i - 1]) / 1e9
                if dt > max_dt:
                    max_dt = dt
                    max_gap_at = (lidar_ts[i - 1] - t_start) / 1e9
                if dt > 0.25:
                    gt025 += 1
                    gaps.append((dt, (lidar_ts[i - 1] - t_start) / 1e9))
                if dt > 1.0:
                    gt100 += 1
            gaps.sort(key=lambda x: x[0], reverse=True)
            lidar_stats["max_dt_s"] = round(max_dt, 3)
            lidar_stats["gt_025s"] = gt025
            lidar_stats["gt_100s"] = gt100
            lidar_stats["max_gap_at_s"] = round(max_gap_at, 1) if max_dt > 0.25 else None
            lidar_stats["top_gaps"] = [
                {"at_s": round(at, 1), "dt_s": round(dt, 3)} for dt, at in gaps[:5]
            ]

        # Compute IMU initial tilt statistics
        imu_stats = {
            "topic": imu_topic_used,
            "present": (imu_topic_used is not None and imu_topic_used in db_topic_names),
            "frames": meta_info["topic_counts"].get(imu_topic_used, 0) if imu_topic_used else 0,
            "init_roll_deg": None,
            "init_pitch_deg": None,
            "init_tilt_deg": None,
            "init_still": None,
        }
        if imu_rolls:
            avg_r = sum(imu_rolls) / len(imu_rolls)
            avg_p = sum(imu_pitches) / len(imu_pitches)
            tilt = math.sqrt(avg_r * avg_r + avg_p * avg_p)
            avg_g = sum(imu_acc_norms) / len(imu_acc_norms)
            var_g = sum((x - avg_g) ** 2 for x in imu_acc_norms) / len(imu_acc_norms)
            std_g = math.sqrt(var_g)
            imu_stats["init_roll_deg"] = round(avg_r, 2)
            imu_stats["init_pitch_deg"] = round(avg_p, 2)
            imu_stats["init_tilt_deg"] = round(tilt, 2)
            imu_stats["init_still"] = ((std_g / avg_g) < 0.035) if avg_g > 0.1 else False

        heavy_in_bag = sorted(t for t in db_topic_names if t in HEAVY_DERIVED_TOPICS)
        rtk_topics = {
            t: meta_info["topic_counts"].get(t, 0)
            for t in RTK_TOPIC_CANDIDATES
            if t in db_topic_names
        }
        odom_frames = 0
        for ot in ODOM_TOPIC_CANDIDATES:
            if ot in meta_info["topic_counts"]:
                odom_frames = meta_info["topic_counts"][ot]
                break

        # Overall verdict
        issues = []
        status = "PASS"
        if not lidar_stats["present"] or lidar_stats["frames"] == 0:
            status = "WARN"
            issues.append("未录制到雷达点云数据 (/lidar_transfer / /front_lidar / /rear_lidar / /rslidar_points)")
        elif lidar_stats["scanned_timestamps"]:
            if lidar_stats["gt_100s"] > 0 or lidar_stats["gt_025s"] >= 5:
                status = "FAIL"
                issues.append(
                    f"雷达严重丢帧：>0.25s 断档 {lidar_stats['gt_025s']} 次，"
                    f">1.0s 大断档 {lidar_stats['gt_100s']} 次，最大断档 {lidar_stats['max_dt_s']}s"
                )
            elif lidar_stats["gt_025s"] > 0:
                status = "WARN"
                issues.append(
                    f"雷达存在轻微抖动：>0.25s 断档 {lidar_stats['gt_025s']} 次，最大断档 {lidar_stats['max_dt_s']}s"
                )

        if imu_stats["init_tilt_deg"] is not None:
            if imu_stats["init_tilt_deg"] > 3.5:
                if status == "PASS":
                    status = "WARN"
                issues.append(
                    f"开录瞬间车体存在明显倾斜（Roll {imu_stats['init_roll_deg']}° / Pitch {imu_stats['init_pitch_deg']}°），"
                    f"离线建图易产生坡度斜漂，建议下次在平地静止站稳 3~5 秒再起步"
                )
            elif imu_stats["init_still"] is False:
                if status == "PASS":
                    status = "WARN"
                issues.append("开录前 0.1s 检测到机体晃动/已在起步，建议开录后保持静止站稳 3~5 秒")

        if heavy_in_bag:
            issues.append(f"包含高带宽派生/视频话题 ({', '.join(heavy_in_bag)})，长包录制建议移除")

        if status == "PASS":
            if lidar_stats["max_dt_s"] is not None:
                summary = f"合格 · 0丢帧 (max {lidar_stats['max_dt_s']}s)"
            else:
                summary = f"合格 ({storage_id}, {lidar_stats['frames']} 帧)"
        elif status == "WARN":
            if lidar_stats["gt_025s"] > 0:
                summary = f"注意 · 断档{lidar_stats['gt_025s']}次 (max {lidar_stats['max_dt_s']}s)"
            elif imu_stats["init_tilt_deg"] is not None and imu_stats["init_tilt_deg"] > 3.5:
                summary = f"注意 · 初始倾角 {imu_stats['init_tilt_deg']}°"
            else:
                summary = "注意 · 请查看体检详情"
        else:
            summary = f"严重丢帧 · {lidar_stats['gt_025s']}次断档 (max {lidar_stats['max_dt_s']}s)"

        report = {
            "schema_version": 1,
            "checked_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "scan_time_s": round(time.time() - t0, 3),
            "status": status,
            "summary": summary,
            "storage_id": storage_id,
            "split_count": split_count,
            "lidar": lidar_stats,
            "imu": imu_stats,
            "odom_frames": odom_frames,
            "rtk_topics": rtk_topics,
            "heavy_topics": heavy_in_bag,
            "issues": issues,
        }

        try:
            cache_file.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
        except Exception:
            pass
        return report

    def list_bags(self):
        bags = []
        if not self.bag_dir.exists():
            return bags

        for entry in self.bag_dir.iterdir():
            if entry.is_dir() and not entry.name.startswith("."):
                total_size = 0
                split_count = 0
                has_diag = (entry / "unitree_b2_planner.log").exists() or (entry / "diag_meta.json").exists()
                for f in entry.rglob("*"):
                    if f.is_file():
                        total_size += f.stat().st_size
                        if f.suffix in (".db3", ".mcap"):
                            split_count += 1
                mtime = entry.stat().st_mtime
                mtime_str = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(mtime))
                size_str = self._format_size(total_size)

                quality_brief = None
                qfile = entry / "bag_quality.json"
                if qfile.exists():
                    try:
                        qd = json.loads(qfile.read_text(encoding="utf-8"))
                        quality_brief = {
                            "status": qd.get("status"),
                            "summary": qd.get("summary"),
                            "max_dt_s": (qd.get("lidar") or {}).get("max_dt_s"),
                            "gt_025s": (qd.get("lidar") or {}).get("gt_025s"),
                            "gt_100s": (qd.get("lidar") or {}).get("gt_100s"),
                            "init_tilt_deg": (qd.get("imu") or {}).get("init_tilt_deg"),
                        }
                    except Exception:
                        pass

                bags.append({
                    "name": entry.name,
                    "path": str(entry),
                    "size_bytes": total_size,
                    "size_str": size_str,
                    "split_count": split_count,
                    "mtime": mtime,
                    "mtime_str": mtime_str,
                    "has_diag": has_diag,
                    "quality": quality_brief,
                })

        bags.sort(key=lambda x: x["mtime"], reverse=True)
        return bags

    def _format_size(self, size_bytes):
        if size_bytes < 1024 * 1024:
            return f"{size_bytes / 1024:.1f} KB"
        elif size_bytes < 1024 * 1024 * 1024:
            return f"{size_bytes / (1024 * 1024):.1f} MB"
        else:
            return f"{size_bytes / (1024 * 1024 * 1024):.2f} GB"

    def delete_bag(self, name):
        if not name or ".." in name or "/" in name or "\\" in name:
            return False, "非法包名称"
        target = self.bag_dir / name
        if not target.exists() or not target.is_dir():
            return False, "录包目录不存在"
        
        with self.lock:
            if self.current_bag_name == name and self.process is not None:
                return False, "无法删除正在录制中的包"

        try:
            shutil.rmtree(target)
            return True, "删除成功"
        except Exception as e:
            try:
                subprocess.run(
                    ["docker", "exec", "-u", "0", DOCKER_CONTAINER, "rm", "-rf", f"{CONTAINER_BAG_DIR}/{name}"],
                    timeout=5
                )
                return True, "删除成功"
            except Exception as e2:
                return False, f"删除失败: {e} / {e2}"

    def analyze_bag(self, name):
        if not name or ".." in name or "/" in name or "\\" in name:
            return False, "非法包名称", {}
        bag_path = self.bag_dir / name
        if not bag_path.exists() or not bag_path.is_dir():
            return False, "录包目录不存在", {}

        result = {
            "bag_name": name,
            "has_planner_log": False,
            "has_localizer_log": False,
            "has_config": False,
            "bag_size_str": self._format_size(sum(f.stat().st_size for f in bag_path.rglob("*") if f.is_file())),
            "dwa_empty_count": 0,
            "dwa_error_samples": [],
            "zero_velocity_cmd_count": 0,
            "nav_status_events": [],
            "recorded_topics": [],
            "config_summary": {},
            "recommendations": []
        }

        # 1. Read metadata.yaml
        meta_yaml = bag_path / "metadata.yaml"
        if not meta_yaml.exists():
            for sub in bag_path.glob("**/metadata.yaml"):
                meta_yaml = sub
                break

        topics_info = []
        if meta_yaml.exists():
            try:
                content = meta_yaml.read_text(encoding="utf-8", errors="ignore")
                for line in content.splitlines():
                    if "name:" in line and "/" in line:
                        parts = line.strip().split("name:")
                        if len(parts) > 1:
                            tname = parts[1].strip()
                            if tname and tname not in topics_info:
                                topics_info.append(tname)
                result["recorded_topics"] = topics_info
            except Exception:
                pass

        # 2. Parse robot navigation config yaml (Agibot D1 Max first, fallback to Unitree B2)
        cfg_file = None
        for cfg_name in ("config_agibot_d1_max.yaml", "config_unitree_b2.yaml"):
            cand = bag_path / cfg_name
            if cand.exists():
                cfg_file = cand
                break
            host_cand = HOST_WS / "install/jezetek_plan_and_controller/share/jezetek_plan_and_controller/config" / cfg_name
            if host_cand.exists():
                cfg_file = host_cand
                break
        if cfg_file is None:
            for cfg_name in ("config_agibot_d1_max.yaml", "config_unitree_b2.yaml"):
                c_yaml = f"/release_workspace/jezetek_navigation_ws/install/jezetek_plan_and_controller/share/jezetek_plan_and_controller/config/{cfg_name}"
                try:
                    res_cp = subprocess.run(
                        ["docker", "cp", f"{DOCKER_CONTAINER}:{c_yaml}", str(bag_path / cfg_name)],
                        capture_output=True, timeout=5
                    )
                    if res_cp.returncode == 0 and (bag_path / cfg_name).exists():
                        cfg_file = bag_path / cfg_name
                        break
                except Exception:
                    pass
        if cfg_file and cfg_file.exists():
            result["has_config"] = True
            try:
                cfg_text = cfg_file.read_text(encoding="utf-8", errors="ignore")
                for line in cfg_text.splitlines():
                    line = line.strip()
                    if line.startswith("robot_size:"):
                        result["config_summary"]["robot_size"] = line.split(":", 1)[1].strip()
                    elif line.startswith("predict_time:"):
                        result["config_summary"]["predict_time"] = line.split(":", 1)[1].strip()
                    elif line.startswith("det_omega:"):
                        result["config_summary"]["det_omega"] = line.split(":", 1)[1].strip()
                    elif line.startswith("ground_points_threshold:"):
                        result["config_summary"]["ground_points_threshold"] = line.split(":", 1)[1].strip()
                    elif line.startswith("default_velocity_percentage:"):
                        result["config_summary"]["default_velocity_percentage"] = line.split(":", 1)[1].strip()
                    elif line.startswith("dynamic_obstacles_ranges:"):
                        result["config_summary"]["dynamic_obstacles_ranges"] = line.split(":", 1)[1].strip()
                    elif line.startswith("local_planner:"):
                        result["config_summary"]["local_planner"] = line.split(":", 1)[1].strip()
                    elif line.startswith("min_obstacle_dist:"):
                        result["config_summary"]["min_obstacle_dist"] = line.split(":", 1)[1].strip()
            except Exception:
                pass

        # 3. Parse unitree_b2_planner.log
        p_log = bag_path / "unitree_b2_planner.log"
        if not p_log.exists():
            # Try to fetch latest from container
            try:
                subprocess.run(
                    ["docker", "cp", f"{DOCKER_CONTAINER}:/tmp/unitree_b2_planner.log", str(bag_path / "unitree_b2_planner.log")],
                    timeout=5
                )
                if (bag_path / "unitree_b2_planner.log").exists():
                    p_log = bag_path / "unitree_b2_planner.log"
            except Exception:
                pass

        if p_log.exists():
            result["has_planner_log"] = True
            try:
                with open(p_log, "r", encoding="utf-8", errors="ignore") as f:
                    lines = f.readlines()
                dwa_empty = 0
                error_samples = []
                for idx, line in enumerate(lines):
                    line_s = line.strip()
                    if "trajectory_evaluations_tmp.size() == 0" in line_s or "computeDWACommand: trajectory_evaluations is empty" in line_s:
                        dwa_empty += 1
                        if len(error_samples) < 5:
                            error_samples.append(f"行 {idx+1}: {line_s}")
                    if "computeCommand: velocity_percentage" in line_s:
                        result["zero_velocity_cmd_count"] += 1
                    if "reach the target point" in line_s.lower() or "target arrived" in line_s.lower():
                        if "目标点已到达" not in result["nav_status_events"]:
                            result["nav_status_events"].append("目标点已到达")
                result["dwa_empty_count"] = dwa_empty
                result["dwa_error_samples"] = error_samples
            except Exception as e:
                result["log_parse_error"] = str(e)

        # 0. Fast bag quality inspection (lidar frame drop & initial IMU tilt)
        quality = self.inspect_bag_quality(bag_path, force=False)
        result["quality"] = quality

        # 4. Generate AI Tuning Recommendations
        recs = []
        if quality:
            q_status = quality.get("status")
            ql = quality.get("lidar") or {}
            qi = quality.get("imu") or {}
            lidar_name = ql.get("topic") or "雷达点云"
            if q_status == "FAIL":
                recs.append(
                    f"🔴 录包质量不合格：{lidar_name} 发生严重丢帧（>0.25s 断档 {ql.get('gt_025s')} 次，"
                    f">1.0s 大断档 {ql.get('gt_100s')} 次，最大断档 {ql.get('max_dt_s')}s，约丢 {ql.get('est_dropped')} 帧）。"
                    f"不建议用此包离线建图，容易出现里程计跳步和地图分层！"
                )
            elif q_status == "WARN":
                recs.append(f"🟡 录包质量需注意：{quality.get('summary')}")
            else:
                recs.append(
                    f"🟢 录包质量合格：{lidar_name} 共 {ql.get('frames')} 帧（{ql.get('avg_hz')} Hz），"
                    f">0.25s 断档 0 次，最大帧间隔 {ql.get('max_dt_s')}s。"
                )
            for iss in quality.get("issues") or []:
                recs.append(f"⚠️ 体检发现：{iss}")
            if qi.get("init_tilt_deg") is not None and qi.get("init_tilt_deg") <= 3.5:
                recs.append(
                    f"✅ 开录初始姿态平稳：Roll {qi.get('init_roll_deg')}° / Pitch {qi.get('init_pitch_deg')}°"
                    f"（合成倾角 {qi.get('init_tilt_deg')}°，适合 gravity_align 初始化）。"
                )

        if result["dwa_empty_count"] > 0:
            recs.append(f"⚠️ 检测到 {result['dwa_empty_count']} 次局部候选轨迹因避障碰撞判空（出现停障或转弯死锁）。")
            recs.append("💡 调参建议 1: 检查 /cloud_dynamic_map 是否有地面杂点或斜坡噪点侵入机身包围盒，可在 config_agibot_d1_max.yaml 中检查 dynamic_ground_threshold / ground_points_threshold。")
            recs.append(f"💡 调参建议 2: 检查机器狗包围盒 robot_size（当前为 {result['config_summary'].get('robot_size', '[0.93, 0.7, 0.585]')}）。若在窄道通行，可核实宽度及 min_obstacle_dist 参数。")
            recs.append("💡 调参建议 3: 检查局部规划器参数（TEB min_obstacle_dist / DWA det_omega 与 predict_time），适当提高窄道绕行裕度。")
        elif result["has_planner_log"]:
            recs.append("✅ 规划器未出现局部轨迹全盘清空的死锁情况，局部避障候选轨迹正常生成。")

        if not result["has_planner_log"]:
            recs.append("ℹ️ 该包未包含独立的 unitree_b2_planner.log（若为纯建图/RTK 原始数据包则正常）。")

        result["recommendations"] = recs
        return True, "诊断分析完成", result


class LiveRadarManager:
    """On-demand ROS 2 radar streamer (/laser_scan + /cloud_dynamic_map) with idle auto-stop."""

    def __init__(self, base_dir: Path, docker_container: str, ros_setup_cmd: str):
        self.script_path = Path(base_dir) / "radar_bridge.py"
        self.docker_container = docker_container
        self.ros_setup_cmd = ros_setup_cmd
        self.lock = threading.Lock()
        self.proc = None
        self.latest_frame = {"ts": 0, "dyn_pts": [], "scan_pts": [], "scan_source": "", "pose": None}
        self.last_client_ts = 0.0
        self._watchdog_started = False

    def _is_container_running(self):
        try:
            res = subprocess.run(
                ["docker", "ps", "--format", "{{.Names}}"],
                capture_output=True, text=True, timeout=2
            )
            return self.docker_container in res.stdout.splitlines()
        except Exception:
            return False

    def _ensure_running(self):
        with self.lock:
            if self.proc is not None and self.proc.poll() is None:
                return
            if not self.script_path.exists() or not self._is_container_running():
                return
            try:
                subprocess.run(
                    ["docker", "cp", str(self.script_path), f"{self.docker_container}:/tmp/_remote_bag_radar_bridge.py"],
                    capture_output=True, timeout=4
                )
                cmd = [
                    "docker", "exec", "-i", self.docker_container, "bash", "-c",
                    f"{self.ros_setup_cmd} && exec python3 -u /tmp/_remote_bag_radar_bridge.py"
                ]
                self.proc = subprocess.Popen(
                    cmd,
                    start_new_session=True,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    text=True,
                    bufsize=1,
                )
                threading.Thread(target=self._reader_loop, args=(self.proc,), daemon=True).start()
                if not self._watchdog_started:
                    self._watchdog_started = True
                    threading.Thread(target=self._watchdog_loop, daemon=True).start()
            except Exception as e:
                print(f"[LiveRadar] Start error: {e}", flush=True)
                self.proc = None

    def _reader_loop(self, proc):
        try:
            for line in iter(proc.stdout.readline, ""):
                if not line:
                    break
                line = line.strip()
                if not line:
                    continue
                try:
                    data = json.loads(line)
                    with self.lock:
                        self.latest_frame = data
                except Exception:
                    pass
        except Exception:
            pass

    def _watchdog_loop(self):
        while True:
            time.sleep(3.0)
            with self.lock:
                if self.proc is None:
                    continue
                idle = time.time() - self.last_client_ts
                if idle > 20.0:
                    self._stop_locked()

    def _stop_locked(self):
        if self.proc is not None:
            try:
                subprocess.run(
                    ["docker", "exec", self.docker_container, "pkill", "-2", "-f", "/tmp/_remote_bag_radar_bridge.py"],
                    capture_output=True, timeout=3
                )
            except Exception:
                pass
            try:
                self.proc.wait(timeout=2)
            except Exception:
                try:
                    os.killpg(self.proc.pid, signal.SIGTERM)
                except Exception:
                    pass
            self.proc = None

    def stop(self):
        with self.lock:
            self._stop_locked()

    def get_latest(self):
        self.last_client_ts = time.time()
        self._ensure_running()
        with self.lock:
            frame = dict(self.latest_frame)
            frame["active"] = (self.proc is not None and self.proc.poll() is None)
            return frame


recorder_mgr = UnitreeB2BagRecorderManager()
perf_mgr = PerfLogRecorder(
    base_dir=Path(BASE_DIR),
    docker_container=DOCKER_CONTAINER,
    ros_setup_cmd=ROS_SETUP_CMD,
    pcds_base=HOST_WS / "pcds",
)
radar_mgr = LiveRadarManager(
    base_dir=Path(BASE_DIR),
    docker_container=DOCKER_CONTAINER,
    ros_setup_cmd=ROS_SETUP_CMD,
)


class UnitreeB2RequestHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def send_json(self, data, status=200):
        body = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
        self.end_headers()
        self.wfile.write(body)

    def do_HEAD(self):
        parsed = urlparse(self.path)
        path = parsed.path
        if path in ("/", "/index.html"):
            index_path = os.path.join(BASE_DIR, "index.html")
            if os.path.exists(index_path):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(os.path.getsize(index_path)))
                self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
                self.end_headers()
                return
        self.send_response(200)
        self.end_headers()

    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path
        params = parse_qs(parsed.query)

        # Static assets
        if path.startswith("/static/"):
            rel_path = path[len("/static/"):].lstrip("/")
            file_path = os.path.join(BASE_DIR, "static", rel_path)
            if os.path.isfile(file_path):
                if file_path.endswith(".js"):
                    mime = "application/javascript"
                elif file_path.endswith(".css"):
                    mime = "text/css"
                elif file_path.endswith(".png"):
                    mime = "image/png"
                else:
                    mime = "application/octet-stream"
                self.send_response(200)
                self.send_header("Content-Type", f"{mime}; charset=utf-8")
                self.send_header("Content-Length", str(os.path.getsize(file_path)))
                self.send_header("Cache-Control", "public, max-age=86400")
                self.end_headers()
                with open(file_path, "rb") as f:
                    shutil.copyfileobj(f, self.wfile, length=64 * 1024)
                return
            else:
                self.send_error(404, "Static file not found")
                return

        # Root / index.html
        if path in ("", "/", "/index.html"):
            index_path = os.path.join(BASE_DIR, "index.html")
            if os.path.exists(index_path):
                with open(index_path, "rb") as f:
                    content = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(content)))
                self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
                self.end_headers()
                self.wfile.write(content)
            else:
                self.send_error(404, "index.html not found")
            return

        # API: Status
        if path == "/api/status":
            self.send_json(recorder_mgr.get_status())
            return

        # API: Topics
        if path == "/api/topics":
            force = params.get("refresh", ["0"])[0] == "1"
            topics = recorder_mgr.get_topics(force_refresh=force)
            self.send_json({"topics": topics})
            return

        # API: Bags list
        if path == "/api/bags":
            bags = recorder_mgr.list_bags()
            self.send_json({"bags": bags})
            return

        # API: Analyze Bag
        if path == "/api/bags/analyze":
            name = params.get("name", [""])[0]
            success, msg, data = recorder_mgr.analyze_bag(name)
            self.send_json({"success": success, "message": msg, "data": data})
            return

        # API: Fast Quality Check (lidar drops + initial IMU tilt)
        if path == "/api/bags/check":
            name = params.get("name", [""])[0]
            force = params.get("force", ["0"])[0] == "1"
            if not name or ".." in name or "/" in name or "\\" in name:
                self.send_json({"success": False, "message": "非法包名称"}, status=400)
                return
            bag_path = recorder_mgr.bag_dir / name
            if not bag_path.exists() or not bag_path.is_dir():
                self.send_json({"success": False, "message": "录包目录不存在"}, status=404)
                return
            report = recorder_mgr.inspect_bag_quality(bag_path, force=force)
            self.send_json({"success": True, "message": "体检完成", "data": report})
            return

        # API: Download Bag as ZIP
        if path == "/api/bags/download":
            name = params.get("name", [""])[0]
            if not name or ".." in name or "/" in name:
                self.send_error(400, "Invalid bag name")
                return

            bag_path = recorder_mgr.bag_dir / name
            if not bag_path.exists() or not bag_path.is_dir():
                self.send_error(404, "Bag directory not found")
                return

            try:
                temp_dir = tempfile.mkdtemp()
                zip_filename = f"{name}.zip"
                zip_path = os.path.join(temp_dir, zip_filename)

                with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as zf:
                    for root, dirs, files in os.walk(bag_path):
                        for file in files:
                            file_path = os.path.join(root, file)
                            arcname = os.path.relpath(file_path, bag_path)
                            zf.write(file_path, arcname)

                zip_size = os.path.getsize(zip_path)
                self.send_response(200)
                self.send_header("Content-Type", "application/zip")
                self.send_header("Content-Disposition", f'attachment; filename="{zip_filename}"')
                self.send_header("Content-Length", str(zip_size))
                self.end_headers()

                with open(zip_path, "rb") as zf:
                    shutil.copyfileobj(zf, self.wfile, length=64 * 1024)

                shutil.rmtree(temp_dir, ignore_errors=True)
            except Exception as e:
                self.send_error(500, f"Zip error: {e}")
            return


        # API: Live Radar PointCloud & Dynamic Obstacles
        if path == "/api/radar/live":
            self.send_json(radar_mgr.get_latest())
            return

        # API: Mapping Monitor Status
        if path == "/api/monitor/status":
            self.send_json(perf_mgr.get_status())
            return

        # API: Mapping Monitor Report
        if path == "/api/monitor/report":
            sess = params.get("session", [""])[0].strip()
            sname, text = perf_mgr.read_report(sess)
            self.send_json({"success": bool(text), "session": sname, "report": text})
            return

        # API: Download Performance & Log Archive as ZIP
        if path == "/api/monitor/download":
            sess = params.get("session", [""])[0].strip()
            temp_dir, zip_path = perf_mgr.build_zip(sess)
            if not zip_path:
                self.send_error(404, "Performance session not found")
                return
            try:
                zip_size = os.path.getsize(zip_path)
                zip_filename = os.path.basename(zip_path)
                self.send_response(200)
                self.send_header("Content-Type", "application/zip")
                self.send_header("Content-Disposition", f'attachment; filename="{zip_filename}"')
                self.send_header("Content-Length", str(zip_size))
                self.end_headers()
                with open(zip_path, "rb") as zf:
                    shutil.copyfileobj(zf, self.wfile, length=64 * 1024)
            finally:
                shutil.rmtree(temp_dir, ignore_errors=True)
            return

        self.send_error(404, "Not Found")

    def do_POST(self):
        parsed = urlparse(self.path)
        path = parsed.path

        content_length = int(self.headers.get("Content-Length", 0))
        post_data = self.rfile.read(content_length) if content_length > 0 else b"{}"
        try:
            req_json = json.loads(post_data.decode("utf-8")) if post_data else {}
        except Exception:
            req_json = {}

        # API: Start Recording
        if path == "/api/start":
            bag_name = req_json.get("bag_name") or req_json.get("session_name") or ""
            bag_name = bag_name.strip()
            topics = req_json.get("topics", [])
            storage = req_json.get("storage", "auto")
            split_size_gb = req_json.get("split_size_gb", DEFAULT_SPLIT_SIZE_GB)
            cache_size_mb = req_json.get("cache_size_mb", DEFAULT_CACHE_SIZE_MB)
            success, msg, data = recorder_mgr.start_recording(
                bag_name, topics,
                storage=storage,
                split_size_gb=split_size_gb,
                cache_size_mb=cache_size_mb,
            )
            self.send_json({"success": success, "message": msg, "data": data})
            return

        # API: Stop Recording
        if path == "/api/stop":
            success, msg, data = recorder_mgr.stop_recording()
            self.send_json({"success": success, "message": msg, "data": data})
            return

        # API: Tag (Scene / Distance Marker)
        if path == "/api/tag":
            dist = req_json.get("distance_m", "")
            tag = req_json.get("tag", "")
            notes = req_json.get("notes", "")
            success, msg = recorder_mgr.add_scene_tag(dist, tag, notes)
            self.send_json({"success": success, "message": msg})
            return

        # API: Delete Bag
        if path == "/api/bags/delete":
            name = req_json.get("name", "").strip()
            success, msg = recorder_mgr.delete_bag(name)
            self.send_json({"success": success, "message": msg})
            return

        # API: Performance & Log Monitor Start
        if path == "/api/monitor/start":
            sess_name = (req_json.get("session_name") or req_json.get("map_name") or "").strip()
            interval_sec = req_json.get("interval_sec", 1.0)
            capture_ros = req_json.get("capture_ros", True)
            linked_bag = (req_json.get("linked_bag") or "").strip()
            ok, msg, data = perf_mgr.start(
                session_name=sess_name,
                interval_sec=interval_sec,
                capture_ros=capture_ros,
                linked_bag=linked_bag,
            )
            self.send_json({"success": ok, "message": msg, "data": data})
            return

        # API: Performance & Log Monitor Stop
        if path == "/api/monitor/stop":
            ok, msg, data = perf_mgr.stop()
            data = data or {}
            self.send_json({
                "success": ok,
                "message": msg,
                "session": data.get("session"),
                "report": data.get("report", ""),
                "meta": data.get("meta"),
            })
            return

        # API: Delete Performance & Log Session
        if path == "/api/monitor/delete":
            sess = (req_json.get("session") or req_json.get("name") or "").strip()
            ok, msg = perf_mgr.delete_session(sess)
            self.send_json({"success": ok, "message": msg})
            return

        self.send_error(404, "Not Found")


def run_server(port=DEFAULT_PORT):
    server_address = ("0.0.0.0", port)
    httpd = ThreadingHTTPServer(server_address, UnitreeB2RequestHandler)
    ips = []
    try:
        out = subprocess.check_output(["hostname", "-I"], text=True, timeout=2).strip()
        ips = [ip for ip in out.split() if ":" not in ip]
    except Exception:
        pass
    print("=" * 64)
    print(" Agibot D1 Max / Orin NX ROS 2 Bag Web Recorder is RUNNING")
    if ips:
        for ip in ips:
            print(f" Access URL           : http://{ip}:{port}")
    else:
        print(f" Access URL           : http://192.168.168.100:{port}")
    print(f" Docker Container     : {DOCKER_CONTAINER}")
    print(f" Bag Storage Location : {recorder_mgr.bag_dir}")
    print(f" Convenience Symlink  : {SYMLINK_ROSBAGS}")
    print("=" * 64)

    def sig_handler(sig, frame):
        print("\n[Server] Shutting down gracefully...")
        recorder_mgr.stop_recording()
        perf_mgr.stop()
        radar_mgr.stop()
        threading.Thread(target=httpd.shutdown).start()

    signal.signal(signal.SIGINT, sig_handler)
    signal.signal(signal.SIGTERM, sig_handler)

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
        print("[Server] Stopped.")


if __name__ == "__main__":
    port = DEFAULT_PORT
    if len(sys.argv) > 1 and sys.argv[1].isdigit():
        port = int(sys.argv[1])
    run_server(port)
