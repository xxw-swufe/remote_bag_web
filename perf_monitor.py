#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Agibot D1 Max / Orin NX Performance & Mapping/Navigation Log Monitor
- Per-core CPU usage & frequency monitoring (/proc/stat + cpufreq)
- Memory, Swap, GPU (sysfs / tegrastats), Thermal zones, Disk I/O
- Key ROS / SLAM / Navigation process resource & core affinity (PSR) tracking
- Incremental log capture from container /tmp/*.log, docker logs, host robot_launch_log,
  active YAML configs, and ROS 2 /rosout + state topics.
- Zero external pip dependencies (Python 3 Standard Library only).
"""

import csv
import io
import json
import os
import re
import shutil
import signal
import subprocess
import tarfile
import tempfile
import threading
import time
from pathlib import Path

KEY_PROCESS_KEYWORDS = (
    "lidar_transfer",
    "pointlio",
    "fast_lio",
    "lio_sam",
    "pgo",
    "planner",
    "controller",
    "localizer",
    "rmw_zenohd",
    "zenoh",
    "nav_system_mqtt",
    "ros2 bag",
    "detect_move",
    "mosquitto",
    "deal_log",
    "navigation_server",
)

CONTAINER_CONFIG_CANDIDATES = (
    "/release_workspace/jezetek_navigation_ws/install/jezetek_plan_and_controller/share/jezetek_plan_and_controller/config/config_agibot_d1_max.yaml",
    "/release_workspace/jezetek_navigation_ws/install/jezetek_plan_and_controller/share/jezetek_plan_and_controller/config/config_unitree_b2.yaml",
    "/release_workspace/jezetek_navigation_ws/install/point_lio/share/point_lio/config/agi_robosense.yaml",
    "/release_workspace/jezetek_navigation_ws/install/point_lio/share/point_lio/config/agi_robosense_localizer.yaml",
    "/release_workspace/jezetek_navigation_ws/install/lidar_fusion/share/lidar_fusion/config/lidar_transfer.yaml",
)

GPU_LOAD_SYSFS_PATHS = (
    "/sys/devices/gpu.0/load",
    "/sys/devices/platform/17000000.ga10b/load",
    "/sys/devices/platform/gpu.0/load",
)

MAX_INCREMENTAL_BYTES_PER_FILE = 15 * 1024 * 1024  # Cap single exploding log slice to last 15 MB


def _format_size(size_bytes: int) -> str:
    if size_bytes < 1024:
        return f"{size_bytes} B"
    if size_bytes < 1024 * 1024:
        return f"{size_bytes / 1024:.1f} KB"
    if size_bytes < 1024 * 1024 * 1024:
        return f"{size_bytes / (1024 * 1024):.1f} MB"
    return f"{size_bytes / (1024 * 1024 * 1024):.2f} GB"


class PerfLogRecorder:
    def __init__(
        self,
        base_dir: Path,
        docker_container: str,
        ros_setup_cmd: str,
        pcds_base: Path,
        host_log_dir: Path = None,
    ):
        self.base_dir = Path(base_dir)
        self.sessions_dir = self.base_dir / "perf_sessions"
        self.sessions_dir.mkdir(parents=True, exist_ok=True)
        self.docker_container = docker_container
        self.ros_setup_cmd = ros_setup_cmd
        self.pcds_base = Path(pcds_base)
        if host_log_dir is not None:
            self.host_log_dir = Path(host_log_dir)
        elif os.environ.get("BAG_HOST_LOG_DIR"):
            self.host_log_dir = Path(os.environ["BAG_HOST_LOG_DIR"])
        else:
            cand_home = Path.home() / "robot_launch_log"
            cand_robot = Path("/home/robot/robot_launch_log")
            self.host_log_dir = cand_home if cand_home.exists() else cand_robot
        self.ros_logger_script = self.base_dir / "ros_state_logger.py"

        self.lock = threading.RLock()
        self.running = False
        self.stop_event = threading.Event()
        self.sampler_thread = None

        self.session_name = None
        self.session_dir = None
        self.interval_sec = 1.0
        self.capture_ros = True
        self.linked_bag = ""
        self.start_epoch = 0.0
        self.start_iso_utc = ""
        self.start_str = ""

        self.latest_sample = None
        self.samples_history = []  # Compact list for summary aggregation
        self.proc_stats_agg = {}   # label -> {samples, cpu_sum, cpu_max, mem_max, psrs: set}

        self._prev_proc_stat = None
        self._prev_disk_bytes = None
        self._prev_disk_ts = 0.0

        self._host_log_offsets = {}
        self._container_log_offsets = {}
        self._container_ros_dir = None
        self._ros_proc = None

        self._tegra_proc = None
        self._tegra_gpu_pct = None
        self._tegra_lock = threading.Lock()

    def _log(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        print(f"[{ts}] [PerfMonitor] {msg}", flush=True)

    # ------------------------------------------------------------------
    # Low-level system samplers (Linux /proc, /sys, ps, tegrastats)
    # ------------------------------------------------------------------
    def _read_proc_stat(self):
        stats = {}
        try:
            with open("/proc/stat", "r", encoding="utf-8") as f:
                for line in f:
                    if not line.startswith("cpu"):
                        break
                    parts = line.split()
                    name = parts[0]
                    if name == "cpu" or (name.startswith("cpu") and name[3:].isdigit()):
                        vals = [int(x) for x in parts[1:11]]
                        while len(vals) < 8:
                            vals.append(0)
                        idle = vals[3] + vals[4]  # idle + iowait
                        total = sum(vals[:8])
                        stats[name] = (total, idle)
        except Exception:
            pass
        return stats

    def _compute_cpu_usages(self):
        cur = self._read_proc_stat()
        prev = self._prev_proc_stat
        self._prev_proc_stat = cur

        core_names = sorted(
            [k for k in cur.keys() if k != "cpu"],
            key=lambda k: int(k[3:])
        )
        if not prev:
            return 0.0, [0.0 for _ in core_names], len(core_names)

        def calc(name):
            if name not in cur or name not in prev:
                return 0.0
            dt = cur[name][0] - prev[name][0]
            di = cur[name][1] - prev[name][1]
            if dt <= 0:
                return 0.0
            pct = (1.0 - (di / dt)) * 100.0
            return round(max(0.0, min(100.0, pct)), 1)

        total_pct = calc("cpu")
        cores_pct = [calc(c) for c in core_names]
        return total_pct, cores_pct, len(core_names)

    def _read_cpu_freqs(self, n_cores: int):
        freqs = []
        for i in range(n_cores):
            p = Path(f"/sys/devices/system/cpu/cpu{i}/cpufreq/scaling_cur_freq")
            mhz = None
            try:
                if p.exists():
                    mhz = int(round(int(p.read_text().strip()) / 1000.0))
            except Exception:
                pass
            freqs.append(mhz)

        if any(f is None for f in freqs):
            try:
                idx = 0
                with open("/proc/cpuinfo", "r", encoding="utf-8", errors="ignore") as f:
                    for line in f:
                        if line.lower().startswith("cpu mhz"):
                            val = int(round(float(line.split(":", 1)[1].strip())))
                            if idx < len(freqs) and freqs[idx] is None:
                                freqs[idx] = val
                            idx += 1
            except Exception:
                pass
        return [f if f is not None else 0 for f in freqs]

    def _read_meminfo(self):
        info = {}
        try:
            with open("/proc/meminfo", "r", encoding="utf-8") as f:
                for line in f:
                    if ":" not in line:
                        continue
                    k, v = line.split(":", 1)
                    num = int(v.strip().split()[0])  # KiB
                    info[k] = num
        except Exception:
            pass
        total_kb = info.get("MemTotal", 0)
        avail_kb = info.get("MemAvailable", info.get("MemFree", 0))
        used_kb = max(0, total_kb - avail_kb)
        swap_total = info.get("SwapTotal", 0)
        swap_free = info.get("SwapFree", 0)
        swap_used_mb = round(max(0, swap_total - swap_free) / 1024.0, 1)
        mem_total_gb = round(total_kb / (1024 * 1024), 2)
        mem_used_gb = round(used_kb / (1024 * 1024), 2)
        mem_pct = round((used_kb / total_kb) * 100.0, 1) if total_kb > 0 else 0.0
        return {
            "mem_total_gb": mem_total_gb,
            "mem_used_gb": mem_used_gb,
            "mem_pct": mem_pct,
            "swap_used_mb": swap_used_mb,
        }

    def _read_thermals(self):
        temps = {"temp_cpu_c": None, "temp_gpu_c": None, "temp_soc_c": None, "temp_tj_c": None}
        soc_vals = []
        fallback_max = None
        try:
            for z in Path("/sys/class/thermal").glob("thermal_zone*"):
                try:
                    ztype = (z / "type").read_text(encoding="utf-8").strip().lower()
                    raw = int((z / "temp").read_text(encoding="utf-8").strip())
                    c = round(raw / 1000.0, 1) if raw > 200 else round(float(raw), 1)
                    if c < -20 or c > 130:
                        continue
                    if fallback_max is None or c > fallback_max:
                        fallback_max = c
                    if "cpu" in ztype or "x86_pkg" in ztype:
                        temps["temp_cpu_c"] = c
                    elif "gpu" in ztype:
                        temps["temp_gpu_c"] = c
                    elif ztype.startswith("soc"):
                        soc_vals.append(c)
                    elif ztype.startswith("tj"):
                        temps["temp_tj_c"] = c
                except Exception:
                    continue
        except Exception:
            pass
        if soc_vals:
            temps["temp_soc_c"] = round(max(soc_vals), 1)
        if temps["temp_cpu_c"] is None and fallback_max is not None:
            temps["temp_cpu_c"] = fallback_max
        return temps

    def _read_disk_bytes(self):
        read_b = 0
        write_b = 0
        try:
            with open("/proc/diskstats", "r", encoding="utf-8") as f:
                for line in f:
                    parts = line.split()
                    if len(parts) < 14:
                        continue
                    dev = parts[2]
                    if dev.startswith("loop") or dev.startswith("ram") or dev.startswith("zram"):
                        continue
                    # Match whole disks only (nvme0n1, mmcblk0, sda, vda) to avoid double-counting partitions
                    if re.match(r"^(nvme\d+n\d+|mmcblk\d+|sd[a-z]+|vd[a-z]+)$", dev):
                        read_b += int(parts[5]) * 512
                        write_b += int(parts[9]) * 512
        except Exception:
            pass
        return read_b, write_b

    def _compute_disk_io(self):
        now = time.time()
        rb, wb = self._read_disk_bytes()
        prev = self._prev_disk_bytes
        prev_ts = self._prev_disk_ts
        self._prev_disk_bytes = (rb, wb)
        self._prev_disk_ts = now
        if prev is None or (now - prev_ts) <= 0.05:
            return 0.0, 0.0
        dt = now - prev_ts
        r_mbs = round(max(0, rb - prev[0]) / (1024 * 1024 * dt), 2)
        w_mbs = round(max(0, wb - prev[1]) / (1024 * 1024 * dt), 2)
        return r_mbs, w_mbs

    def _read_gpu_pct(self):
        for p_str in GPU_LOAD_SYSFS_PATHS:
            p = Path(p_str)
            try:
                if p.exists():
                    val = int(p.read_text().strip())
                    return round(max(0.0, min(100.0, val / 10.0)), 1)
            except Exception:
                pass
        with self._tegra_lock:
            return self._tegra_gpu_pct

    def _start_tegrastats_if_needed(self):
        # Only launch tegrastats if sysfs GPU load isn't readable and tegrastats binary exists
        for p_str in GPU_LOAD_SYSFS_PATHS:
            if Path(p_str).exists():
                return
        tbin = shutil.which("tegrastats")
        if not tbin:
            return
        try:
            ms = max(500, int(self.interval_sec * 1000))
            self._tegra_proc = subprocess.Popen(
                [tbin, "--interval", str(ms)],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                bufsize=1,
            )

            def reader(proc):
                try:
                    for line in iter(proc.stdout.readline, ""):
                        if not line or self.stop_event.is_set():
                            break
                        m = re.search(r"GR3D_FREQ\s+(\d+)%", line)
                        if m:
                            with self._tegra_lock:
                                self._tegra_gpu_pct = float(m.group(1))
                except Exception:
                    pass

            threading.Thread(target=reader, args=(self._tegra_proc,), daemon=True).start()
        except Exception:
            self._tegra_proc = None

    def _stop_tegrastats(self):
        if self._tegra_proc is not None:
            try:
                self._tegra_proc.terminate()
                self._tegra_proc.wait(timeout=2)
            except Exception:
                try:
                    self._tegra_proc.kill()
                except Exception:
                    pass
            self._tegra_proc = None
        with self._tegra_lock:
            self._tegra_gpu_pct = None

    def _sample_processes(self):
        key_procs = []
        other_top = []
        try:
            res = subprocess.run(
                ["ps", "-eo", "pid=,pcpu=,pmem=,psr=,comm=,args=", "--sort=-pcpu"],
                capture_output=True, text=True, timeout=2
            )
            if res.returncode != 0:
                return []
            for line in res.stdout.splitlines():
                parts = line.strip().split(None, 5)
                if len(parts) < 5:
                    continue
                pid_s, pcpu_s, pmem_s, psr_s, comm = parts[:5]
                args = parts[5] if len(parts) > 5 else comm
                low = (comm + " " + args).lower()
                if "server.py" in low or "ps -eo" in low or "_perf_ros_capture" in low or "tegrastats" in low:
                    continue
                try:
                    pcpu = float(pcpu_s)
                    pmem = float(pmem_s)
                    psr = int(psr_s)
                    pid = int(pid_s)
                except ValueError:
                    continue

                matched_kw = None
                for kw in KEY_PROCESS_KEYWORDS:
                    if kw in low:
                        matched_kw = kw
                        break
                label = comm
                if "ros2 bag record" in low:
                    label = "ros2_bag_record"
                elif "nav_system_mqtt_bridge" in low:
                    label = "mqtt_bridge"
                elif "lidar_transfer" in low:
                    label = "lidar_transfer_node"
                elif "pointlio" in low:
                    label = "pointlio_mapping"

                entry = {
                    "pid": pid,
                    "label": label,
                    "cpu_pct": round(pcpu, 1),
                    "mem_pct": round(pmem, 1),
                    "psr": psr,
                    "is_key": matched_kw is not None,
                }
                if matched_kw:
                    key_procs.append(entry)
                elif pcpu >= 1.0 and len(other_top) < 5:
                    other_top.append(entry)
        except Exception:
            pass

        combined = key_procs + other_top
        combined.sort(key=lambda x: x["cpu_pct"], reverse=True)
        return combined[:12]

    # ------------------------------------------------------------------
    # Incremental log & ROS capture helpers
    # ------------------------------------------------------------------
    def _is_container_running(self):
        try:
            res = subprocess.run(
                ["docker", "ps", "--format", "{{.Names}}"],
                capture_output=True, text=True, timeout=3
            )
            return self.docker_container in res.stdout.splitlines()
        except Exception:
            return False

    def _snapshot_log_offsets(self):
        self._host_log_offsets = {}
        if self.host_log_dir.exists() and self.host_log_dir.is_dir():
            for p in self.host_log_dir.iterdir():
                if p.is_file() and (p.suffix in (".log", ".stdout", ".stderr") or ".log" in p.name):
                    try:
                        self._host_log_offsets[str(p)] = p.stat().st_size
                    except OSError:
                        pass

        self._container_log_offsets = {}
        if self._is_container_running():
            try:
                res = subprocess.run(
                    [
                        "docker", "exec", self.docker_container, "bash", "-c",
                        'stat -c "%n|%s" /tmp/*.log 2>/dev/null || true'
                    ],
                    capture_output=True, text=True, timeout=4
                )
                for line in res.stdout.splitlines():
                    if "|" in line:
                        path_s, size_s = line.rsplit("|", 1)
                        try:
                            self._container_log_offsets[path_s.strip()] = int(size_s.strip())
                        except ValueError:
                            pass
            except Exception as e:
                self._log(f"Snapshot container log offsets warning: {e}")

    def _start_ros_capture(self):
        if not self.capture_ros or not self.ros_logger_script.exists() or not self._is_container_running():
            return
        self._container_ros_dir = f"/tmp/perf_ros_{self.session_name}"
        try:
            subprocess.run(
                ["docker", "cp", str(self.ros_logger_script), f"{self.docker_container}:/tmp/_perf_ros_capture.py"],
                capture_output=True, timeout=5
            )
            cmd = [
                "docker", "exec", "-i", self.docker_container, "bash", "-c",
                f"{self.ros_setup_cmd} && exec python3 -u /tmp/_perf_ros_capture.py {self._container_ros_dir}"
            ]
            self._ros_proc = subprocess.Popen(
                cmd,
                start_new_session=True,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            self._log(f"Started ROS state/rosout capture into {self._container_ros_dir}")
        except Exception as e:
            self._log(f"Failed starting ROS state capture: {e}")
            self._ros_proc = None

    def _stop_and_collect_ros_capture(self, out_dir: Path):
        if not self._container_ros_dir:
            return
        ros_out = out_dir / "logs" / "ros_capture"
        ros_out.mkdir(parents=True, exist_ok=True)
        if self._is_container_running():
            try:
                subprocess.run(
                    ["docker", "exec", self.docker_container, "pkill", "-2", "-f", "/tmp/_perf_ros_capture.py"],
                    capture_output=True, timeout=4
                )
            except Exception:
                pass
            if self._ros_proc is not None:
                try:
                    self._ros_proc.wait(timeout=3)
                except Exception:
                    try:
                        os.killpg(self._ros_proc.pid, signal.SIGTERM)
                    except Exception:
                        pass
            try:
                subprocess.run(
                    ["docker", "cp", f"{self.docker_container}:{self._container_ros_dir}/.", str(ros_out)],
                    capture_output=True, timeout=8
                )
                subprocess.run(
                    ["docker", "exec", self.docker_container, "rm", "-rf", self._container_ros_dir],
                    capture_output=True, timeout=4
                )
            except Exception as e:
                self._log(f"Collect ROS capture warning: {e}")
        self._ros_proc = None
        self._container_ros_dir = None

    def _collect_incremental_logs(self, out_dir: Path):
        logs_root = out_dir / "logs"
        host_out = logs_root / "host"
        cont_out = logs_root / "container"
        cfg_out = logs_root / "configs"
        host_out.mkdir(parents=True, exist_ok=True)
        cont_out.mkdir(parents=True, exist_ok=True)
        cfg_out.mkdir(parents=True, exist_ok=True)

        collected_files = []

        # 1. Host incremental logs (robot_launch_log)
        if self.host_log_dir.exists() and self.host_log_dir.is_dir():
            for p in self.host_log_dir.iterdir():
                if not p.is_file() or not (p.suffix in (".log", ".stdout", ".stderr") or ".log" in p.name):
                    continue
                try:
                    cur_size = p.stat().st_size
                    start_off = self._host_log_offsets.get(str(p), 0)
                    if cur_size < start_off:
                        start_off = 0  # Log rotated
                    delta = cur_size - start_off
                    if delta <= 0:
                        continue
                    read_off = start_off
                    if delta > MAX_INCREMENTAL_BYTES_PER_FILE:
                        read_off = cur_size - MAX_INCREMENTAL_BYTES_PER_FILE
                    with open(p, "rb") as rf:
                        rf.seek(read_off)
                        chunk = rf.read()
                    dst = host_out / p.name
                    dst.write_bytes(chunk)
                    collected_files.append(("host/" + p.name, len(chunk)))
                except Exception:
                    pass

        if not self._is_container_running():
            return collected_files

        # 2. Container /tmp/*.log incremental slices streamed via tar over stdout
        offsets_json = json.dumps(self._container_log_offsets)
        py_extract = (
            "import glob, io, json, os, sys, tarfile\n"
            "offsets = json.loads(sys.argv[1])\n"
            f"cap = {MAX_INCREMENTAL_BYTES_PER_FILE}\n"
            "buf = io.BytesIO()\n"
            "with tarfile.open(fileobj=buf, mode='w') as tf:\n"
            "    for p in sorted(glob.glob('/tmp/*.log')):\n"
            "        try:\n"
            "            sz = os.path.getsize(p)\n"
            "            off = offsets.get(p, 0)\n"
            "            if sz < off: off = 0\n"
            "            delta = sz - off\n"
            "            if delta <= 0: continue\n"
            "            roff = off if delta <= cap else (sz - cap)\n"
            "            with open(p, 'rb') as f:\n"
            "                f.seek(roff)\n"
            "                data = f.read()\n"
            "            ti = tarfile.TarInfo(name=os.path.basename(p))\n"
            "            ti.size = len(data)\n"
            "            tf.addfile(ti, io.BytesIO(data))\n"
            "        except Exception:\n"
            "            pass\n"
            "sys.stdout.buffer.write(buf.getvalue())\n"
        )
        try:
            res = subprocess.run(
                ["docker", "exec", self.docker_container, "python3", "-c", py_extract, offsets_json],
                capture_output=True, timeout=15
            )
            if res.returncode == 0 and res.stdout:
                with tarfile.open(fileobj=io.BytesIO(res.stdout), mode="r:") as tf:
                    for member in tf.getmembers():
                        if member.isfile() and "/" not in member.name and ".." not in member.name:
                            fobj = tf.extractfile(member)
                            if fobj:
                                data = fobj.read()
                                (cont_out / member.name).write_bytes(data)
                                collected_files.append(("container/" + member.name, len(data)))
        except Exception as e:
            self._log(f"Collect container incremental logs warning: {e}")

        # 3. Docker container stdout/stderr since session start
        try:
            dres = subprocess.run(
                ["docker", "logs", "--since", self.start_iso_utc, self.docker_container],
                capture_output=True, timeout=10
            )
            dbytes = (dres.stdout or b"") + (dres.stderr or b"")
            if dbytes:
                if len(dbytes) > MAX_INCREMENTAL_BYTES_PER_FILE:
                    dbytes = dbytes[-MAX_INCREMENTAL_BYTES_PER_FILE:]
                (logs_root / "docker_container.log").write_bytes(dbytes)
                collected_files.append(("docker_container.log", len(dbytes)))
        except Exception:
            pass

        # 4. Active YAML config snapshots
        for cfg_path in CONTAINER_CONFIG_CANDIDATES:
            fname = os.path.basename(cfg_path)
            try:
                cres = subprocess.run(
                    ["docker", "cp", f"{self.docker_container}:{cfg_path}", str(cfg_out / fname)],
                    capture_output=True, timeout=4
                )
                if cres.returncode == 0 and (cfg_out / fname).exists():
                    collected_files.append(("configs/" + fname, (cfg_out / fname).stat().st_size))
            except Exception:
                pass

        return collected_files

    # ------------------------------------------------------------------
    # Sampling Loop & Lifecycle
    # ------------------------------------------------------------------
    def _sampling_loop(self, csv_path: Path):
        # Prime baseline deltas
        self._compute_cpu_usages()
        self._compute_disk_io()
        time.sleep(min(0.4, self.interval_sec))

        header_written = False
        while not self.stop_event.is_set():
            t_tick = time.time()
            try:
                cpu_total, cores_pct, n_cores = self._compute_cpu_usages()
                cores_mhz = self._read_cpu_freqs(n_cores)
                mem = self._read_meminfo()
                thermals = self._read_thermals()
                disk_r, disk_w = self._compute_disk_io()
                gpu_pct = self._read_gpu_pct()
                load_1m = round(os.getloadavg()[0], 2) if hasattr(os, "getloadavg") else 0.0
                try:
                    disk_free_gb = round(shutil.disk_usage(self.sessions_dir).free / (1024 ** 3), 1)
                except Exception:
                    disk_free_gb = 0.0
                top_procs = self._sample_processes()

                elapsed_s = round(t_tick - self.start_epoch, 1)
                ts_str = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t_tick))

                ros_lines = 0
                if self._container_ros_dir and self._is_container_running():
                    # Cheap count from live file only if needed? Avoid extra docker exec every second;
                    # count from ros_capture only on stop, or keep 0 during live loop to stay near-zero overhead.
                    pass

                sample = {
                    "timestamp": ts_str,
                    "elapsed_s": elapsed_s,
                    "cpu_total_pct": cpu_total,
                    "cpu_cores_pct": cores_pct,
                    "cpu_cores_mhz": cores_mhz,
                    "load_1m": load_1m,
                    "mem_total_gb": mem["mem_total_gb"],
                    "mem_used_gb": mem["mem_used_gb"],
                    "mem_pct": mem["mem_pct"],
                    "swap_used_mb": mem["swap_used_mb"],
                    "gpu_pct": gpu_pct,
                    "temp_cpu_c": thermals["temp_cpu_c"],
                    "temp_gpu_c": thermals["temp_gpu_c"],
                    "temp_soc_c": thermals["temp_soc_c"],
                    "temp_tj_c": thermals["temp_tj_c"],
                    "disk_read_mbs": disk_r,
                    "disk_write_mbs": disk_w,
                    "disk_free_gb": disk_free_gb,
                    "top_procs": top_procs,
                    "ros_capture_active": self._ros_proc is not None and self._ros_proc.poll() is None,
                }

                # Write CSV row
                if not header_written:
                    cols = ["timestamp", "elapsed_s", "cpu_total_pct"]
                    cols += [f"cpu{i}_pct" for i in range(n_cores)]
                    cols += [f"cpu{i}_mhz" for i in range(n_cores)]
                    cols += [
                        "load_1m", "mem_used_gb", "mem_total_gb", "mem_pct", "swap_used_mb",
                        "gpu_pct", "temp_cpu_c", "temp_gpu_c", "temp_soc_c", "temp_tj_c",
                        "disk_read_mbs", "disk_write_mbs", "disk_free_gb", "top_procs",
                    ]
                    with open(csv_path, "w", encoding="utf-8", newline="") as f:
                        csv.writer(f).writerow(cols)
                    header_written = True

                proc_brief = "; ".join(
                    f"{p['label']}:{p['cpu_pct']}%@c{p['psr']}" for p in top_procs[:6]
                )
                row = [ts_str, elapsed_s, cpu_total]
                row += cores_pct
                row += cores_mhz
                row += [
                    load_1m, mem["mem_used_gb"], mem["mem_total_gb"], mem["mem_pct"], mem["swap_used_mb"],
                    gpu_pct if gpu_pct is not None else "",
                    thermals["temp_cpu_c"] if thermals["temp_cpu_c"] is not None else "",
                    thermals["temp_gpu_c"] if thermals["temp_gpu_c"] is not None else "",
                    thermals["temp_soc_c"] if thermals["temp_soc_c"] is not None else "",
                    thermals["temp_tj_c"] if thermals["temp_tj_c"] is not None else "",
                    disk_r, disk_w, disk_free_gb, proc_brief,
                ]
                with open(csv_path, "a", encoding="utf-8", newline="") as f:
                    csv.writer(f).writerow(row)

                with self.lock:
                    self.latest_sample = sample
                    self.samples_history.append({
                        "cpu_total_pct": cpu_total,
                        "cpu_cores_pct": cores_pct,
                        "cpu_cores_mhz": cores_mhz,
                        "mem_used_gb": mem["mem_used_gb"],
                        "mem_pct": mem["mem_pct"],
                        "gpu_pct": gpu_pct,
                        "temp_cpu_c": thermals["temp_cpu_c"],
                        "temp_tj_c": thermals["temp_tj_c"],
                        "disk_read_mbs": disk_r,
                        "disk_write_mbs": disk_w,
                    })
                    for p in top_procs:
                        lbl = p["label"]
                        st = self.proc_stats_agg.setdefault(lbl, {
                            "samples": 0, "cpu_sum": 0.0, "cpu_max": 0.0,
                            "mem_max": 0.0, "psrs": set()
                        })
                        st["samples"] += 1
                        st["cpu_sum"] += p["cpu_pct"]
                        st["cpu_max"] = max(st["cpu_max"], p["cpu_pct"])
                        st["mem_max"] = max(st["mem_max"], p["mem_pct"])
                        st["psrs"].add(p["psr"])
            except Exception as e:
                self._log(f"Sample error: {e}")

            spent = time.time() - t_tick
            wait_s = max(0.05, self.interval_sec - spent)
            if self.stop_event.wait(wait_s):
                break

    def start(self, session_name: str = "", interval_sec: float = 1.0, capture_ros: bool = True, linked_bag: str = ""):
        with self.lock:
            if self.running:
                return False, "性能与日志监控已在运行中", {"session": self.session_name}

            try:
                iv = float(interval_sec)
            except Exception:
                iv = 1.0
            iv = max(0.5, min(5.0, iv))

            ts = time.strftime("%Y%m%d_%H%M%S")
            clean = "".join(c for c in (session_name or "").strip() if c.isalnum() or c in ("_", "-"))
            if not clean:
                clean = f"perf_{ts}"
                if linked_bag:
                    clean = f"perf_{linked_bag}"
            cand = self.sessions_dir / clean
            if cand.exists():
                clean = f"{clean}_{int(time.time())}"
                cand = self.sessions_dir / clean

            cand.mkdir(parents=True, exist_ok=True)
            self.session_name = clean
            self.session_dir = cand
            self.interval_sec = iv
            self.capture_ros = bool(capture_ros)
            self.linked_bag = (linked_bag or "").strip()
            self.start_epoch = time.time()
            self.start_str = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(self.start_epoch))
            self.start_iso_utc = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(self.start_epoch))

            self.latest_sample = None
            self.samples_history = []
            self.proc_stats_agg = {}
            self._prev_proc_stat = None
            self._prev_disk_bytes = None
            self.stop_event.clear()

            self._snapshot_log_offsets()
            self._start_tegrastats_if_needed()
            self._start_ros_capture()

            self.running = True
            csv_path = cand / "metrics.csv"
            self.sampler_thread = threading.Thread(target=self._sampling_loop, args=(csv_path,), daemon=True)
            self.sampler_thread.start()

            self._log(f"Started session '{clean}' (interval={iv}s, capture_ros={self.capture_ros}, linked_bag={self.linked_bag or '-'})")
            return True, "性能与日志记录已启动", {
                "session": clean,
                "interval_sec": iv,
                "capture_ros": self.capture_ros,
            }

    def stop(self):
        with self.lock:
            if not self.running:
                return False, "当前未在记录性能与日志", None
            self.running = False
            self.stop_event.set()
            th = self.sampler_thread
            sdir = self.session_dir
            sname = self.session_name
            linked_bag = self.linked_bag
            iv = self.interval_sec
            start_str = self.start_str
            start_epoch = self.start_epoch
            history = list(self.samples_history)
            proc_agg = {
                k: {
                    "samples": v["samples"],
                    "cpu_sum": v["cpu_sum"],
                    "cpu_max": v["cpu_max"],
                    "mem_max": v["mem_max"],
                    "psrs": sorted(v["psrs"]),
                }
                for k, v in self.proc_stats_agg.items()
            }

        if th is not None:
            th.join(timeout=4.0)

        self._stop_tegrastats()
        self._stop_and_collect_ros_capture(sdir)
        collected_files = self._collect_incremental_logs(sdir)

        end_epoch = time.time()
        end_str = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(end_epoch))
        duration_s = round(end_epoch - start_epoch, 1)

        summary_md, meta_stats = self._generate_summary(
            sdir=sdir,
            sname=sname,
            start_str=start_str,
            end_str=end_str,
            duration_s=duration_s,
            interval_sec=iv,
            linked_bag=linked_bag,
            history=history,
            proc_agg=proc_agg,
            collected_files=collected_files,
        )
        (sdir / "summary.md").write_text(summary_md, encoding="utf-8")

        total_bytes = sum(f.stat().st_size for f in sdir.rglob("*") if f.is_file())
        meta = {
            "session": sname,
            "start_time": start_str,
            "end_time": end_str,
            "duration_s": duration_s,
            "interval_sec": iv,
            "samples": len(history),
            "linked_bag": linked_bag,
            "size_bytes": total_bytes,
            "size_str": _format_size(total_bytes),
            **meta_stats,
        }
        (sdir / "session_meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")

        self._log(f"Stopped session '{sname}' ({len(history)} samples, {duration_s}s, {_format_size(total_bytes)})")
        return True, "性能与日志归档完成", {
            "session": sname,
            "report": summary_md,
            "meta": meta,
        }

    # ------------------------------------------------------------------
    # Report Generation & Session Management
    # ------------------------------------------------------------------
    def _scan_log_highlights(self, sdir: Path):
        highlights = []
        keywords = ("error", "fail", "exception", "fatal", "reset", "drop", "timeout", "empty", "warn")
        logs_dir = sdir / "logs"
        if not logs_dir.exists():
            return highlights, {}

        counts = {}
        for p in sorted(logs_dir.rglob("*")):
            if not p.is_file() or p.parent.name == "configs":
                continue
            rel = str(p.relative_to(logs_dir))
            if p.suffix == ".jsonl":
                # Summarize ROS state events
                try:
                    lines = [ln.strip() for ln in p.read_text(encoding="utf-8", errors="ignore").splitlines() if ln.strip()]
                    counts[rel] = len(lines)
                    for ln in lines[:12]:
                        highlights.append(f"[{rel}] {ln[:180]}")
                except Exception:
                    pass
                continue
            try:
                text = p.read_text(encoding="utf-8", errors="ignore")
                err_lines = []
                for ln in text.splitlines():
                    low = ln.lower()
                    if any(k in low for k in keywords):
                        err_lines.append(ln.strip()[:200])
                if err_lines:
                    counts[rel] = len(err_lines)
                    for sample_ln in err_lines[:5]:
                        highlights.append(f"[{rel}] {sample_ln}")
            except Exception:
                pass
        return highlights[:30], counts

    def _generate_summary(
        self, sdir, sname, start_str, end_str, duration_s,
        interval_sec, linked_bag, history, proc_agg, collected_files
    ):
        lines = [
            f"# 建图 / 导航性能与日志诊断报告 (`{sname}`)",
            "",
            f"- **记录时间**：`{start_str}` ~ `{end_str}`（耗时 **{duration_s}s**，采样间隔 `{interval_sec}s`，共 **{len(history)}** 条样本）",
        ]
        if linked_bag:
            lines.append(f"- **关联录包**：`{linked_bag}`")

        cpu_peak = 0.0
        max_core_peak = 0.0
        max_temp = None

        if history:
            cpu_vals = [h["cpu_total_pct"] for h in history]
            cpu_avg = round(sum(cpu_vals) / len(cpu_vals), 1)
            cpu_peak = round(max(cpu_vals), 1)
            mem_vals = [h["mem_used_gb"] for h in history]
            mem_pct_vals = [h["mem_pct"] for h in history]
            disk_w_peak = round(max(h["disk_write_mbs"] for h in history), 2)
            disk_r_peak = round(max(h["disk_read_mbs"] for h in history), 2)
            gpu_vals = [h["gpu_pct"] for h in history if h["gpu_pct"] is not None]
            gpu_str = f"均值 {round(sum(gpu_vals)/len(gpu_vals), 1)}% / 峰值 {round(max(gpu_vals), 1)}%" if gpu_vals else "无数据"
            cpu_temps = [h["temp_cpu_c"] for h in history if h["temp_cpu_c"] is not None]
            tj_temps = [h["temp_tj_c"] for h in history if h["temp_tj_c"] is not None]
            all_temps = cpu_temps + tj_temps
            max_temp = round(max(all_temps), 1) if all_temps else None
            temp_str = (
                f"CPU最高 {max(cpu_temps)}°C" if cpu_temps else "--"
            ) + (f" / TJ最高 {max(tj_temps)}°C" if tj_temps else "")

            lines += [
                "",
                "## 1. 整机资源概览",
                f"- **整机 CPU**：均值 **{cpu_avg}%** / 峰值 **{cpu_peak}%**",
                f"- **内存占用**：均值 **{round(sum(mem_vals)/len(mem_vals), 2)} GB** / 峰值 **{max(mem_vals)} GB ({max(mem_pct_vals)}%)**",
                f"- **GPU 负载**：{gpu_str}",
                f"- **温度状态**：{temp_str}",
                f"- **磁盘吞吐峰值**：写入 **{disk_w_peak} MB/s** / 读取 **{disk_r_peak} MB/s**",
                "",
                "## 2. 处理器各核详细统计（Core 0 ~ N）",
                "| 核心 | 平均使用率 | 峰值使用率 | 平均主频 | 最高主频 | 瓶颈评估 |",
                "| --- | ---: | ---: | ---: | ---: | --- |",
            ]

            n_cores = len(history[0]["cpu_cores_pct"]) if history[0].get("cpu_cores_pct") else 0
            overloaded_cores = []
            for idx in range(n_cores):
                c_vals = [h["cpu_cores_pct"][idx] for h in history if idx < len(h["cpu_cores_pct"])]
                f_vals = [h["cpu_cores_mhz"][idx] for h in history if idx < len(h["cpu_cores_mhz"])]
                c_avg = round(sum(c_vals) / len(c_vals), 1) if c_vals else 0.0
                c_max = round(max(c_vals), 1) if c_vals else 0.0
                max_core_peak = max(max_core_peak, c_max)
                f_avg = int(round(sum(f_vals) / len(f_vals))) if f_vals else 0
                f_max = max(f_vals) if f_vals else 0
                if c_max >= 90.0 or c_avg >= 75.0:
                    flag = "⚠️ 高负载/可能单核瓶颈"
                    overloaded_cores.append(f"cpu{idx}(峰值{c_max}%)")
                elif c_max >= 70.0:
                    flag = "🟡 中高负载"
                else:
                    flag = "🟢 正常"
                lines.append(f"| `cpu{idx}` | {c_avg}% | {c_max}% | {f_avg} MHz | {f_max} MHz | {flag} |")

            if overloaded_cores:
                lines.append(f"\n> **⚠️ 单核热点告警**：检测到 {', '.join(overloaded_cores)} 接近满载，若同时出现点云丢帧请检查绑定到该核的高耗时节点。")
        else:
            lines.append("\n_未采集到性能样本（录制时间过短）。_")

        if proc_agg:
            lines += [
                "",
                "## 3. 关键/高占用进程资源统计",
                "| 进程 | 平均 CPU% | 峰值 CPU% | 峰值内存% | 观测核心 (PSR) |",
                "| --- | ---: | ---: | ---: | --- |",
            ]
            sorted_procs = sorted(
                proc_agg.items(),
                key=lambda kv: kv[1]["cpu_max"],
                reverse=True
            )
            for lbl, st in sorted_procs[:12]:
                p_avg = round(st["cpu_sum"] / max(1, st["samples"]), 1)
                psrs = ",".join(f"c{c}" for c in st["psrs"])
                lines.append(f"| `{lbl}` | {p_avg}% | {round(st['cpu_max'], 1)}% | {round(st['mem_max'], 1)}% | {psrs} |")

        lines += ["", "## 4. 增量日志与 ROS 状态归档"]
        if collected_files:
            lines.append("已归档以下增量日志与配置快照：")
            for fname, sz in collected_files:
                lines.append(f"- `{fname}` ({_format_size(sz)})")
        else:
            lines.append("- 本次时间窗口内未检测到日志文件有新增写入。")

        ros_cap_dir = sdir / "logs" / "ros_capture"
        if ros_cap_dir.exists():
            for rf in sorted(ros_cap_dir.iterdir()):
                if rf.is_file():
                    lines.append(f"- `ros_capture/{rf.name}` ({_format_size(rf.stat().st_size)})")

        highlights, err_counts = self._scan_log_highlights(sdir)
        if err_counts:
            lines += ["", "### 日志异常/状态摘要"]
            for rel, cnt in err_counts.items():
                lines.append(f"- `{rel}`：匹配关键字/状态事件 **{cnt}** 条")
        if highlights:
            lines += ["", "```text", *highlights, "```"]

        return "\n".join(lines) + "\n", {
            "cpu_peak_pct": cpu_peak,
            "max_core_pct": max_core_peak,
            "max_temp_c": max_temp,
        }

    def list_sessions(self):
        items = []
        if not self.sessions_dir.exists():
            return items
        for d in self.sessions_dir.iterdir():
            if not d.is_dir() or d.name.startswith("."):
                continue
            meta_file = d / "session_meta.json"
            meta = {}
            if meta_file.exists():
                try:
                    meta = json.loads(meta_file.read_text(encoding="utf-8"))
                except Exception:
                    pass
            mtime = d.stat().st_mtime
            total_sz = meta.get("size_bytes")
            if total_sz is None:
                total_sz = sum(f.stat().st_size for f in d.rglob("*") if f.is_file())
            items.append({
                "name": d.name,
                "mtime": mtime,
                "mtime_str": meta.get("start_time") or time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(mtime)),
                "duration_s": meta.get("duration_s"),
                "samples": meta.get("samples"),
                "linked_bag": meta.get("linked_bag", ""),
                "size_str": meta.get("size_str") or _format_size(total_sz),
                "cpu_peak_pct": meta.get("cpu_peak_pct"),
                "max_core_pct": meta.get("max_core_pct"),
                "max_temp_c": meta.get("max_temp_c"),
                "has_summary": (d / "summary.md").exists(),
                "has_csv": (d / "metrics.csv").exists(),
            })
        items.sort(key=lambda x: x["mtime"], reverse=True)
        return items

    def get_status(self):
        with self.lock:
            running = self.running
            sname = self.session_name
            iv = self.interval_sec
            elapsed = round(time.time() - self.start_epoch, 1) if running else 0.0
            latest = self.latest_sample
            linked = self.linked_bag

        sessions = self.list_sessions()
        reports = [s["name"] for s in sessions if s["has_summary"]][:30]
        maps = []
        if self.pcds_base.exists():
            try:
                for d in sorted(self.pcds_base.iterdir(), key=lambda x: x.stat().st_mtime, reverse=True):
                    if d.is_dir() and d.name not in ("recordings",) and not d.name.startswith("."):
                        maps.append(d.name)
            except Exception:
                pass

        return {
            "available": True,
            "running": running,
            "session_name": sname,
            "interval_sec": iv,
            "elapsed_s": elapsed,
            "linked_bag": linked,
            "sessions_dir": str(self.sessions_dir),
            "latest": latest,
            "sessions": sessions[:30],
            "reports": reports,
            "maps": maps,
        }

    def read_report(self, session_name: str = ""):
        if session_name and ".." not in session_name and "/" not in session_name and "\\" not in session_name:
            cand = self.sessions_dir / session_name / "summary.md"
            if cand.exists():
                return session_name, cand.read_text(encoding="utf-8", errors="ignore")
        cands = [
            d / "summary.md"
            for d in self.sessions_dir.iterdir()
            if d.is_dir() and (d / "summary.md").exists()
        ]
        if cands:
            cands.sort(key=lambda p: p.stat().st_mtime, reverse=True)
            return cands[0].parent.name, cands[0].read_text(encoding="utf-8", errors="ignore")
        return None, ""

    def delete_session(self, name: str):
        if not name or ".." in name or "/" in name or "\\" in name:
            return False, "非法会话名称"
        target = self.sessions_dir / name
        if not target.exists() or not target.is_dir():
            return False, "记录目录不存在"
        with self.lock:
            if self.running and self.session_name == name:
                return False, "无法删除正在记录中的会话"
        try:
            shutil.rmtree(target)
            return True, "删除成功"
        except Exception as e:
            return False, f"删除失败: {e}"

    def build_zip(self, name: str):
        if not name or ".." in name or "/" in name or "\\" in name:
            return None, None
        target = self.sessions_dir / name
        if not target.exists() or not target.is_dir():
            return None, None
        import zipfile
        temp_dir = tempfile.mkdtemp()
        zip_path = os.path.join(temp_dir, f"{name}.zip")
        with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as zf:
            for root, _, files in os.walk(target):
                for file in files:
                    fpath = os.path.join(root, file)
                    arcname = os.path.relpath(fpath, target)
                    zf.write(fpath, arcname)
        return temp_dir, zip_path
