# Agibot D1 Max ROS 2 网页录包与导航诊断系统 (`remote_bag_web`)

零外部 Python 依赖（仅使用 Python 3 标准库），面向机载 Orin NX / Agibot D1 Max（Docker 内 ROS 2 Humble + `rmw_zenoh_cpp`）的网页端录包、防丢帧与自动质量体检工具。

## 文件说明

- `server.py`：Web 后端服务（默认端口 `8080`），控制容器 `ros2_humble_navigation_release_ws` 内 `ros2 bag record` 启停（保留容器 Zenoh `ROS_DOMAIN_ID=24` 环境）、自动分片/高吞吐缓存配置、雷达（`/lidar_transfer` 等）丢帧与 IMU（`/imu_driver/imu_central` 等）初始倾角体检、诊断日志归档与 ZIP 下载。
- `perf_monitor.py`：建图/导航性能与增量日志监控模块，支持逐核（`cpu0~cpu7`）使用率与主频、内存/GPU/温度、磁盘 I/O、关键进程资源及所在核（PSR）采集，并在结束时自动截取容器 `/tmp/*.log`、宿主机 `~/robot_launch_log/`、`docker logs`、YAML 配置及 ROS 2 状态抓包，生成 `metrics.csv` 与 `summary.md`。
- `ros_state_logger.py`：容器内轻量 ROS 2 订阅脚本，抓取会话期间的 `/rosout`、`/planner/navigation_state`、`/pgo/state`、`/pub_slam_state`、`/localization_state`。
- `index.html`：移动端与桌面端自适应看板前端，包含实时 8 核性能监控与日志归档面板、实时 2D 导航避障雷达（基于 MQTT `ws://<IP>:9001`）、防丢帧引导（5 秒水平静止倒计时、并发建图预警、高带宽话题提醒）、一键精简录制、现场打标（`scene_log.csv`）和质量体检弹窗。
- `static/mqtt.min.js`：离线内置 MQTT.js 客户端库。
- `start.sh` / `stop.sh`：后台启停脚本。
- `uninstall.sh`：一键卸载脚本（停止并移除 `remote-bag-web.service` 及当前安装目录）。

## 快速启动

```bash
cd /home/robot/remote_bag_web
sudo ./start.sh        # 启动服务（默认 8080 端口）
sudo ./stop.sh         # 停止服务
```

或使用 systemd 服务：

```bash
sudo systemctl status remote-bag-web
sudo systemctl restart remote-bag-web
```

启动后浏览器访问 `http://192.168.168.100:8080` 即可使用。

## 环境变量（可选）

- `BAG_DOCKER_CONTAINER`：目标 Docker 容器名（默认 `ros2_humble_navigation_release_ws`）
- `BAG_HOST_WS`：宿主机导航工作空间路径（默认 `/root/WorkSpace/3D_Navigation/jezetek_navigation_release_ws`）
- `BAG_RECORDINGS_DIR`：宿主机录包存放目录（默认 `${BAG_HOST_WS}/pcds/recordings`）
- `BAG_FORCE_FASTDDS=1`：如切换回 FastDDS 环境可设为 `1`
