# Unitree B2 ROS 2 网页录包与导航诊断系统 (`remote_bag_web`)

零外部 Python 依赖（仅使用 Python 3 标准库），面向机载 ARM / Unitree B2（Docker 内 ROS 2 Humble）的网页端录包、防丢帧与自动质量体检工具。

## 文件说明

- `server.py`：Web 后端服务（默认端口 `8080`），控制 Docker 容器内 `ros2 bag record` 启停、FastDDS 环境变量注入、自动分片/高吞吐缓存配置、雷达丢帧与初始倾角体检、诊断日志归档与 ZIP 下载，以及 RK3588 建图性能监控接口。
- `index.html`：移动端与桌面端自适应看板前端，包含实时 2D 导航避障雷达（基于 MQTT）、防丢帧引导（5 秒水平静止倒计时、并发建图预警、高带宽话题提醒）、一键精简录制、现场打标（`scene_log.csv`）和质量体检弹窗。
- `static/mqtt.min.js`：离线内置 MQTT.js 客户端库。
- `start.sh` / `stop.sh`：后台启停脚本。

## 快速启动

```bash
cd ~/bag_recorder_web
./start.sh        # 启动服务（默认 8080 端口）
./stop.sh         # 停止服务
```

启动后浏览器访问 `http://<机器狗IP>:8080` 即可使用。
