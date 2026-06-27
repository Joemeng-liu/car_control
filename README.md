# car_control
# Redis ↔ ROS 桥（RedisBridge）使用说明

本文档介绍如何在本地运行 `redis_bridge.py`，使无人车通过 Redis 通道与上层 Agent 交互。

目录
- 先决条件
- 安装依赖
- 启动顺序
- 示例命令（通过 Redis 发布）
- target_searching 流程示例
- 常见问题与调试

先决条件
- 已安装并配置 ROS（本项目使用 `rospy` + `/my_car/odom`、`/my_car/cmd_vel` 话题）。
- 本机运行 Redis（默认 `localhost:6379`）。

安装依赖
1. 进入本模块文件夹：

```bash
cd /root/project/con/src/run_car
```

2. 安装 Python 依赖（建议在虚拟环境中运行）：

```bash
pip install -r requirements.txt
```

运行说明（推荐顺序）
1. 启动 ROS core（若尚未启动）：

```bash
roscore &
```

2. 加载小车模型
可以先编译，再启动launch文件
也可以直接 python3 script/add_car.py

3. 启动 RedisBridge（独立进程）,与后端机交互，同时控制车运动：

script/redis_bridge.py

```bash
# 可通过环境变量覆盖 Redis 地址
REDIS_HOST=localhost REDIS_PORT=6379 python3 con/src/run_car/redis_bridge.py
```

查看日志：`roslaunch` / `rosrun` 与 `redis_bridge.py` 会在控制台打印日志。



