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
1. 启动 Redis：

```bash
redis-server --daemonize yes
```

2. 启动 ROS core（若尚未启动）：

```bash
roscore &
```

3. 启动或运行车辆控制节点（示例）：

```bash
# 在现有 ROS 包或运行环境中启动 car_move_contorl.py
rosrun your_package car_move_contorl.py
```

4. 启动 RedisBridge（独立进程）：

```bash
# 可通过环境变量覆盖 Redis 地址
REDIS_HOST=localhost REDIS_PORT=6379 python3 con/src/run_car/redis_bridge.py
```

查看日志：`roslaunch` / `rosrun` 与 `redis_bridge.py` 会在控制台打印日志。

Redis 通道与格式
- 发布命令通道：`car:commands`（Agent -> Car）
- 状态通道：`car:status`（Car -> Agent）
- 任务结果：`car:task_result`（Car -> Agent）

每条命令为 JSON 格式，建议参考 `redis-protocol.json`。下面给出常用示例：

示例：设置速度（立即生效）

```bash
redis-cli PUBLISH car:commands '{"action_type":"set_velocity","params":{"linear":1.0,"angular":0.0},"task_id":"a1b2c3d4"}'
```

示例：点位移动（到达后返回 task_result）

```bash
redis-cli PUBLISH car:commands '{"action_type":"point_move","params":{"coordinate":[3.0,4.0,90.0]},"task_id":"t123"}'
```

示例：停止当前动作

```bash
redis-cli PUBLISH car:commands '{"action_type":"stop_action","params":{},"task_id":"stop1"}'
```

fixed_circle（简化实现）
- 发布 `fixed_circle` 会启动一个循环巡逻行为（在给定中心与半径上生成若干点并循环 point_move），直到接收到新的移动类命令或 `stop_action`。

```bash
redis-cli PUBLISH car:commands '{"action_type":"fixed_circle","params":{"point":[0,0],"radius":3.0},"task_id":"circle1"}'
```

target_searching 流程（与视觉/传感模块交互）
1. Agent 发布 `target_searching` 命令：

```bash
redis-cli PUBLISH car:commands '{"action_type":"target_searching","params":{"description":"ball"},"task_id":"search1"}'
```

2. Bridge 会向 ROS 话题 `/car/start_search` 发布字符串消息（内容为描述，例如 "ball"）。视觉或传感模块监听该话题并开始搜索。

3. 当视觉模块定位到目标时，应向 `/car/goal_point` 发布 `std_msgs/Float32MultiArray`，例如：

```bash
rostopic pub /car/goal_point std_msgs/Float32MultiArray "data: [1.2, 0.5, 45.0]" --once
```

4. `redis_bridge.py` 收到 `/car/goal_point` 后，会把坐标作为 `car:task_result` 发布回 Redis（action_type=`target_searching`，message 字段包含坐标）。注意：该流程不会打断车辆当前的移动任务。

监听状态与任务结果
- 监听状态：

```bash
redis-cli SUBSCRIBE car:status
```

- 监听任务结果：

```bash
redis-cli SUBSCRIBE car:task_result
```

调试与常见问题
- 若未收到 `car:status`：确认 `/my_car/odom` 正在被发布，且 `redis_bridge.py` 可订阅该话题。
- 若 `car:task_result` 未返回：检查 `redis_bridge.py` 与 `CarController` 的日志，确认命令是否被正确解析并执行，或是否发生超时（默认 1000s，可通过 `~task_timeout` 参数调整）。
- 覆盖 Redis 地址：通过环境变量 `REDIS_HOST`/`REDIS_PORT`。

后续建议
- 若需要在无 ROS 环境下做离线测试，可编写模拟发布 `/my_car/odom` 与 `/car/goal_point` 的脚本进行集成测试。

文件位置
- 桥接脚本： `con/src/run_car/redis_bridge.py`
- 协议： `con/src/run_car/redis-protocol.json`
- 控制器（ROS 节点）： `con/src/run_car/script/car_move_contorl.py`

---
若需要，我可以继续：
- 编写一个小的 `redis_bridge_example.py` 用于演示如何发布多种命令并观察 `car:task_result`，或
- 增加 systemd/launch 脚本方便部署。
