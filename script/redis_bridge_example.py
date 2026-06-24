#!/usr/bin/env python3
"""交互式 Redis 指令发布示例

用法：运行脚本后通过数字选择要发布的命令，脚本会把对应的 JSON 发布到 `car:commands`，并监听 `car:task_result` 打印结果。

依赖：redis（见 ../requirements.txt）
"""

import json
import uuid
import time
import os
import redis


def gen_task_id():
    return uuid.uuid4().hex[:8]


class RedisExample:
    def __init__(self, host='localhost', port=6379, timeout=30):
        self.r = redis.Redis(host=host, port=port, decode_responses=True)
        self.timeout = timeout

    def publish(self, payload):
        self.r.publish('car:commands', json.dumps(payload))

    def wait_task_result(self, task_id, timeout=None):
        ps = self.r.pubsub(ignore_subscribe_messages=True)
        ps.subscribe('car:task_result')
        t0 = time.time()
        to = timeout or self.timeout
        try:
            while time.time() - t0 < to:
                msg = ps.get_message(timeout=1)
                if not msg:
                    continue
                try:
                    data = json.loads(msg['data'])
                except Exception:
                    continue
                if data.get('task_id') == task_id:
                    return data
        finally:
            try:
                ps.close()
            except Exception:
                pass
        return None


def menu():
    print('\n选择要发送的指令：')
    print('1) set_velocity (linear, angular)')
    print('2) point_move (x, y, heading-deg)')
    print('3) stop_action')
    print('4) fixed_circle (cx, cy, radius)')
    print('5) target_searching (description)')
    print('6) move (orientation-deg, distance-m, relative True/False)')
    print('7) rotate (angle-deg or continuous by direction)')
    print('8) return_to_base')
    print('0) 退出')


def main():
    host = os.environ.get('REDIS_HOST', 'localhost')
    port = int(os.environ.get('REDIS_PORT', '6379'))
    ex = RedisExample(host=host, port=port)
    print('Redis 示例发布器，连接 %s:%s' % (host, port))

    while True:
        menu()
        c = input('选择: ').strip()
        if c == '0':
            break
        if c == '1':
            linear = float(input('linear (m/s): ').strip() or 0)
            # protocol: angular is degrees/sec
            angular = float(input('angular (deg/s): ').strip() or 0)
            task_id = gen_task_id()
            payload = {'action_type': 'set_velocity', 'params': {'linear': linear, 'angular': angular}, 'task_id': task_id}
            ex.publish(payload)
            print('已发布 set_velocity task_id=%s' % task_id)
            res = ex.wait_task_result(task_id, timeout=10)
            print('task_result:', res)

        elif c == '2':
            x = float(input('x: ').strip())
            y = float(input('y: ').strip())
            heading = float(input('heading (deg, optional, enter空为0): ').strip() or 0)
            task_id = gen_task_id()
            payload = {'action_type': 'point_move', 'params': {'coordinate': [x, y, heading]}, 'task_id': task_id}
            ex.publish(payload)
            print('已发布 point_move task_id=%s' % task_id)
            res = ex.wait_task_result(task_id, timeout=60)
            print('task_result:', res)

        elif c == '3':
            task_id = gen_task_id()
            payload = {'action_type': 'stop_action', 'params': {}, 'task_id': task_id}
            ex.publish(payload)
            print('已发布 stop_action task_id=%s' % task_id)
            res = ex.wait_task_result(task_id, timeout=10)
            print('task_result:', res)

        elif c == '4':
            cx = float(input('center x: ').strip())
            cy = float(input('center y: ').strip())
            radius = float(input('radius: ').strip() or 2.0)
            task_id = gen_task_id()
            payload = {'action_type': 'fixed_circle', 'params': {'point': [cx, cy], 'radius': radius}, 'task_id': task_id}
            ex.publish(payload)
            print('已发布 fixed_circle task_id=%s' % task_id)
            res = ex.wait_task_result(task_id, timeout=300)
            print('task_result:', res)

        elif c == '5':
            desc = input('description: ').strip()
            task_id = gen_task_id()
            payload = {'action_type': 'target_searching', 'params': {'description': desc}, 'task_id': task_id}
            ex.publish(payload)
            print('已发布 target_searching task_id=%s, 等待 car:task_result 或 /car/goal_point' % task_id)
            res = ex.wait_task_result(task_id, timeout=120)
            print('task_result:', res)

        elif c == '6':
            orientation = float(input('orientation (deg): ').strip())
            distance = float(input('distance (m): ').strip())
            rel_input = input('relative? (y/N): ').strip().lower()
            relative = True if rel_input in ('y', 'yes') else False
            task_id = gen_task_id()
            payload = {'action_type': 'move', 'params': {'orientation': orientation, 'distance': distance, 'relative': relative}, 'task_id': task_id}
            ex.publish(payload)
            print('已发布 move task_id=%s' % task_id)
            res = ex.wait_task_result(task_id, timeout=60)
            print('task_result:', res)

        elif c == '7':
            angle_in = input('angle (deg, leave empty for continuous): ').strip()
            task_id = gen_task_id()
            if angle_in:
                angle = float(angle_in)
                payload = {'action_type': 'rotate', 'params': {'angle': angle}, 'task_id': task_id}
                ex.publish(payload)
                print('已发布 rotate(to angle) task_id=%s' % task_id)
                res = ex.wait_task_result(task_id, timeout=30)
                print('task_result:', res)
            else:
                direction = float(input('direction (1 for cw, -1 for ccw): ').strip() or 1.0)
                payload = {'action_type': 'rotate', 'params': {'direction': direction}, 'task_id': task_id}
                ex.publish(payload)
                print('已发布 rotate(continuous) task_id=%s' % task_id)
                res = ex.wait_task_result(task_id, timeout=30)
                print('task_result:', res)

        elif c == '8':
            task_id = gen_task_id()
            payload = {'action_type': 'return_to_base', 'params': {}, 'task_id': task_id}
            ex.publish(payload)
            print('已发布 return_to_base task_id=%s' % task_id)
            res = ex.wait_task_result(task_id, timeout=120)
            print('task_result:', res)

        else:
            print('无效选择')

    print('退出')


if __name__ == '__main__':
    main()
