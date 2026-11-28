#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""nav_goal_dispatch —— RViz 2D Goal Pose -> Nav2 planner -> 位置点 -> mcu_bridge

链路（调试期本机跑，后期可原样搬到机器人）：

    RViz 2D Goal Pose --/goal_pose--> nav_goal_dispatch
        -> ComputePathToPose (planner_server) -> /plan (nav_msgs/Path)
        -> 按 lookahead 连续跟踪，10 Hz 发 /mcu_bridge/target_pose (PoseStamped, map)
        -> mcu_bridge 用 TF map->odom 换到 odom，按 0x7E 0x02 帧发 MCU

约束 / 行为：
  * 只做规划，不启 controller_server / bt_navigator；
  * 开机一次性重定位：reloc_bridge --once 提供 map->odom，之后本节点只读
    /reloc_status 做健康检查，不再接收新的重定位；
  * 连续跟踪：目标 yaw = 路径切线；
  * 终点两段：先到点（yaw 保持路径切线），再原地转到 goal yaw；
  * 目标 10 Hz 连续刷新；若本节点停发，mcu_bridge 的 target_timeout_stop
    会把当前位姿当目标发，让 MCU 停在原地；
  * 定位丢失 / 串口断开 / TF 超时 / 重定位 recover 计数变化 -> 立即发当前位姿
    作为停止目标并清目标。

不直接发布 /cmd_vel；以后 MCU 支持速度闭环时再加 output_mode:=velocity。
"""

import json
import math
import re
import time
from bisect import bisect_right

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import (Buffer, ConnectivityException, ExtrapolationException,
                     LookupException, TransformListener)

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Empty, String

from nav2_msgs.action import ComputePathToPose


# ---------------------------------------------------------------------------
# 小工具
# ---------------------------------------------------------------------------
def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quat_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def angle_diff(a, b):
    return abs(wrap_angle(a - b))


def dist_xy(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def pose_to_tuple(msg):
    p = msg.pose.position
    return (float(p.x), float(p.y), yaw_from_quat(msg.pose.orientation))


class NavGoalDispatch(Node):
    # 状态机
    WAIT_LOCALIZED = 'WAIT_LOCALIZED'
    IDLE = 'IDLE'
    PLANNING = 'PLANNING'
    FOLLOWING = 'FOLLOWING'
    FINAL_TRANSLATE = 'FINAL_TRANSLATE'
    FINAL_ROTATE = 'FINAL_ROTATE'
    STOPPING = 'STOPPING'
    DONE = 'DONE'
    ERROR = 'ERROR'

    def __init__(self):
        super().__init__('nav_goal_dispatch')

        # ---------------- 参数 ----------------
        for name, default in [
            ('map_frame', 'map'), ('base_frame', 'base_link'),
            ('goal_topic', '/goal_pose'), ('plan_topic', '/plan'),
            ('planner_action', '/compute_path_to_pose'),
            ('planner_id', 'GridBased'),
            ('mcu_target_topic', '/mcu_bridge/target_pose'),
            ('mcu_clear_topic', '/mcu_bridge/clear'),
            ('mcu_status_topic', '/mcu_bridge/status'),
            ('reloc_status_topic', '/reloc_status'),
            ('status_topic', '/nav_dispatch/status'),
            ('cancel_topic', '/nav_dispatch/cancel'),
        ]:
            self.declare_parameter(name, default)
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('lookahead', 0.60)
        self.declare_parameter('waypoint_mode', 'lookahead')   # lookahead | polyline
        self.declare_parameter('waypoint_spacing', 0.0)        # m；polyline 先按弧长抽稀
        self.declare_parameter('simplify_epsilon', 0.0)        # m；RDP 折线简化
        self.declare_parameter('arrival_xy', 0.12)             # m；折线点到点阈值
        self.declare_parameter('waypoint_timeout', 30.0)       # s；单点超时
        self.declare_parameter('final_arrival_xy', 0.06)
        self.declare_parameter('final_arrival_yaw_deg', 3.0)
        self.declare_parameter('replan_deviation', 0.40)
        self.declare_parameter('replan_interval', 1.0)
        self.declare_parameter('tf_timeout', 0.5)
        self.declare_parameter('require_reloc', True)
        self.declare_parameter('stop_on_reloc_loss', True)
        self.declare_parameter('stop_on_serial_loss', True)
        self.declare_parameter('dry_run', False)

        g = self.get_parameter
        self.map_frame = str(g('map_frame').value).lstrip('/')
        self.base_frame = str(g('base_frame').value).lstrip('/')
        self.goal_topic = str(g('goal_topic').value)
        self.plan_topic = str(g('plan_topic').value)
        self.planner_action = str(g('planner_action').value)
        self.planner_id = str(g('planner_id').value)
        self.mcu_target_topic = str(g('mcu_target_topic').value)
        self.mcu_clear_topic = str(g('mcu_clear_topic').value)
        self.mcu_status_topic = str(g('mcu_status_topic').value)
        self.reloc_status_topic = str(g('reloc_status_topic').value)
        self.status_topic = str(g('status_topic').value)
        self.cancel_topic = str(g('cancel_topic').value)
        self.control_rate = max(1.0, float(g('control_rate_hz').value))
        self.lookahead = max(0.05, float(g('lookahead').value))
        self.waypoint_mode = str(g('waypoint_mode').value).strip().lower()
        self.waypoint_spacing = max(0.0, float(g('waypoint_spacing').value))
        self.simplify_epsilon = max(0.0, float(g('simplify_epsilon').value))
        self.arrival_xy = max(0.01, float(g('arrival_xy').value))
        self.waypoint_timeout = max(0.0, float(g('waypoint_timeout').value))
        self.final_arrival_xy = max(0.01, float(g('final_arrival_xy').value))
        self.final_arrival_yaw = math.radians(
            max(0.5, float(g('final_arrival_yaw_deg').value)))
        self.replan_deviation = max(0.05, float(g('replan_deviation').value))
        self.replan_interval = max(0.1, float(g('replan_interval').value))
        self.tf_timeout = max(0.1, float(g('tf_timeout').value))
        self.require_reloc = bool(g('require_reloc').value)
        self.stop_on_reloc_loss = bool(g('stop_on_reloc_loss').value)
        self.stop_on_serial_loss = bool(g('stop_on_serial_loss').value)
        self.dry_run = bool(g('dry_run').value)

        # ---------------- 状态 ----------------
        self.state = self.WAIT_LOCALIZED
        self.pose = None                 # (x, y, yaw) in map
        self.tf_stamp = 0.0
        self.reloc_ok = False
        self.reloc_mode = ''
        self.reloc_applied = 0
        self.reloc_recover = 0
        self.reloc_first = 0
        self._last_recover = None
        self.serial_ok = False
        self.goal = None                 # PoseStamped in map
        self.goal_xy = None
        self.goal_yaw = 0.0
        self.path = None
        self.path_s = []
        self.path_xy = []
        self.path_yaw = []
        self.path_total = 0.0
        self.closest_i = 0
        self.closest_dist = float('inf')
        self.waypoints = []
        self.wp_index = 0
        self.wp_stamp = 0.0
        self.plan_pending = False
        self.goal_handle = None
        self.plan_token = 0
        self.last_replan = 0.0
        self.n_replans = 0
        self.stop_time = 0.0
        self.error_reason = ''

        # ---------------- ROS 接口 ----------------
        self.create_subscription(PoseStamped, self.goal_topic, self.on_goal, 10)
        self.create_subscription(String, self.reloc_status_topic, self.on_reloc, 10)
        self.create_subscription(String, self.mcu_status_topic, self.on_mcu, 10)
        self.create_subscription(Empty, self.cancel_topic, self.on_cancel, 10)

        self.pub_target = self.create_publisher(PoseStamped, self.mcu_target_topic, 10)
        self.pub_clear = self.create_publisher(Empty, self.mcu_clear_topic, 10)
        self.pub_plan = self.create_publisher(Path, self.plan_topic, 10)
        self.pub_status = self.create_publisher(String, self.status_topic, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.action_client = ActionClient(self, ComputePathToPose, self.planner_action)

        self.create_timer(1.0 / self.control_rate, self.control)
        self.create_timer(0.5, self.publish_status)

        self.get_logger().info(
            'nav_goal_dispatch: %s -> %s | 规划 %s | 目标 %s | lookahead %.2f m '
            '| 终点 %.2f m / %.1f deg | dry_run=%s'
            % (self.map_frame, self.base_frame, self.planner_action,
               self.mcu_target_topic, self.lookahead, self.final_arrival_xy,
               math.degrees(self.final_arrival_yaw), self.dry_run))

    # ---------------------------------------------------------------- 健康状态
    def ready(self):
        if self.require_reloc and not self.reloc_ok:
            return False
        if self.pose is None:
            return False
        if time.monotonic() - self.tf_stamp > self.tf_timeout:
            return False
        if self.stop_on_serial_loss and not self.serial_ok:
            return False
        return True

    def on_reloc(self, msg):
        s = msg.data
        m_mode = re.search(r'mode=(\w+)', s)
        m_applied = re.search(r'applied=(\d+)', s)
        m_recover = re.search(r'recover=(\d+)', s)
        m_first = re.search(r'first=(\d+)', s)
        if m_mode:
            self.reloc_mode = m_mode.group(1)
        if m_applied:
            self.reloc_applied = int(m_applied.group(1))
        if m_recover:
            self.reloc_recover = int(m_recover.group(1))
        if m_first:
            self.reloc_first = int(m_first.group(1))
        self.reloc_ok = (self.reloc_mode in ('APPLIED', 'TRACKING')
                         and self.reloc_applied >= 1)

        # 一次性重定位后 recover 不应再变；变了说明 map->odom 跳了，立即停。
        if self._last_recover is None:
            self._last_recover = self.reloc_recover
        elif self.reloc_recover != self._last_recover:
            self._last_recover = self.reloc_recover
            if self.state in (self.FOLLOWING, self.FINAL_TRANSLATE,
                              self.FINAL_ROTATE, self.PLANNING):
                self.abort('reloc recover %d -> map->odom 跳变'
                           % self.reloc_recover)

    def on_mcu(self, msg):
        self.serial_ok = ('port_open=True' in msg.data)
        if not self.serial_ok and self.state in (
                self.FOLLOWING, self.FINAL_TRANSLATE, self.FINAL_ROTATE,
                self.PLANNING):
            self.abort('mcu_bridge 串口断开')

    # ---------------------------------------------------------------- 目标/规划
    def on_goal(self, msg):
        if not self.ready():
            self.get_logger().warn(
                '收到目标但还没准备好（reloc_ok=%s serial_ok=%s pose=%s），忽略；'
                '先等一次性重定位到 TRACKING。'
                % (self.reloc_ok, self.serial_ok, self.pose is not None))
            return

        goal = self.to_map_frame(msg)
        if goal is None:
            self.get_logger().warn('目标坐标系转换到 %s 失败，忽略' % self.map_frame)
            return

        # 新目标：取消旧规划
        if self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:                       # noqa: BLE001
                pass
        self.goal_handle = None
        self.goal = goal
        self.goal_xy = (goal.pose.position.x, goal.pose.position.y)
        self.goal_yaw = yaw_from_quat(goal.pose.orientation)
        self.plan_token += 1
        self.path = None
        self.plan_pending = False
        self.closest_i = 0
        self.closest_dist = float('inf')
        self.state = self.PLANNING
        self.error_reason = ''
        self.get_logger().info(
            '新目标 %s: (%.2f, %.2f, %.1f°) -> 规划'
            % (self.map_frame, self.goal_xy[0], self.goal_xy[1],
               math.degrees(self.goal_yaw)))

    def to_map_frame(self, msg):
        frame = (msg.header.frame_id or self.map_frame).lstrip('/')
        if frame == self.map_frame:
            out = PoseStamped()
            out.header.frame_id = self.map_frame
            out.header.stamp = self.get_clock().now().to_msg()
            out.pose = msg.pose
            return out
        # map <- frame
        tf = self.lookup(self.map_frame, frame)
        if tf is None:
            return None
        out = PoseStamped()
        out.header.frame_id = self.map_frame
        out.header.stamp = self.get_clock().now().to_msg()
        t = tf.transform.translation
        r = tf.transform.rotation
        px = float(msg.pose.position.x)
        py = float(msg.pose.position.y)

        # 用四元数旋转 (px, py, 0)
        def rot(q, vx, vy, vz):
            tx = 2.0 * (q.y * vz - q.z * vy)
            ty = 2.0 * (q.z * vx - q.x * vz)
            tz = 2.0 * (q.x * vy - q.y * vx)
            return (vx + q.w * tx + (q.y * tz - q.z * ty),
                    vy + q.w * ty + (q.z * tx - q.x * tz),
                    vz + q.w * tz + (q.x * ty - q.y * tx))
        dx, dy, _ = rot(r, px, py, 0.0)
        out.pose.position.x = t.x + dx
        out.pose.position.y = t.y + dy
        out.pose.orientation.z = math.sin(
            (yaw_from_quat(r) + yaw_from_quat(msg.pose.orientation)) * 0.5)
        out.pose.orientation.w = math.cos(
            (yaw_from_quat(r) + yaw_from_quat(msg.pose.orientation)) * 0.5)
        return out

    def try_plan(self):
        if self.plan_pending or self.goal is None or self.pose is None:
            return
        if not self.action_client.server_is_ready():
            return
        goal_msg = ComputePathToPose.Goal()
        goal_msg.start = self.pose_stamped(self.pose)
        goal_msg.goal = self.goal
        goal_msg.planner_id = self.planner_id
        goal_msg.use_start = True
        self.plan_pending = True
        fut = self.action_client.send_goal_async(goal_msg)
        # 新目标会 cancel 旧 action；用 token 丢弃旧响应，避免旧路径覆盖新目标
        fut._nav_plan_token = self.plan_token
        fut.add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        if getattr(future, '_nav_plan_token', None) != self.plan_token:
            return
        try:
            goal_handle = future.result()
        except Exception as e:                      # noqa: BLE001
            self.plan_pending = False
            self.set_error('规划 action 调用失败: %s' % e)
            return
        if goal_handle is None or not goal_handle.accepted:
            self.plan_pending = False
            self.set_error('planner_server 拒绝了规划请求')
            return
        self.goal_handle = goal_handle
        res_fut = goal_handle.get_result_async()
        res_fut._nav_plan_token = self.plan_token
        res_fut.add_done_callback(self.on_plan_result)

    def on_plan_result(self, future):
        if getattr(future, '_nav_plan_token', None) != self.plan_token:
            return
        self.plan_pending = False
        try:
            result = future.result().result
            path = result.path
        except Exception as e:                      # noqa: BLE001
            self.set_error('规划结果读取失败: %s' % e)
            return
        if path is None or len(path.poses) < 2:
            self.set_error('规划返回空路径（目标可能在未知/障碍区）')
            return
        self.set_path(path)
        self.state = self.FOLLOWING
        self.last_replan = time.monotonic()
        self.get_logger().info(
            '规划成功：%d 个点，路径长 %.2f m；开始 lookahead 连续跟踪'
            % (len(path.poses), self.path_total))

    def set_path(self, path):
        self.path = path
        xy = []
        yaw = []
        for p in path.poses:
            xy.append((float(p.pose.position.x), float(p.pose.position.y)))
            yaw.append(yaw_from_quat(p.pose.orientation))
        # 中间点和最后一点都用路径切线；goal yaw 单独在 FINAL_ROTATE 阶段使用，
        # 这样 FINAL_TRANSLATE 只平移、不边平移边转。
        for i in range(len(xy)):
            j = i + 1 if i < len(xy) - 1 else i
            k = i if i < len(xy) - 1 else i - 1
            dx = xy[j][0] - xy[k][0]
            dy = xy[j][1] - xy[k][1]
            if math.hypot(dx, dy) > 1e-6:
                yaw[i] = math.atan2(dy, dx)
        self.path_xy = xy
        self.path_yaw = yaw
        s = [0.0]
        for i in range(1, len(xy)):
            s.append(s[-1] + dist_xy(xy[i - 1], xy[i]))
        self.path_s = s
        self.path_total = s[-1] if s else 0.0
        # ---- polyline 模式：先按弧长抽稀，再 RDP 简化成关键折线点 ----
        self.waypoints = []
        self.wp_index = 0
        self.wp_stamp = 0.0
        if self.waypoint_mode == 'polyline' and len(xy) >= 2:
            pts = self.resample_xy(xy, s, self.waypoint_spacing)
            pts = self.rdp(pts, self.simplify_epsilon)
            wps = []
            for k, (x, y) in enumerate(pts):
                if k < len(pts) - 1:
                    dx = pts[k + 1][0] - x
                    dy = pts[k + 1][1] - y
                    yy = (math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-6
                          else self.goal_yaw)
                else:
                    # 最后一点保持最后一段切线；goal yaw 留给 FINAL_ROTATE
                    yy = (math.atan2(y - wps[-1][1], x - wps[-1][0])
                          if wps else self.goal_yaw)
                wps.append((float(x), float(y), float(yy)))
            self.waypoints = wps
            self.get_logger().info(
                'polyline: %d 个关键点（原始 %d 点，spacing=%.2f, RDP eps=%.2f）'
                % (len(wps), len(xy), self.waypoint_spacing, self.simplify_epsilon))
        self.pub_plan.publish(path)

    # ---------------------------------------------------------------- 控制循环
    def control(self):
        now = time.monotonic()
        pose = self.lookup_pose()
        if pose is not None:
            self.pose = pose
            self.tf_stamp = now
        tf_ok = (now - self.tf_stamp) < self.tf_timeout

        if self.state == self.WAIT_LOCALIZED:
            if self.ready():
                self.state = self.IDLE
                self.get_logger().info(
                    '定位/串口就绪（reloc=%s applied=%d），可以点 2D Goal Pose'
                    % (self.reloc_mode, self.reloc_applied))
            return

        if self.state == self.PLANNING:
            if self.stop_on_reloc_loss and self.require_reloc and not self.reloc_ok:
                self.abort('规划期间重定位丢失')
                return
            if self.stop_on_serial_loss and not self.serial_ok:
                self.abort('规划期间串口断开')
                return
            self.try_plan()
            return

        if self.state in (self.FOLLOWING, self.FINAL_TRANSLATE,
                          self.FINAL_ROTATE):
            if self.stop_on_reloc_loss and self.require_reloc and not self.reloc_ok:
                self.abort('重定位丢失')
                return
            if self.stop_on_serial_loss and not self.serial_ok:
                self.abort('串口断开')
                return
            if not tf_ok or self.pose is None:
                self.abort('TF %s->%s 超时' % (self.map_frame, self.base_frame))
                return

        if self.state == self.FOLLOWING:
            self.follow(now)
        elif self.state == self.FINAL_TRANSLATE:
            self.final_translate()
        elif self.state == self.FINAL_ROTATE:
            self.final_rotate()
        elif self.state == self.STOPPING:
            if now - self.stop_time > 0.30:
                self.pub_clear.publish(Empty())
                self.state = self.DONE
            elif self.pose is not None:
                self.publish_target_xy(self.pose[0], self.pose[1], self.pose[2])
        elif self.state == self.DONE:
            return

    def follow(self, now):
        if self.path is None or len(self.path_xy) < 2:
            self.abort('路径为空')
            return
        # ---- polyline：逐关键点走，到点再切下一个 ----
        if self.waypoint_mode == 'polyline' and self.waypoints:
            if self.wp_stamp <= 0.0:
                self.wp_stamp = now
            if (self.waypoint_timeout > 0.0
                    and now - self.wp_stamp > self.waypoint_timeout):
                self.abort('折线点超时（第 %d/%d 点）'
                           % (self.wp_index + 1, len(self.waypoints)))
                return
            x, y, yaw = self.waypoints[self.wp_index]
            d = dist_xy(self.pose, (x, y))
            self.closest_i = self.wp_index
            self.closest_dist = d
            if d <= self.arrival_xy:
                if self.wp_index < len(self.waypoints) - 1:
                    self.wp_index += 1
                    self.wp_stamp = now
                    x, y, yaw = self.waypoints[self.wp_index]
                else:
                    # 到最后一个折线点：先平移到位，再原地转 goal yaw
                    self.state = self.FINAL_TRANSLATE
                    self.publish_target_xy(self.goal_xy[0], self.goal_xy[1],
                                           self.path_yaw[-1])
                    return
            self.publish_target_xy(x, y, yaw)
            return
        # 最近点
        best_i, best_d = 0, float('inf')
        for i, p in enumerate(self.path_xy):
            d = dist_xy(p, self.pose)
            if d < best_d:
                best_i, best_d = i, d
        self.closest_i, self.closest_dist = best_i, best_d

        # 偏离路径 -> 重规划
        if (best_d > self.replan_deviation
                and now - self.last_replan > self.replan_interval):
            self.n_replans += 1
            self.get_logger().warn(
                '偏离路径 %.2f m > %.2f，重规划（第 %d 次）'
                % (best_d, self.replan_deviation, self.n_replans))
            self.state = self.PLANNING
            self.path = None
            self.plan_pending = False
            self.last_replan = now
            return

        remaining = self.path_total - self.path_s[best_i]
        if remaining <= self.lookahead:
            # 先到点：yaw 用路径末端切线，不做原地转
            self.state = self.FINAL_TRANSLATE
            yaw = self.path_yaw[-1]
            self.publish_target_xy(self.goal_xy[0], self.goal_xy[1], yaw)
            return

        s_target = min(self.path_s[best_i] + self.lookahead, self.path_total)
        x, y, yaw = self.sample_path(s_target)
        self.publish_target_xy(x, y, yaw)

    def final_translate(self):
        d = dist_xy(self.pose, self.goal_xy)
        if d <= self.final_arrival_xy:
            # 到点后：原地转到 goal yaw
            self.state = self.FINAL_ROTATE
            self.publish_target_xy(self.goal_xy[0], self.goal_xy[1], self.goal_yaw)
            self.get_logger().info('已到点（%.2f m），开始原地转向 %.1f°'
                                   % (d, math.degrees(self.goal_yaw)))
            return
        yaw = self.path_yaw[-1] if self.path_yaw else self.pose[2]
        self.publish_target_xy(self.goal_xy[0], self.goal_xy[1], yaw)

    def final_rotate(self):
        self.publish_target_xy(self.goal_xy[0], self.goal_xy[1], self.goal_yaw)
        dyaw = angle_diff(self.pose[2], self.goal_yaw)
        if dyaw <= self.final_arrival_yaw:
            self.get_logger().info('终点 yaw 达标（%.1f°），停止' % math.degrees(dyaw))
            self.stop('goal reached')

    def sample_path(self, s):
        """在弧长 s 处插值出 (x, y, yaw)。"""
        if s <= 0.0:
            return (self.path_xy[0][0], self.path_xy[0][1], self.path_yaw[0])
        if s >= self.path_total:
            return (self.path_xy[-1][0], self.path_xy[-1][1], self.path_yaw[-1])
        i = bisect_right(self.path_s, s) - 1
        i = max(0, min(i, len(self.path_xy) - 2))
        s0, s1 = self.path_s[i], self.path_s[i + 1]
        t = 0.0 if s1 <= s0 else (s - s0) / (s1 - s0)
        x = self.path_xy[i][0] + t * (self.path_xy[i + 1][0] - self.path_xy[i][0])
        y = self.path_xy[i][1] + t * (self.path_xy[i + 1][1] - self.path_xy[i][1])
        yaw = self.path_yaw[i]
        return (x, y, yaw)

    def resample_xy(self, xy, s, spacing):
        """按弧长等距抽稀；spacing<=0 时原样返回。"""
        if spacing <= 0.0 or len(xy) < 3 or not s:
            return list(xy)
        total = s[-1]
        out = [xy[0]]
        cur = spacing
        while cur < total:
            i = bisect_right(s, cur) - 1
            i = max(0, min(i, len(xy) - 2))
            s0, s1 = s[i], s[i + 1]
            t = 0.0 if s1 <= s0 else (cur - s0) / (s1 - s0)
            out.append((xy[i][0] + t * (xy[i + 1][0] - xy[i][0]),
                        xy[i][1] + t * (xy[i + 1][1] - xy[i][1])))
            cur += spacing
        if out[-1] != xy[-1]:
            out.append(xy[-1])
        return out

    @staticmethod
    def _point_line_dist(p, a, b):
        ax, ay = a
        bx, by = b
        px, py = p
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        if L2 <= 1e-12:
            return math.hypot(px - ax, py - ay)
        t = ((px - ax) * dx + (py - ay) * dy) / L2
        t = max(0.0, min(1.0, t))
        return math.hypot(px - (ax + t * dx), py - (ay + t * dy))

    def rdp(self, pts, eps):
        """Douglas-Peucker 折线简化；eps<=0 时原样返回。"""
        if eps <= 0.0 or len(pts) < 3:
            return list(pts)
        a, b = pts[0], pts[-1]
        idx, dmax = -1, -1.0
        for i in range(1, len(pts) - 1):
            d = self._point_line_dist(pts[i], a, b)
            if d > dmax:
                idx, dmax = i, d
        if dmax > eps and idx > 0:
            left = self.rdp(pts[:idx + 1], eps)
            right = self.rdp(pts[idx:], eps)
            return left[:-1] + right
        return [a, b]

    # ---------------------------------------------------------------- 输出/停止
    def publish_target_xy(self, x, y, yaw):
        if self.dry_run:
            return
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        z, w = quat_from_yaw(float(yaw))[2], quat_from_yaw(float(yaw))[3]
        msg.pose.orientation.z = z
        msg.pose.orientation.w = w
        self.pub_target.publish(msg)

    def stop(self, why):
        self.get_logger().info('停止：%s' % why)
        if self.pose is not None:
            self.publish_target_xy(self.pose[0], self.pose[1], self.pose[2])
        self.stop_time = time.monotonic()
        self.state = self.STOPPING

    def abort(self, why):
        self.get_logger().error('中止：%s' % why)
        self.error_reason = why
        # 让还在路上的规划响应失效，避免 abort 之后又被旧结果拉回 FOLLOWING
        self.plan_token += 1
        if self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:                       # noqa: BLE001
                pass
        self.goal_handle = None
        # 先发当前位姿作为停止目标，保持 0.3 s 再清；不能立刻 clear，
        # 否则 target 帧可能还没发到 mcu_bridge，MCU 仍保持上一个 lookahead 点。
        self.publish_target_xy(self.pose[0], self.pose[1], self.pose[2]) \
            if self.pose is not None else None
        self.stop_time = time.monotonic()
        self.state = self.STOPPING

    def set_error(self, why):
        # 规划失败也要停，不能把上一帧目标留在 MCU 里继续走。
        self.abort(why)

    def on_cancel(self, _msg):
        self.abort('收到 /nav_dispatch/cancel')

    # ---------------------------------------------------------------- TF/状态
    def lookup(self, target, source):
        try:
            return self.tf_buffer.lookup_transform(target, source, Time())
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None

    def lookup_pose(self):
        tf = self.lookup(self.map_frame, self.base_frame)
        if tf is None:
            return None
        t = tf.transform.translation
        return (float(t.x), float(t.y),
                yaw_from_quat(tf.transform.rotation))

    def pose_stamped(self, pose):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.pose.position.x = float(pose[0])
        msg.pose.position.y = float(pose[1])
        z, w = quat_from_yaw(float(pose[2]))[2], quat_from_yaw(float(pose[2]))[3]
        msg.pose.orientation.z = z
        msg.pose.orientation.w = w
        return msg

    def publish_status(self):
        goal = None
        if self.goal_xy is not None:
            goal = [round(self.goal_xy[0], 3), round(self.goal_xy[1], 3),
                    round(math.degrees(self.goal_yaw), 1)]
        data = {
            'state': self.state,
            'pose': [round(self.pose[0], 3), round(self.pose[1], 3),
                     round(math.degrees(self.pose[2]), 1)] if self.pose else None,
            'goal': goal,
            'waypoint': ([self.wp_index, len(self.waypoints)]
                         if self.waypoint_mode == 'polyline' and self.waypoints
                         else [self.closest_i, len(self.path_xy)]),
            'path_dev': round(self.closest_dist, 3)
                        if self.closest_dist < float('inf') else None,
            'dist_goal': round(dist_xy(self.pose, self.goal_xy), 3)
                         if (self.pose and self.goal_xy) else None,
            'reloc': [self.reloc_mode, self.reloc_applied, self.reloc_recover],
            'serial': self.serial_ok,
            'replans': self.n_replans,
            'lookahead': self.lookahead,
            'error': self.error_reason,
        }
        self.pub_status.publish(String(data=json.dumps(data, ensure_ascii=False)))

    # ---------------------------------------------------------------- 退出
    def shutdown(self):
        try:
            if self.pose is not None:
                self.publish_target_xy(self.pose[0], self.pose[1], self.pose[2])
            self.pub_clear.publish(Empty())
        except Exception:                           # noqa: BLE001
            pass
        print('[nav_goal_dispatch] 停止 | state=%s replans=%d'
              % (self.state, self.n_replans), flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = NavGoalDispatch()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    main()
