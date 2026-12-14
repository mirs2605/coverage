#!/usr/bin/env python3
"""cleaning_zoneをNavigateCompleteCoverageアクションへ中継するROS 2ノード。

入力ポリゴンの検証、Nav2ゴール送信、進捗と終了状態の通知を行う。
経路生成と追従はNav2のcoverage_serverとCoverageNavigatorが担当する。
"""

from __future__ import annotations

from array import array
import functools
import hashlib
import struct
import threading
import time
from typing import Any

import rclpy
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point32, Polygon, PolygonStamped
from mirs_msgs.srv import StartScheduledCleaning
from nav_msgs.msg import OccupancyGrid
from opennav_coverage_msgs.action import NavigateCompleteCoverage
from rclpy.action import ActionClient
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener
from rclpy.time import Time

from coverage.cleaning_schedule import schedule_zone
from coverage.zone_field import NormalizedZone
from coverage.zone_map import zone_occupancy
from coverage.retry_policy import RetryPolicy
from coverage.goal_lifecycle import CoverageState


# /coverage/state 通知の terminal 状態文字列。
STATE_DONE = 'DONE'
STATE_CANCELED = 'CANCELED'
STATE_FAILED = 'FAILED'
STATE_FAILED_INVALID_ZONE = 'FAILED_INVALID_ZONE'
STATE_FAILED_REJECTED = 'FAILED_REJECTED'
STATE_WAITING_NAV_SERVER = 'WAITING_NAV_SERVER'

SCHEDULE_ACTION_RETRY_SEC = 2.0  # Nav2のキャンセル応答の待機上限と再送間隔 [s]
TERMINAL_GOAL_STATUSES = (
    GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)


def _coerce_float(value: Any, default: float) -> float:
    """ROSパラメータ値をfloatへ変換し、変換不能時は既定値を返す。"""
    try:
        if isinstance(value, str):
            value = value.strip().strip('"').strip("'")
        return float(value)
    except (TypeError, ValueError):
        return default


def _coerce_int(value: Any, default: int) -> int:
    """ROSパラメータ値を整数へ変換し、変換不能時は既定値を返す。"""
    try:
        if isinstance(value, str):
            value = value.strip().strip('"').strip("'")
        return int(float(value))
    except (TypeError, ValueError):
        return default


def _coerce_str(value: Any, default: str) -> str:
    """ROSパラメータ値を文字列へ変換し、Noneには既定値を返す。"""
    if value is None:
        return default
    if isinstance(value, str):
        return value
    return str(value)


class CoverageBridge(Node):
    """清掃ゾーンのNav2実行要求と状態通知を管理する。

    ``/cleaning_zone`` の最新値を送信し、サーバ不在やゴール拒否時は再試行する。
    新しいゾーンの受信時は実行中ゴールをキャンセルして最新値を優先する。
    """

    def __init__(self) -> None:
        """topic、action client、再試行タイマーを初期化する。"""
        super().__init__('coverage_bridge')
        self.declare_parameter('zone_topic', '/cleaning_zone')
        self.declare_parameter('state_topic', '/coverage/state')
        self.declare_parameter('action_name', 'navigate_complete_coverage')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('behavior_tree', '')
        self.declare_parameter('min_vertices', 3)
        self.declare_parameter('retry_limit', 3)
        self.declare_parameter('backoff_sec', 5.0)
        self.declare_parameter('check_map_occupancy', True)
        self.declare_parameter('max_occupied_ratio', 0.05)
        self.declare_parameter('enable_schedule', False)
        self.declare_parameter('enable_scheduled_start', False)
        self.declare_parameter('schedule_permission_topic', '/coverage/scheduled_start_allowed')
        # use_sim_timeはrclpyが自動宣言するため、ここでは重複して宣言しない。

        raw = {n: self.get_parameter(n).value for n in (
            'zone_topic', 'state_topic', 'action_name', 'frame_id',
            'behavior_tree',
        )}
        self._zone_topic = _coerce_str(raw['zone_topic'], '/cleaning_zone')
        self._state_topic = _coerce_str(raw['state_topic'], '/coverage/state')
        self._action_name = _coerce_str(
            raw['action_name'], 'navigate_complete_coverage')
        self._default_frame = _coerce_str(raw['frame_id'], 'map')
        self._behavior_tree = _coerce_str(raw['behavior_tree'], '')

        self._lifecycle = CoverageState()
        self._lock = threading.Lock()
        self._goal_handle = None
        # 拒否・実行失敗の連続計数。受理ではリセットしない。
        self._retry = RetryPolicy()
        self._sync_retry_params()
        # 同一state文字列の連続publishを抑止する。
        self._last_state = ''
        self._zone_vertices = 0
        self._zone_received_at: float | None = None
        self._occupancy_check = 'NOT_RUN'
        self._occupied_ratio: float | None = None
        self._unknown_ratio: float | None = None
        self._occupancy_limit: float | None = None
        self._goal_id = ''
        self._last_nav_error_code: int | None = None
        self._feedback_received_at: float | None = None
        self._remaining_distance: float | None = None
        self._recoveries = 0

        # state通知はQoS depth 10でpublishする。
        self._state_pub = self.create_publisher(String, self._state_topic, 10)
        phase_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._phase_pub = self.create_publisher(
            String, '/coverage/phase', phase_qos)
        self._diagnostics_pub = self.create_publisher(
            DiagnosticArray, '/diagnostics', 10)
        # 入力ゾーンをQoS depth 10で受信する。
        self.create_subscription(
            PolygonStamped, self._zone_topic, self._on_zone, 10
        )
        # 静的障害物の事前検証用に/mapをtransient localで受信する。
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._latest_map: OccupancyGrid | None = None
        self._map_revision = ''
        self._publish_map_revision = (
            self.get_parameter('enable_schedule').value
            or self.get_parameter('enable_scheduled_start').value)
        if self._publish_map_revision:
            self._map_revision_pub = self.create_publisher(String, 'coverage/map_revision', map_qos)
        self._scheduled_goal = False
        self._scheduled_cancel_reason = ''
        self._scheduled_cancel_future: Future | None = None
        self._scheduled_cancel_confirmed = False
        self._scheduled_cancel_retry_at = 0.0
        self._scheduled_result_future: Future | None = None
        self._scheduled_result_retry_at = 0.0
        self._scheduled_allowed_until = 0.0
        self._scheduled_execution_id = ''
        self._tf_buffer = None
        if self.get_parameter('enable_scheduled_start').value:
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            self.create_subscription(
                Bool, self.get_parameter('schedule_permission_topic').value,
                self._on_schedule_permission, 1)
            self.create_timer(0.25, self._check_schedule_permission,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_service(
            StartScheduledCleaning, 'coverage/start_scheduled', self._start_scheduled)
        self.create_subscription(
            OccupancyGrid, '/map', self._on_map, map_qos
        )
        self._nav_client: ActionClient = ActionClient(
            self, NavigateCompleteCoverage, self._action_name
        )
        # 保留ゾーンを1.0s周期で再送可能か確認する。
        self.create_timer(1.0, self._on_retry_timer)
        # 診断はGazebo停止中も1.0s周期で更新する。
        self.create_timer(
            1.0, self._publish_diagnostics,
            clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._set_phase('IDLE', 'waiting for cleaning_zone')

        self.get_logger().info(
            f'coverage_bridge started: zone={self._zone_topic} '
            f'action={self._action_name}'
        )

    def _bool_param(self, name: str, default: bool) -> bool:
        """指定パラメータをboolとして取得する。"""
        value = self.get_parameter(name).value
        if isinstance(value, bool):
            return value
        if isinstance(value, str):
            return value.strip().lower() in ('true', '1', 'yes')
        return default if value is None else bool(value)

    def _float_param(self, name: str, default: float) -> float:
        """指定パラメータをfloatとして取得する。"""
        return _coerce_float(self.get_parameter(name).value, default)

    def _int_param(self, name: str, default: int) -> int:
        """指定パラメータをintとして取得する。"""
        return _coerce_int(self.get_parameter(name).value, default)

    def _sync_retry_params(self) -> None:
        """再送上限と待機秒数 [s] をROSパラメータへ追従させる。"""
        with self._lock:
            self._retry.limit = self._int_param('retry_limit', 3)
            self._retry.backoff_sec = self._float_param('backoff_sec', 5.0)

    def _publish_state(self, text: str) -> None:
        """coverage状態文字列をstate topicへpublishする。同一文言の連続送信は抑止する。"""
        with self._lock:
            if text == self._last_state:
                return
            self._last_state = text
        msg = String()
        msg.data = text
        self._state_pub.publish(msg)

    def _set_phase(self, phase: str, reason: str = '') -> None:
        """最新の処理段階を保持し、変化時に/coverage/phaseへ通知する。"""
        with self._lock:
            changed = self._lifecycle.set_phase(phase, reason)
        if changed or phase == 'IDLE':
            msg = String()
            msg.data = phase
            self._phase_pub.publish(msg)

    def _publish_diagnostics(self) -> None:
        """bridge内部の判定値とgoal段階を/diagnosticsへ1.0s周期で出す。"""
        with self._lock:
            phase = self._lifecycle.phase
            reason = self._lifecycle.phase_reason
            vertices = self._zone_vertices
            received_at = self._zone_received_at
            occupancy_check = self._occupancy_check
            occupied_ratio = self._occupied_ratio
            unknown_ratio = self._unknown_ratio
            occupancy_limit = self._occupancy_limit
            goal_id = self._goal_id
            last_nav_error_code = self._last_nav_error_code
            feedback_received_at = self._feedback_received_at
            remaining_distance = self._remaining_distance
            recoveries = self._recoveries
            pending = self._lifecycle.pending_zone is not None
            failures = self._retry.failures
            retry_limit = self._retry.limit
        status = DiagnosticStatus()
        status.name = 'coverage/bridge'
        status.hardware_id = 'coverage'
        status.level = (
            DiagnosticStatus.ERROR if phase in ('INVALID_ZONE', 'FAILED')
            else DiagnosticStatus.WARN if phase in ('WAITING_NAV_SERVER', 'RETRYING')
            else DiagnosticStatus.OK)
        status.message = f'{phase}: {reason}' if reason else phase
        values = {
            'phase': phase,
            'reason': reason,
            'zone_vertices': vertices,
            'zone_age_wall_sec': (
                f'{time.monotonic() - received_at:.1f}'
                if received_at is not None else 'never'),
            'occupancy_check': occupancy_check,
            'occupied_ratio': (
                f'{occupied_ratio:.4f}' if occupied_ratio is not None else 'unknown'),
            'unknown_ratio': (
                f'{unknown_ratio:.4f}' if unknown_ratio is not None else 'unknown'),
            'max_occupied_ratio': (
                f'{occupancy_limit:.4f}' if occupancy_limit is not None else 'unknown'),
            'goal_id': goal_id or 'none',
            'last_nav_error_code': (
                last_nav_error_code if last_nav_error_code is not None else 'unknown'),
            'feedback_age_wall_sec': (
                f'{time.monotonic() - feedback_received_at:.1f}'
                if feedback_received_at is not None else 'never'),
            'distance_remaining_m': (
                f'{remaining_distance:.2f}'
                if remaining_distance is not None else 'unknown'),
            'number_of_recoveries': recoveries,
            'pending_zone': str(pending).lower(),
            'retry_failures': f'{failures}/{retry_limit}',
        }
        status.values = [KeyValue(key=k, value=str(v)) for k, v in values.items()]
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [status]
        self._diagnostics_pub.publish(msg)

    def _on_map(self, msg: OccupancyGrid) -> None:
        """地図の寸法・原点・占有セルから予約照合用の識別子を生成する。"""
        if not self._publish_map_revision:
            with self._lock:
                self._latest_map = msg
            return
        info = msg.info
        p, q = info.origin.position, info.origin.orientation
        digest = hashlib.sha256(msg.header.frame_id.encode())
        digest.update(struct.pack('<IIf7d', info.width, info.height, info.resolution,
                                  p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        digest.update(array('b', msg.data).tobytes())
        revision = digest.hexdigest()
        with self._lock:
            changed = revision != self._map_revision
            self._latest_map = msg
            self._map_revision = revision
        if changed:
            self._map_revision_pub.publish(String(data=revision))
            if self._scheduled_goal:
                self._scheduled_allowed_until = 0.0
                self._require_scheduled_cancel('map changed during scheduled goal')
                self._check_schedule_permission()

    def _on_schedule_permission(self, message: Bool) -> None:
        """機体側の実行許可を受け取り、2.0 sで失効させる。"""
        now = time.monotonic()
        if self._scheduled_goal and (not message.data or now >= self._scheduled_allowed_until):
            self._require_scheduled_cancel('scheduled start permission expired')
        self._scheduled_allowed_until = now + 2.0 if message.data else 0.0
        self._check_schedule_permission()

    def _require_scheduled_cancel(self, reason: str) -> None:
        """受理応答待ちの間も、対象ゴールが終了するまで取消理由を保持する。"""
        if not self._scheduled_cancel_reason:
            self._scheduled_cancel_reason = reason
            self._set_phase('CANCELING', reason)

    def _check_schedule_permission(self) -> None:
        """実行許可を監視し、予約ゴールの取消応答と終了状態を処理する。"""
        if not self._scheduled_goal:
            return
        now = time.monotonic()
        if now >= self._scheduled_allowed_until:
            self._require_scheduled_cancel('scheduled start permission expired')
        if self._goal_handle is None:
            return
        self._poll_scheduled_result(now)
        if self._scheduled_goal and self._scheduled_cancel_reason:
            self._poll_scheduled_cancel(now)

    def _poll_scheduled_cancel(self, now: float) -> None:
        """対象ゴールの取消受付を確認し、拒否・応答途絶時は再送する。"""
        if self._scheduled_cancel_confirmed:
            return
        future = self._scheduled_cancel_future
        if future is not None and future.done():
            self._scheduled_cancel_future = None
            try:
                response = future.result()
                if any(goal.goal_id == self._goal_handle.goal_id for goal in response.goals_canceling):
                    self._scheduled_cancel_confirmed = True
                    return
                self.get_logger().warning(f'予約ゴールの取消が受理されませんでした: {response.return_code}')
            except Exception as exc:
                self.get_logger().warning(f'予約ゴールの取消応答を取得できませんでした: {exc}')
        if now < self._scheduled_cancel_retry_at:
            return
        if self._scheduled_cancel_future is not None:
            self._scheduled_cancel_future.cancel()
            self._scheduled_cancel_future = None
            self.get_logger().warning('予約ゴールの取消応答が期限内に届きませんでした')
        self._scheduled_cancel_retry_at = now + SCHEDULE_ACTION_RETRY_SEC
        try:
            self._scheduled_cancel_future = self._goal_handle.cancel_goal_async()
        except Exception as exc:
            self.get_logger().warning(f'予約ゴールの取消要求を送信できませんでした: {exc}')

    def _poll_scheduled_result(self, now: float) -> None:
        """対象ゴールの終了を確認する。結果不明の応答や通信エラー時は取得を再試行する。"""
        future = self._scheduled_result_future
        if future is not None and future.done():
            self._scheduled_result_future = None
            try:
                result = future.result()
                if result.status in TERMINAL_GOAL_STATUSES:
                    self._finish_nav_goal(result.status, result.result.error_code)
                    return
                self.get_logger().warning(f'予約ゴールの終了結果が不明です: {result.status}')
            except Exception as exc:
                self.get_logger().warning(f'予約ゴールの終了結果を取得できませんでした: {exc}')
            self._scheduled_result_retry_at = now + SCHEDULE_ACTION_RETRY_SEC
        status = self._goal_handle.status
        if self._scheduled_cancel_reason and status in TERMINAL_GOAL_STATUSES:
            self._finish_nav_goal(status, None)
        elif self._scheduled_result_future is None and now >= self._scheduled_result_retry_at:
            try:
                self._scheduled_result_future = self._goal_handle.get_result_async()
            except Exception as exc:
                self._scheduled_result_retry_at = now + SCHEDULE_ACTION_RETRY_SEC
                self.get_logger().warning(f'予約ゴールの終了結果を要求できませんでした: {exc}')

    def _clear_scheduled_goal(self) -> None:
        """終了・拒否が判明した予約ゴールの状態と未完了の応答待ちを解放する。"""
        for future in (self._scheduled_cancel_future, self._scheduled_result_future):
            if future is not None and not future.done():
                future.cancel()
        self._scheduled_goal = False
        self._scheduled_cancel_reason = ''
        self._scheduled_cancel_future = None
        self._scheduled_cancel_confirmed = False
        self._scheduled_cancel_retry_at = 0.0
        self._scheduled_result_future = None
        self._scheduled_result_retry_at = 0.0
        self._goal_handle = None

    def _start_scheduled(self, request, response):
        """予約の受付可否を既存の走行状態と同じ実行スレッドで判断する。"""
        response.reason = self._scheduled_rejection(request)
        if response.reason:
            return response
        try:
            zone = schedule_zone(request.zone.header.frame_id, [
                (point.x, point.y) for point in request.zone.polygon.points])
            info = self._latest_map.info
            q = info.origin.orientation
            x0, y0 = info.origin.position.x, info.origin.position.y
            if (self._latest_map.header.frame_id != zone.frame_id
                    or len(self._latest_map.data) != info.width * info.height
                    or abs(q.x) + abs(q.y) + abs(q.z) > 1e-6 or abs(abs(q.w) - 1.0) > 1e-6
                    or not all(x0 <= x < x0 + info.width * info.resolution
                               and y0 <= y < y0 + info.height * info.resolution
                               for x, y in zone.points)):
                raise ValueError('scheduled zone lies outside the supported map')
            if (self._zone_blocked_by_static_obstacles(zone)
                    or self._occupancy_check != 'CHECKED' or self._unknown_ratio):
                raise ValueError('scheduled zone failed occupancy check')
        except ValueError as exc:
            self.get_logger().warning(str(exc))
            response.reason = 'invalid_zone'
            return response

        # このノードはSingleThreadedExecutorを使い、判定から送信まで他の受付を挟まない。
        response.reason = self._scheduled_rejection(request)
        if response.reason:
            return response
        self._scheduled_goal = True
        self._scheduled_execution_id = request.execution_id
        try:
            response.accepted = self._try_send(zone)
        except Exception as exc:
            self.get_logger().error(f'予約ゴールの送信に失敗しました: {exc}')
            self._cancel_current_goal()
        if not response.accepted:
            self._clear_scheduled_goal()
            response.reason = 'goal_send_failed'
        return response

    def _scheduled_rejection(self, request) -> str:
        if (not self.get_parameter('enable_scheduled_start').value
                or self.get_parameter('use_sim_time').value
                or time.monotonic() >= self._scheduled_allowed_until):
            return 'start_not_allowed'
        if not request.execution_id or request.execution_id == self._scheduled_execution_id:
            return 'duplicate_request'
        if time.time() >= request.deadline.sec + request.deadline.nanosec / 1e9:
            return 'expired'
        if self._latest_map is None or request.map_revision != self._map_revision:
            return 'map_changed'
        if self._lifecycle.executing or self._lifecycle.pending_zone is not None:
            return 'busy'
        if not self._nav_client.server_is_ready():
            return 'nav_unavailable'
        if self._tf_buffer is None:
            return 'localization_unavailable'
        try:
            pose = self._tf_buffer.lookup_transform(self._default_frame, 'base_footprint', Time())
        except TransformException:
            return 'localization_unavailable'
        age = self.get_clock().now() - Time.from_msg(pose.header.stamp)
        if not 0 <= age.nanoseconds <= 2_000_000_000:
            return 'localization_stale'
        return ''

    def _zone_blocked_by_static_obstacles(self, zone: NormalizedZone) -> bool:
        """ゾーン内占有率が上限超ならTrueを返す。地図未受信時は検証しない。"""
        with self._lock:
            grid = self._latest_map
        if grid is None:
            with self._lock:
                self._occupancy_check = 'NO_MAP'
            self.get_logger().warn(
                '地図未受信のため占有検証を省略します',
                throttle_duration_sec=10.0,
            )
            return False
        info = grid.info
        occ = zone_occupancy(
            info.width, info.height, info.resolution,
            info.origin.position.x, info.origin.position.y,
            grid.data, zone.points,
        )
        if occ.inside_cells == 0:
            with self._lock:
                self._occupancy_check = 'OUTSIDE_MAP'
            self.get_logger().warn('ゾーンが地図範囲外のため占有検証を省略します')
            return False
        limit = self._float_param('max_occupied_ratio', 0.05)
        with self._lock:
            self._occupancy_check = 'CHECKED'
            self._occupied_ratio = occ.occupied_ratio
            self._unknown_ratio = occ.unknown_ratio
            self._occupancy_limit = limit
        self.get_logger().info(
            f'ゾーン内占有率: {occ.occupied_ratio:.3f} '
            f'(unknown: {occ.unknown_ratio:.3f}, 上限: {limit:.3f})'
        )
        return occ.occupied_ratio > limit

    def _on_zone(self, msg: PolygonStamped) -> None:
        """受信ゾーンを検証し、Nav2へ最新の実行要求を送る。"""
        scheduled = self._scheduled_goal
        with self._lock:
            self._zone_received_at = time.monotonic()
            self._zone_vertices = len(msg.polygon.points)
            self._occupancy_check = 'NOT_RUN'
            self._occupied_ratio = None
            self._unknown_ratio = None
            self._occupancy_limit = None
        if not scheduled:
            self._set_phase('ZONE_RECEIVED', 'validating polygon')
        min_vertices = self._int_param('min_vertices', 3)
        try:
            zone = NormalizedZone.from_points(
                frame_id=msg.header.frame_id or self._default_frame,
                points=[(p.x, p.y) for p in msg.polygon.points],
                min_vertices=min_vertices,
            )
        except ValueError as e:
            if not scheduled:
                self._set_phase('INVALID_ZONE', str(e))
                self._publish_state(STATE_FAILED_INVALID_ZONE)
            self.get_logger().error(f'不正なゾーンのため無視します: {e}')
            return
        if self._bool_param('check_map_occupancy', True):
            if self._zone_blocked_by_static_obstacles(zone):
                if not scheduled:
                    self._set_phase('INVALID_ZONE', 'occupied ratio exceeds limit')
                    self._publish_state(STATE_FAILED_INVALID_ZONE)
                self.get_logger().error(
                    'ゾーン内に静的障害物が多いため無視します'
                )
                return
        else:
            with self._lock:
                self._occupancy_check = 'DISABLED'
        if scheduled:
            self._require_scheduled_cancel('manual cleaning requested')
        else:
            self._cancel_current_goal()
        with self._lock:
            self._lifecycle.pending_zone = zone
            self._goal_id = ''
            self._last_nav_error_code = None
            self._feedback_received_at = None
            self._remaining_distance = None
            self._recoveries = 0
        self._sync_retry_params()
        self._retry.reset()
        if scheduled:
            self._check_schedule_permission()
        else:
            self._set_phase('ZONE_READY', 'polygon accepted for goal submission')
            self._try_send(zone)

    def _on_retry_timer(self) -> None:
        """実行中要求がなく再試行時刻を過ぎた場合、保留ゾーンを再送する。"""
        with self._lock:
            pending = self._lifecycle.pending_zone
            executing = self._lifecycle.executing
        self._sync_retry_params()
        if pending is not None and not executing and self._retry.ready(time.monotonic()):
            self._try_send(pending)

    def _make_goal(self, zone: NormalizedZone) -> NavigateCompleteCoverage.Goal:
        """正規化済みゾーンからCoverageNavigatorのgoalを組み立てる。"""
        goal = NavigateCompleteCoverage.Goal()
        goal.frame_id = zone.frame_id
        poly = Polygon()
        for x, y in zone.points:
            pt = Point32()
            pt.x, pt.y = x, y
            pt.z = 0.0
            poly.points.append(pt)
        # Fields2Coverは閉路(始点==終点)を要求するため、始点を末尾へ追加する。
        # 未閉形のまま送るとcoverage_serverがINVALID_COORDS(803)で破棄する。
        if zone.points:
            pt = Point32()
            pt.x, pt.y = zone.points[0][0], zone.points[0][1]
            pt.z = 0.0
            poly.points.append(pt)
        goal.polygons.append(poly)
        if self._behavior_tree:
            goal.behavior_tree = self._behavior_tree
        return goal

    def _cancel_current_goal(self) -> None:
        """現在のgoalを無効化し、受理済みならNav2へcancelを要求する。"""
        with self._lock:
            self._lifecycle.invalidate_goal()
            handle = self._goal_handle
            self._goal_handle = None
        if handle is not None:
            try:
                handle.cancel_goal_async()
                self.get_logger().info('実行中ゴールをキャンセルしました')
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'ゴールキャンセル失敗: {e}')

    def _try_send(self, zone: NormalizedZone) -> bool:
        """action serverを確認し、ゾーンgoalを非同期で送信する。

        要求送信時はTrueを返す。手動要求はサーバ不在時に1.0 s周期で再確認する。
        """
        if not self._nav_client.wait_for_server(timeout_sec=0.0):
            self.get_logger().warn(
                f'{self._action_name}サーバ不在のため再試行します',
                throttle_duration_sec=10.0,
            )
            self._publish_state(STATE_WAITING_NAV_SERVER)
            self._set_phase('WAITING_NAV_SERVER', 'action server unavailable')
            return False
        with self._lock:
            gen = self._lifecycle.request_goal()
            self._goal_handle = None
            self._goal_id = ''
            self._last_nav_error_code = None
            self._feedback_received_at = None
            self._remaining_distance = None
            self._recoveries = 0
        self._set_phase('GOAL_REQUESTED', 'waiting for action response')
        send_future = self._nav_client.send_goal_async(
            self._make_goal(zone),
            feedback_callback=functools.partial(self._on_feedback, gen),
        )
        send_future.add_done_callback(functools.partial(self._on_goal_response, gen))
        return True

    def _stale(self, gen: int) -> bool:
        """指定世代が最新でなく、結果を破棄すべきならTrueを返す。"""
        with self._lock:
            return not self._lifecycle.is_current(gen)

    def _on_feedback(self, gen: int, msg) -> None:
        """最新goalの残距離とリカバリ回数を記録する。"""
        if self._stale(gen):
            return
        remaining = msg.feedback.distance_remaining
        with self._lock:
            self._feedback_received_at = time.monotonic()
            self._remaining_distance = remaining
            self._recoveries = msg.feedback.number_of_recoveries
        self.get_logger().info(
            f'清掃中: 残り約{remaining:.1f}m '
            f'(recoveries={msg.feedback.number_of_recoveries})',
            throttle_duration_sec=10.0,
        )

    def _on_goal_response(self, gen: int, future) -> None:
        """goal受理結果を処理し、受理時は結果コールバックを登録する。"""
        try:
            handle = future.result()
        except Exception as e:  # noqa: BLE001
            if self._stale(gen):
                return
            self.get_logger().error(f'ゴール送信エラー: {e}')
            with self._lock:
                self._lifecycle.executing = False
            self._register_setback(
                goal_rejected=False, reason=f'goal send error: {e}')
            return
        if self._stale(gen):
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            return
        if handle is None or not handle.accepted:
            with self._lock:
                self._lifecycle.executing = False
            self._register_setback(goal_rejected=True)
            return
        with self._lock:
            self._goal_handle = handle
            self._goal_id = bytes(handle.goal_id.uuid).hex()
        if not self._scheduled_cancel_reason:
            self._set_phase('GOAL_ACCEPTED', 'Nav2 action accepted')
        if self._scheduled_goal:
            self._check_schedule_permission()
            return
        result_future = handle.get_result_async()
        result_future.add_done_callback(functools.partial(self._on_nav_result, gen))

    def _register_setback(self, goal_rejected: bool, reason: str = '') -> None:
        """拒否・実行失敗を計数し、上限到達で諦めてterminal状態を通知する。

        受理時のリセットは行わない。受理後に失敗が続けば上限で諦める。
        """
        if self._scheduled_goal:
            self._clear_scheduled_goal()
            self._set_phase('FAILED', reason or 'scheduled goal rejected')
            self._publish_state(STATE_FAILED_REJECTED if goal_rejected else STATE_FAILED)
            return
        self._sync_retry_params()
        give_up = self._retry.record_failure(time.monotonic())
        detail = reason or (
            'Nav2 rejected goal' if goal_rejected else 'Nav2 execution failed')
        if give_up:
            with self._lock:
                self._lifecycle.pending_zone = None
            self._set_phase('FAILED', detail)
        else:
            self._set_phase('RETRYING', detail)
        if goal_rejected:
            count, limit = self._retry.failures, self._retry.limit
            if give_up:
                self.get_logger().error(
                    f'Nav2にゴールを{count}回拒否されました。諦めます。'
                    '初期位置(2D Pose Estimate)・lifecycle(bt_navigator active)・'
                    'TF(map->base_footprint)を確認してください。'
                )
                self._publish_state(STATE_FAILED_REJECTED)
                return
            self.get_logger().warn(
                f'Nav2にゴールを拒否されました({count}/{limit})。'
                f'{self._retry.backoff_sec:.0f}s後に再送します。',
                throttle_duration_sec=10.0,
            )
            self._publish_state(self._retry.state_text())
            return
        if give_up:
            self.get_logger().error(
                f'Nav2実行が{self._retry.failures}回失敗しました。諦めます。'
            )
            self._publish_state(STATE_FAILED)
            return
        self.get_logger().warn(
            f'Nav2実行が失敗しました({self._retry.state_text()})。'
            f'{self._retry.backoff_sec:.0f}s後に再送します。',
            throttle_duration_sec=10.0,
        )
        self._publish_state(self._retry.state_text())

    def _on_nav_result(self, gen: int, future) -> None:
        """最新goalの終了状態をDONE、CANCELED、失敗として通知する。"""
        if self._stale(gen):
            return
        with self._lock:
            self._lifecycle.executing = False
        try:
            action_result = future.result()
            status = action_result.status
            error_code = action_result.result.error_code
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Nav2実行エラー: {e}')
            self._register_setback(
                goal_rejected=False, reason=f'Nav2 result error: {e}')
            return
        self._finish_nav_goal(status, error_code)

    def _finish_nav_goal(self, status: int, error_code: int | None) -> None:
        """Nav2の終了を反映し、予約中に受け取った手動範囲は送信待ちに残す。"""
        with self._lock:
            self._last_nav_error_code = error_code
            pending = self._lifecycle.pending_zone
            phase = self._lifecycle.finish(
                status == GoalStatus.STATUS_SUCCEEDED,
                status == GoalStatus.STATUS_CANCELED)
            if self._scheduled_goal:
                self._lifecycle.pending_zone = pending
        if self._scheduled_goal and phase in ('DONE', 'CANCELED'):
            self._clear_scheduled_goal()
        if phase == 'DONE':
            self._set_phase('DONE', 'Nav2 action succeeded')
            self.get_logger().info('清掃完了(DONE)')
            self._publish_state(STATE_DONE)
            self._retry.reset()
        elif phase == 'CANCELED':
            self._set_phase('CANCELED', 'Nav2 action canceled')
            self.get_logger().info('清掃キャンセル(CANCELED)')
            with self._lock:
                self._goal_handle = None
            self._publish_state(STATE_CANCELED)
        else:
            self.get_logger().error(
                f'清掃失敗(status={status}, error_code={error_code})')
            self._register_setback(
                goal_rejected=False,
                reason=f'Nav2 action status={status}, error_code={error_code}')


def main(args=None) -> None:
    """coverage_bridgeを初期化し、ROS 2イベントを処理する。"""
    rclpy.init(args=args)
    node = CoverageBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
