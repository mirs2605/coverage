"""週次予約を保存し、期限付きの走行受付をcoverage_bridgeへ要求する。"""

from datetime import datetime, timezone
import sqlite3
import time
from zoneinfo import ZoneInfo, ZoneInfoNotFoundError

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point32
from mirs_msgs.msg import CleaningSchedule
from mirs_msgs.srv import ManageCleaningSchedule, StartScheduledCleaning
import rclpy
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from coverage.cleaning_schedule import ScheduleStore, next_occurrence, schedule_zone, upcoming_days


def _serialize(schedule):
    """ROS予約から検証済みの保存用辞書を作る。"""
    if schedule.hour > 23 or schedule.minute > 59:
        raise ValueError('invalid start time')
    if not schedule.weekdays or not all(1 <= day <= 7 for day in schedule.weekdays):
        raise ValueError('invalid weekday')
    ZoneInfo(schedule.timezone)
    zone = schedule_zone(schedule.zone.header.frame_id, [
        (point.x, point.y) for point in schedule.zone.polygon.points])
    return {
        'enabled': schedule.enabled,
        'time': f'{schedule.hour:02d}:{schedule.minute:02d}',
        'weekdays': sorted(set(schedule.weekdays)),
        'timezone': schedule.timezone,
        'map_revision': schedule.map_revision,
        'frame_id': zone.frame_id,
        'points': zone.points,
    }


def _deserialize(data):
    """保存用辞書から時刻・曜日・範囲 [m] をROS予約へ戻す。"""
    hour, minute = map(int, data['time'].split(':'))
    schedule = CleaningSchedule(enabled=data.get('enabled', True), hour=hour, minute=minute, weekdays=data['weekdays'],
                                timezone=data['timezone'], map_revision=data['map_revision'])
    schedule.zone.header.frame_id = data['frame_id']
    schedule.zone.polygon.points = [Point32(x=x, y=y) for x, y in data['points']]
    return schedule


class CleaningScheduler(Node):
    """予約の正本を保持し、PCの実時計で週次の開始時刻を判定する。"""

    def __init__(self):
        """DB、予約変更サービス、地図識別子の購読と1.0 sのタイマーを初期化する。"""
        super().__init__('cleaning_scheduler')
        self.declare_parameter('database_path', '~/.local/share/mirs/cleaning_schedule.sqlite3')
        self.declare_parameter('timezone', 'Asia/Tokyo')
        self.declare_parameter('start_scheduled', False)
        self._timezone = self.get_parameter('timezone').value
        ZoneInfo(self._timezone)
        self._store = ScheduleStore(self.get_parameter('database_path').value)
        self._map_revision = ''
        self._next = {}
        self._pending_start = None
        self._reload_timer()
        self._coverage = self.create_client(StartScheduledCleaning, 'coverage/start_scheduled')
        self.create_service(ManageCleaningSchedule, 'cleaning_schedule/manage', self._manage)
        self.create_subscription(
            String, 'coverage/map_revision', self._on_map, QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_map(self, message):
        self._map_revision = message.data

    def _reload_timer(self):
        now = datetime.now(timezone.utc)
        timers = {}
        for key, (revision, data, _, _) in self._store.rows().items():
            if data and data.get('enabled', True):
                previous = self._next.get(key)
                timers[key] = (previous if previous and previous[0] == revision else
                               (revision, data, next_occurrence(data, now)))
        self._next = timers

    def _manage(self, request, response):
        """ID順の1行を取得するか、指定IDの更新番号を照合して変更する。"""
        req = ManageCleaningSchedule.Request
        res = ManageCleaningSchedule.Response
        key = request.schedule.id
        try:
            if request.operation in (req.SET, req.DELETE):
                data = None
                if request.operation == req.SET:
                    request.schedule.timezone = request.schedule.timezone or self._timezone
                    data = _serialize(request.schedule)
                    if not self._map_revision or data['map_revision'] != self._map_revision:
                        raise ValueError('missing or different active map')
                if self._store.replace(key, request.expected_revision, request.new_revision, data):
                    self._reload_timer()
                else:
                    response.status = res.CONFLICT
            elif request.operation != req.GET:
                raise ValueError('invalid operation')
            rows = self._store.rows()
            response.count = len(rows)
            response.map_revision = self._map_revision
            if request.operation == req.GET:
                if not rows and request.index == 0:
                    return response
                if request.index >= len(rows):
                    raise ValueError('invalid schedule index')
                key = list(rows)[request.index]
            if key in rows:
                response.revision, data, _, response.last_result = rows[key]
                response.exists = data is not None
                if data:
                    response.schedule = _deserialize(data)
                response.schedule.id = key
                if key in self._next and data['map_revision'] == self._map_revision:
                    first_run = self._next[key][2]
                    response.next_run = first_run.isoformat()
                    response.upcoming_days = upcoming_days(data, first_run)
        except (ValueError, ZoneInfoNotFoundError) as exc:
            self.get_logger().warning(str(exc))
            response.status = res.INVALID
        except sqlite3.Error as exc:
            self.get_logger().error(str(exc))
            response.status = res.UNAVAILABLE
        return response

    def _tick(self):
        """定刻に記録してから開始を依頼し、期限が過ぎた回は見送る。"""
        if self._pending_start is not None:
            pending_key, pending_due, expires, future = self._pending_start
            if not future.done() and time.monotonic() >= expires:
                self._pending_start = None
                self._coverage.remove_pending_request(future)
                self._record_result(pending_key, pending_due, 'response_unknown')
        now = datetime.now(timezone.utc)
        attempted = set()
        for key, (revision, data, due) in self._next.items():
            if now.timestamp() >= due.timestamp():
                self._next[key] = (revision, data, next_occurrence(data, now))
                self._dispatch(key, revision, data, due, now, attempted)

    def _dispatch(self, key, revision, data, due, now, attempted):
        due_sec = int(due.timestamp())
        deadline = due_sec + 5  # 時計補正や停止から復帰した要求の開始猶予 [s]
        reason = (
            'expired' if now.timestamp() >= deadline else
            'disabled' if not self.get_parameter('start_scheduled').value else
            'map_changed' if data['map_revision'] != self._map_revision else
            'busy' if self._pending_start or due_sec in attempted else
            'bridge_unavailable' if not self._coverage.service_is_ready() else
            'request_pending')
        try:
            if not self._store.claim(key, revision, due_sec, f'{due.isoformat()} {reason}'):
                return
        except sqlite3.Error as exc:
            self.get_logger().error(str(exc))
            return
        if reason != 'request_pending':
            return
        attempted.add(due_sec)
        request = StartScheduledCleaning.Request(
            execution_id=f'{key}:{revision}:{due_sec}', map_revision=data['map_revision'],
            deadline=Time(sec=deadline), zone=_deserialize(data).zone)
        try:
            future = self._coverage.call_async(request)
            # 応答が途絶したときも同じ回を再送せず、10.0 sで受付結果不明を記録する。
            self._pending_start = (key, due, time.monotonic() + 10.0, future)
            future.add_done_callback(lambda result: self._on_start_result(key, due, result))
        except Exception as exc:
            self._record_result(key, due, f'request_error: {exc}')

    def _on_start_result(self, key, due, future):
        if self._pending_start is None or self._pending_start[3] is not future:
            return
        self._pending_start = None
        try:
            response = future.result()
            reason = 'accepted' if response.accepted else response.reason
        except Exception as exc:
            reason = f'request_error: {exc}'
        self._record_result(key, due, reason)

    def _record_result(self, key, due, reason):
        try:
            self._store.record(key, int(due.timestamp()), f'{due.isoformat()} {reason}')
        except sqlite3.Error as exc:
            self.get_logger().error(str(exc))

    def destroy_node(self):
        """ROSノードとDB接続を解放する。"""
        self._store.close()
        return super().destroy_node()


def main(args=None):
    """予約管理のROS 2ノードを起動する。"""
    rclpy.init(args=args)
    node = None
    try:
        node = CleaningScheduler()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
