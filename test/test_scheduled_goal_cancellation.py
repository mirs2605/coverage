"""予約ゴールの許可失効、取消応答、終了確認をダミーのNav2で検証する。"""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('opennav_coverage_msgs.action')
pytest.importorskip('mirs_msgs.srv')

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point32, PolygonStamped
from mirs_msgs.srv import StartScheduledCleaning
from nav_msgs.msg import OccupancyGrid
from rclpy.task import Future
from std_msgs.msg import Bool

from coverage import coverage_bridge
from coverage.coverage_bridge import CoverageBridge


class Goal:
    """取消と結果の非同期応答を、テストで順に返せるNav2ゴール。"""

    def __init__(self):
        self.goal_id = SimpleNamespace(uuid=bytes(range(16)))
        self.accepted = True
        self.status = GoalStatus.STATUS_EXECUTING
        self.cancel_requests = []
        self.result = Future()

    def cancel_goal_async(self):
        """応答待ちの取消要求を追加する。"""
        future = Future()
        self.cancel_requests.append(future)
        return future

    def get_result_async(self):
        """テストで完了させる結果のFutureを返す。"""
        return self.result


@pytest.fixture
def scheduled(monkeypatch):
    """ゴール受理待ちのノードと進められる時計を用意する。"""
    rclpy.init(args=[])
    node = CoverageBridge()
    clock = SimpleNamespace(now=10.0)
    monkeypatch.setattr(coverage_bridge, 'time', SimpleNamespace(monotonic=lambda: clock.now))
    node._scheduled_goal = True
    node._scheduled_allowed_until = 12.0
    generation = node._lifecycle.request_goal()
    try:
        yield node, clock, generation
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def _accept(node, generation):
    goal = Goal()
    future = Future()
    future.set_result(goal)
    node._on_goal_response(generation, future)
    return goal


@pytest.mark.parametrize('loss', ['revoked', 'expired', 'map_changed'])
def test_late_acceptance_is_cancelled_even_after_permission_recovers(scheduled, loss):
    node, clock, generation = scheduled
    if loss == 'revoked':
        node._on_schedule_permission(Bool(data=False))
    elif loss == 'expired':
        # 失効を検出するタイマーが動くより先に次の許可が届く。
        clock.now = 12.1
    else:
        node._publish_map_revision = True
        node._map_revision_pub = Mock()
        node._on_map(OccupancyGrid())
    node._on_schedule_permission(Bool(data=True))
    assert node._goal_handle is None
    assert node._lifecycle.phase == 'CANCELING'

    goal = _accept(node, generation)
    assert len(goal.cancel_requests) == 1
    assert node._lifecycle.phase == 'CANCELING'


def test_cancel_rejection_retries_and_success_waits_for_goal_result(scheduled):
    node, clock, generation = scheduled
    goal = _accept(node, generation)
    node._on_schedule_permission(Bool(data=False))
    goal.cancel_requests[0].set_result(SimpleNamespace(goals_canceling=[], return_code=1))
    node._check_schedule_permission()
    assert len(goal.cancel_requests) == 1
    assert not node._scheduled_cancel_confirmed

    clock.now += coverage_bridge.SCHEDULE_ACTION_RETRY_SEC
    node._check_schedule_permission()
    goal.cancel_requests[-1].set_result(SimpleNamespace(
        goals_canceling=[SimpleNamespace(goal_id=goal.goal_id)], return_code=0))
    node._check_schedule_permission()
    clock.now += coverage_bridge.SCHEDULE_ACTION_RETRY_SEC
    node._check_schedule_permission()
    assert len(goal.cancel_requests) == 2
    assert node._scheduled_cancel_confirmed
    assert node._lifecycle.executing

    goal.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_CANCELED, result=SimpleNamespace(error_code=0)))
    node._check_schedule_permission()
    assert node._lifecycle.phase == 'CANCELED'
    assert not node._lifecycle.executing
    assert node._goal_handle is None


def test_cancel_response_timeout_retries_until_terminal_status(scheduled):
    node, clock, generation = scheduled
    goal = _accept(node, generation)
    node._on_schedule_permission(Bool(data=False))
    clock.now += coverage_bridge.SCHEDULE_ACTION_RETRY_SEC
    node._check_schedule_permission()
    first, second = goal.cancel_requests
    assert first.cancelled()
    assert not second.done()
    assert node._lifecycle.executing

    goal.status = GoalStatus.STATUS_ABORTED
    node._check_schedule_permission()
    assert second.cancelled()
    assert goal.result.cancelled()
    assert node._lifecycle.phase == 'FAILED'
    assert not node._lifecycle.executing


def test_manual_zone_waits_for_scheduled_goal_to_finish(scheduled, monkeypatch):
    node, _, generation = scheduled
    goal = _accept(node, generation)
    send = Mock()
    monkeypatch.setattr(node, '_try_send', send)
    zone = PolygonStamped()
    zone.header.frame_id = 'map'
    zone.polygon.points = [
        Point32(x=0.0, y=0.0), Point32(x=1.0, y=0.0), Point32(x=1.0, y=1.0)]
    node._on_zone(zone)
    assert len(goal.cancel_requests) == 1
    node._on_retry_timer()
    send.assert_not_called()

    goal.status = GoalStatus.STATUS_CANCELED
    node._check_schedule_permission()
    node._on_retry_timer()
    send.assert_called_once_with(node._lifecycle.pending_zone)
    assert node._lifecycle.pending_zone is not None
