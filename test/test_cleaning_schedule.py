"""ロボット再起動と時計補正に対する予約データの契約を確認する。"""

from datetime import datetime, timezone

import pytest

from coverage.cleaning_schedule import ScheduleStore, next_occurrence, schedule_zone, upcoming_days


def test_reopen_and_conflicting_updates(tmp_path):
    path = tmp_path / 'schedule.sqlite3'
    store = ScheduleStore(str(path))
    schedule = {'time': '10:00', 'weekdays': [1, 3], 'timezone': 'Asia/Tokyo'}
    assert store.replace("a", 0, 1, schedule)
    assert store.claim("a", 1, 10, 'started')
    store.close()

    store = ScheduleStore(str(path))
    assert store.rows()["a"] == (1, schedule, 10, 'started')
    assert not store.replace("a", 0, 1, None)
    assert not store.claim("a", 1, 10, 'repeated')
    assert not store.claim("a", 1, 9, 'clock moved backwards')
    assert store.replace("a", 1, 2, None)
    assert store.rows()["a"] == (2, None, 10, 'started')
    assert not store.claim("a", 1, 11, 'obsolete reservation')
    store.close()


def test_next_weekday_uses_schedule_timezone():
    schedule = {'time': '08:00', 'weekdays': [1], 'timezone': 'Asia/Tokyo'}
    after = datetime(2026, 12, 6, 23, tzinfo=timezone.utc)
    assert next_occurrence(schedule, after).isoformat() == '2026-12-14T08:00:00+09:00'
    assert next_occurrence(schedule, after, inclusive=True).isoformat() == '2026-12-07T08:00:00+09:00'


def test_daylight_saving_gap_and_overlap():
    schedule = {'time': '02:30', 'weekdays': [7], 'timezone': 'America/New_York'}
    after = datetime(2026, 3, 8, tzinfo=timezone.utc)
    assert next_occurrence(schedule, after).day == 15
    schedule['time'] = '01:30'
    after = datetime(2026, 11, 1, 5, 40, tzinfo=timezone.utc)
    assert next_occurrence(schedule, after).day == 8


def test_upcoming_days_skip_nonexistent_local_time():
    schedule = {'time': '02:30', 'weekdays': [6, 7], 'timezone': 'America/New_York'}
    first = next_occurrence(schedule, datetime(2026, 3, 7, tzinfo=timezone.utc))
    assert first.day == 7
    assert upcoming_days(schedule, first) == [0]
    following = next_occurrence(schedule, first)
    assert upcoming_days(schedule, following) == [0, 1]


def test_schedule_zone_requires_simple_polygon_in_map():
    square = [(0, 0), (1, 0), (1, 1), (0, 1)]
    assert schedule_zone('map', [*square, square[0]]).points == tuple(square)
    with pytest.raises(ValueError):
        schedule_zone('odom', square)
    with pytest.raises(ValueError):
        schedule_zone('map', [(0, 0), (3, 4), (1, 4), (4, 0), (4, 5)])


def test_multi_schedule_capacity_and_tombstones(tmp_path):
    store = ScheduleStore(str(tmp_path / 's.db'))
    for i in range(32):
        assert store.replace(str(i), 0, 1, {'enabled': True})
    with pytest.raises(ValueError):
        store.replace('overflow', 0, 1, {})
    assert store.replace('1', 1, 3, None)
    assert not store.replace('1', 3, 4, {})
    assert not store.replace('2', 0, 5, {})
    assert store.claim('2', 1, 42, 'accepted')
    assert store.claim('3', 1, 42, 'busy')
    store.record('2', 42, 'updated')
    assert store.rows()['3'][3] == 'busy'
    store.close()


def test_single_schedule_migration(tmp_path):
    import sqlite3
    path = str(tmp_path / 's.db')
    with sqlite3.connect(path) as db:
        db.execute('CREATE TABLE schedule (revision, data, last_due, last_result)')
        db.execute("INSERT INTO schedule VALUES (4, '{}', 42, 'busy')")
    for _ in range(2):
        store = ScheduleStore(path)
        assert store.rows() == {'legacy': (4, {}, 42, 'busy')}
        store.close()


def test_scheduler_multi_id_and_conflict(tmp_path):
    pytest.importorskip('rclpy')
    from types import SimpleNamespace
    from unittest.mock import Mock
    from geometry_msgs.msg import Point32
    from mirs_msgs.srv import ManageCleaningSchedule as Manage
    from coverage.cleaning_scheduler import CleaningScheduler

    class Harness:
        _reload_timer = CleaningScheduler._reload_timer
        _dispatch = CleaningScheduler._dispatch
        _store = ScheduleStore(str(tmp_path / 'db'))
        _map_revision = 'a' * 64
        _timezone = 'Asia/Tokyo'
        _next = {}
        _pending_start = None
        _coverage = Mock()
        get_parameter = Mock(return_value=SimpleNamespace(value=True))
        get_logger = Mock()

    node = Harness()

    def send(req):
        return CleaningScheduler._manage(node, req, Manage.Response())

    request = Manage.Request(operation=Manage.Request.SET, new_revision=1)
    schedule = request.schedule
    schedule.map_revision = node._map_revision
    schedule.zone.header.frame_id = 'map'
    schedule.zone.polygon.points = [Point32(), Point32(x=1.), Point32(y=1.)]
    schedule.weekdays = [1, 3]
    for key in ['c', 'b', 'a']:
        schedule.id = key
        schedule.enabled = key != 'c'
        assert send(request).status == Manage.Response.OK
    assert send(request).status == Manage.Response.CONFLICT
    assert list(node._next) == ['a', 'b']
    assert send(Manage.Request(index=1)).schedule.id == 'b'
    now = datetime.now(timezone.utc)
    for key, (rev, data, _) in node._next.items():
        node._next[key] = (rev, data, now)
    CleaningScheduler._tick(node)
    assert node._coverage.call_async.call_count == 1
    assert node._store.rows()['b'][3].endswith('busy')
    node._map_revision = 'b' * 64
    assert not send(Manage.Request()).next_run
    request.expected_revision = 1
    request.new_revision = 2
    assert send(request).status == Manage.Response.INVALID
    request.operation = Manage.Request.DELETE
    assert not send(request).exists
    assert send(Manage.Request()).revision == 2
    node._store.close()
