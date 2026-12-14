"""週次予約の時刻判定と、ロボット側のSQLite保存を管理する。"""

from datetime import datetime, time, timedelta
import json
from pathlib import Path
import sqlite3
from zoneinfo import ZoneInfo


def next_occurrence(schedule, after: datetime, *, inclusive=False) -> datetime:
    """タイムゾーン付きの基準時刻から、予定された最初の日時を返す。

    同じ地方時が2回ある日は先に到達する時刻を使い、存在しない地方時は見送る。
    """
    zone = ZoneInfo(schedule['timezone'])
    day = after.astimezone(zone).date()
    hour, minute = map(int, schedule['time'].split(':'))
    for offset in range(15):
        candidate_day = day + timedelta(days=offset)
        if candidate_day.isoweekday() not in schedule['weekdays']:
            continue
        candidate = datetime.combine(candidate_day, time(hour, minute), zone)
        instant = candidate.timestamp()
        if datetime.fromtimestamp(instant, zone).replace(tzinfo=None) != candidate.replace(tzinfo=None):
            continue
        if instant > after.timestamp() or (inclusive and instant == after.timestamp()):
            return candidate
    raise ValueError('no scheduled weekday')


def upcoming_days(schedule, first_run: datetime) -> list[int]:
    """次回予定から7日間の実行日を、予約の地方日付からの日数 [日] で返す。

    first_runはnext_occurrenceが返す予定。時刻が存在しない日は除外する。
    """
    first_day = first_run.date()
    days = [0]
    current = first_run
    while True:
        current = next_occurrence(schedule, current)
        offset = (current.date() - first_day).days
        if offset >= 7:
            return days
        days.append(offset)


class ScheduleStore:
    """予約IDごとの更新番号、実行済み時刻をSQLiteに永続化する。"""

    def __init__(self, path: str):
        """DBを開き、保存先へアクセスできない場合はSQLite例外を送出する。"""
        path = Path(path).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True)
        self._db = sqlite3.connect(path)
        with self._db:
            self._db.execute('BEGIN IMMEDIATE')
            self._db.execute(
                'CREATE TABLE IF NOT EXISTS schedules ('
                'id TEXT PRIMARY KEY, revision INTEGER NOT NULL, '
                'data TEXT, last_due INTEGER NOT NULL, last_result TEXT NOT NULL)')
            if self._db.execute("SELECT name FROM sqlite_master WHERE type='table' "
                                "AND name='schedule'").fetchone():
                self._db.execute(
                    "INSERT INTO schedules SELECT 'legacy', revision, data, last_due, "
                    "last_result FROM schedule WHERE data IS NOT NULL")
                self._db.execute('ALTER TABLE schedule RENAME TO schedule_backup')

    def rows(self):
        """ID順に更新番号、予約（削除時None）、最終時刻 [Unix s]、結果を返す。"""
        return {key: (rev, json.loads(data) if data else None, due, result)
                for key, rev, data, due, result in self._db.execute(
                    'SELECT id, revision, data, last_due, last_result FROM schedules ORDER BY id')}

    def replace(self, key, expected, revision, schedule):
        """更新元が一致した時だけ保存する。削除済みIDの再利用と33件目を拒否する。"""
        if not 1 <= len(key) <= 64 or not 0 <= expected < revision < 2**63:
            raise ValueError('invalid schedule id or revision')
        data = json.dumps(schedule) if schedule is not None else None
        with self._db:
            self._db.execute('BEGIN IMMEDIATE')
            if expected == 0:
                if self._db.execute("SELECT 1 FROM schedules WHERE id = ?", (key,)).fetchone():
                    return False
                if self._db.execute('SELECT count(*) FROM schedules').fetchone()[0] >= 32:
                    raise ValueError('schedule capacity reached')
                return self._db.execute(
                    "INSERT OR IGNORE INTO schedules VALUES (?, ?, ?, 0, '')",
                    (key, revision, data)).rowcount == 1
            return self._db.execute(
                'UPDATE schedules SET revision = ?, data = ? '
                'WHERE id = ? AND revision = ? AND data IS NOT NULL',
                (revision, data, key, expected)).rowcount == 1

    def claim(self, key, revision, due, result):
        """開始要求の前に予定時刻 [Unix s] を記録し、重複時はFalseを返す。"""
        with self._db:
            return self._db.execute(
                'UPDATE schedules SET last_due = ?, last_result = ? '
                'WHERE id = ? AND revision = ? AND last_due < ? AND data IS NOT NULL',
                (due, result, key, revision, due)).rowcount == 1

    def record(self, key, due, result):
        """対象IDの最終予定時刻 [Unix s] に一致する場合だけ受付結果を更新する。"""
        with self._db:
            self._db.execute('UPDATE schedules SET last_result = ? WHERE id = ? AND last_due = ?',
                             (result, key, due))

    def close(self) -> None:
        """DB接続を閉じる。"""
        self._db.close()


def schedule_zone(frame_id, points):
    """予約範囲を検証し、重複や交差がある場合はValueErrorを送出する。

    座標系はmap、頂点は閉路終点を除いて3〜64個、座標は±1000 m以内とする。
    """
    from coverage.zone_field import NormalizedZone

    if frame_id != 'map' or not 3 <= len(points) <= 65:
        raise ValueError('invalid scheduled zone frame or vertex count')
    zone = NormalizedZone.from_points(frame_id, points)
    pts = zone.points
    if (len(pts) > 64 or len(set(pts)) != len(pts)
            or any(abs(v) > 1000.0 for point in pts for v in point)):
        raise ValueError('invalid scheduled zone vertices')
    edges = list(zip(pts, pts[1:] + pts[:1]))
    if abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in edges)) < 0.0002:
        raise ValueError('scheduled zone area is below 0.0001 m²')

    def side(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    for i, (a, b) in enumerate(edges):
        for j in range(i + 2, len(edges)):
            if i == 0 and j == len(edges) - 1:
                continue
            c, d = edges[j]
            overlap = all(
                max(min(a[k], b[k]), min(c[k], d[k])) <= min(max(a[k], b[k]), max(c[k], d[k]))
                for k in (0, 1))
            if overlap and side(a, b, c) * side(a, b, d) <= 0 and side(c, d, a) * side(c, d, b) <= 0:
                raise ValueError('scheduled zone intersects itself')
    return zone
