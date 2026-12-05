"""清掃要求の世代・実行状態・完了分類をROS非依存で管理する。

通信ハンドル、時計、ロック、状態配信は呼出側が管理する。
複数コールバックから利用する場合は、呼出側で同じロックを保持する。
"""

from dataclasses import dataclass

from coverage.zone_field import NormalizedZone


@dataclass
class CoverageState:
    """最新清掃範囲とゴール世代を保持する。機器・ROS通信にはアクセスしない。"""

    pending_zone: NormalizedZone | None = None
    executing: bool = False
    generation: int = 0
    phase: str = 'IDLE'
    phase_reason: str = 'waiting for cleaning_zone'

    def invalidate_goal(self) -> None:
        """現世代を無効にし、実行中状態を解除する。保留範囲は保持する。"""
        self.generation += 1
        self.executing = False

    def request_goal(self) -> int:
        """新しい要求を実行中にし、応答照合に使う世代番号を返す。"""
        self.generation += 1
        self.executing = True
        return self.generation

    def is_current(self, generation: int) -> bool:
        """応答の世代番号が現在の要求と一致する場合にTrueを返す。"""
        return generation == self.generation

    def set_phase(self, phase: str, reason: str) -> bool:
        """処理段階・理由を保存し、段階が変わった場合にTrueを返す。"""
        changed = phase != self.phase
        self.phase = phase
        self.phase_reason = reason
        return changed

    def finish(self, succeeded: bool, canceled: bool) -> str:
        """終了結果をDONE/CANCELED/FAILEDへ分類する。

        成功・取消では保留範囲を破棄する。失敗では再試行のため保持する。
        両方Trueの場合は成功を優先する。処理段階の配信は呼出側が行う。
        """
        self.executing = False
        if succeeded or canceled:
            self.pending_zone = None
        return 'DONE' if succeeded else 'CANCELED' if canceled else 'FAILED'
