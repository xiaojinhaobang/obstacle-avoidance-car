"""Task coordination for a stopped-and-replanned obstacle bypass.

This module only decides transitions. The caller owns ROS actions, fresh sensor
data, the velocity output, and physical stop confirmation.
"""
from enum import Enum, auto


class Phase(Enum):
    APPROACH = auto()
    STOPPING = auto()
    REPLAN = auto()
    ALIGN = auto()
    ALIGN_STOPPING = auto()
    CHECK_CLEARANCE = auto()
    REPLAN_ALIGNED = auto()
    TRACK = auto()
    FINAL_STOPPING = auto()
    SUCCEEDED = auto()
    ABORTED = auto()


class ContinuousBypass:
    def __init__(self):
        self.phase = Phase.APPROACH
        self.reason = None
        self.path = None
        self.goal = None
        self.stop_generation = 0

    def begin(self, goal):
        if self.goal is not None or goal is None:
            raise RuntimeError('A single concrete goal is required')
        self.goal = goal

    def obstacle_detected(self):
        if self.phase is not Phase.APPROACH or self.goal is None:
            raise RuntimeError('Obstacle transition requires an active approach')
        self.phase = Phase.STOPPING
        self.stop_generation += 1

    def stopped(self, *, zero_encoder, permit_expired, disabled, command_source_isolated):
        if self.phase not in (Phase.STOPPING, Phase.ALIGN_STOPPING, Phase.FINAL_STOPPING):
            raise RuntimeError('Unexpected stop confirmation')
        if not all((zero_encoder, permit_expired, disabled, command_source_isolated)):
            self.abort('stop_not_confirmed')
            return
        if self.phase is Phase.STOPPING:
            self.phase = Phase.REPLAN
        elif self.phase is Phase.ALIGN_STOPPING:
            self.phase = Phase.CHECK_CLEARANCE
        else:
            self.phase = Phase.SUCCEEDED

    def planned(self, *, path, map_fresh, scan_fresh, tf_fresh, path_valid, goal_matches):
        if self.phase not in (Phase.REPLAN, Phase.REPLAN_ALIGNED):
            raise RuntimeError('Planning result outside replan phase')
        if not path or not all((map_fresh, scan_fresh, tf_fresh, path_valid, goal_matches)):
            self.abort('replan_failed')
            return
        self.path = path
        self.phase = Phase.ALIGN if self.phase is Phase.REPLAN else Phase.TRACK

    def aligned(self):
        if self.phase is not Phase.ALIGN:
            raise RuntimeError('Alignment result outside alignment phase')
        self.phase = Phase.ALIGN_STOPPING
        self.stop_generation += 1

    def clearance_checked(self, *, fresh_after_stop, forward_clear, turn_clear, tf_fresh,
                          replan_aligned=False):
        if self.phase is not Phase.CHECK_CLEARANCE:
            raise RuntimeError('Clearance result outside clearance phase')
        if not all((fresh_after_stop, forward_clear, turn_clear, tf_fresh)):
            self.abort('post_turn_clearance_failed')
            return
        if replan_aligned:
            self.path = None
            self.phase = Phase.REPLAN_ALIGNED
        else:
            self.phase = Phase.TRACK

    def arrived(self, *, goal_matches, controller_succeeded):
        if self.phase is not Phase.TRACK:
            raise RuntimeError('Arrival result outside tracking phase')
        if not goal_matches or not controller_succeeded:
            self.abort('tracking_failed')
            return
        self.phase = Phase.FINAL_STOPPING
        self.stop_generation += 1

    def abort(self, reason):
        if self.phase is Phase.SUCCEEDED:
            raise RuntimeError('Completed task cannot be aborted')
        if self.phase is not Phase.ABORTED:
            self.reason = reason
            self.phase = Phase.ABORTED
