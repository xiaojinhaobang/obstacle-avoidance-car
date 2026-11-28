"""One continuous obstacle-stop, replan and follow task.

The adapter is responsible for live ROS operations and hardware stop handling.
All calls are synchronous from the task's perspective. Any exception ends the
task and calls the adapter's stop_and_isolate method before returning.
"""
import time

from continuous_bypass_state import ContinuousBypass, Phase


def run_crossing_trial(adapter, approach_goal, goal, *, replan_after_stop=False,
                       live_replan=False, follow_after_stop=False,
                       person_obstacle=False):
    report = {'passed': False, 'mode': 'crossing-stop-replan' if replan_after_stop
              else 'crossing-stop', 'phase_history': ['APPROACH']}
    phases = report['phase_history']
    if person_obstacle:
        if not hasattr(adapter, 'forward_half_width_m'):
            raise RuntimeError('Adapter lacks forward_half_width_m')
        adapter.forward_half_width_m = .20
    report['forward_half_width_m'] = getattr(adapter, 'forward_half_width_m', None)
    try:
        try:
            report['outcome'] = adapter.approach(approach_goal, crossing_fast=True) if live_replan else adapter.approach(approach_goal)
            report['trigger_mono_s'] = time.monotonic()
        finally:
            if not adapter.motion_isolated:
                phases.append('STOPPING')
                report['stop'] = adapter.stop_and_isolate()
        stop = report.get('stop', {})
        if report.get('outcome') != 'obstacle' or not all(stop.get(key) for key in (
                'zero_encoder', 'permit_expired', 'disabled', 'command_source_isolated')):
            raise RuntimeError('Obstacle stop was not confirmed')
        phases.append('STOPPED')
        if replan_after_stop:
            report['stopped_map_xy_yaw'] = adapter.map_pose()
            phases.append('WAITING_FOR_NEW_SCAN')
            observation = adapter.capture_post_stop_obstacle(forward_limit=.50) if live_replan else adapter.capture_post_stop_obstacle()
            phases.append('REPLANNING')
            if live_replan:
                replan_options = {'planner_id': 'Hybrid15', 'split_inflation': True}
                if follow_after_stop:
                    if person_obstacle:
                        replan_options.update(tracking_margin_m=.04,
                                              allow_observed_contact=False)
                    else:
                        replan_options.update(tracking_margin_m=0.,
                                              allow_observed_contact=True)
                path, report['plan'] = adapter.replan(goal, observation, **replan_options)
                report['path_xy'] = [[p.pose.position.x, p.pose.position.y] for p in path.poses]
                phases.append('ROUTE_READY')
                if follow_after_stop:
                    adapter.prepare_bypass_tracking(
                        omni_stop_m=.20 if person_obstacle else .15)
                    phases.append('FOLLOWING')
                    try:
                        report['tracking'] = adapter.follow_path(path, bypass_trial=True)
                    finally:
                        phases.append('FINAL_STOPPING')
                        report['final_stop'] = adapter.stop_and_isolate()
                    if not all(report['final_stop'].values()) or not all(report['tracking'].values()):
                        raise RuntimeError('Bypass tracking or final stop failed')
                    report['parked_goal'] = adapter.verify_parked_goal(goal)
                    phases.append('ARRIVED')
                report['passed'] = True
                return report
            comparison = report['start_comparison'] = {
                'stop_pose': report['stopped_map_xy_yaw'], 'observation': observation,
                'candidates': []}
            comparison['candidates'] = adapter.plan_frozen_starts(goal, observation, comparison)
            eligible = [candidate for candidate in comparison['candidates'] if 'plan' in candidate]
            if not eligible:
                raise RuntimeError('No candidate passed stopped route comparison')
            selected = min(eligible, key=lambda item: (item['retreat_m'] != 0.,
                                                       item['total_length_m']))
            comparison['selected_retreat_m'] = selected['retreat_m']
            report['plan'] = selected['plan']
            phases.append('ROUTE_READY')
        report['passed'] = True
    except (Exception, KeyboardInterrupt) as error:
        report['fault'] = f'{type(error).__name__}: {error}'
        phases.append('ABORTED')
    return report


def run_early_trial(adapter, goal, *, via=None, long_arc=False):
    """Run one validated direct-follow attempt, with an unconditional stop after tracking."""
    report = {'passed': False, 'mode': 'early-trial', 'fault': None}
    tracking_attempted = False
    try:
        options = {'via': via} if via is not None else {}
        if long_arc:
            options['max_path_m'] = adapter.LONG_ARC_PATH_M
        path, report['plan'] = adapter.prepare_early_bypass(goal, **options)
        tracking_attempted = True
        try:
            tracking_options = {'long_arc': True} if long_arc else {}
            report['tracking'] = adapter.follow_path(path, early_trial=True, **tracking_options)
        finally:
            report['stop'] = adapter.stop_and_isolate()
        if not all(report['stop'].values()):
            raise RuntimeError('Early trial stop was not confirmed')
        if not all(report['tracking'].values()):
            raise RuntimeError('Early trial controller did not reach the validated goal')
        report['parked_goal'] = adapter.verify_parked_goal(goal)
        report['passed'] = True
    except (Exception, KeyboardInterrupt) as error:
        report['fault'] = f'{type(error).__name__}: {error}'
        if tracking_attempted and not all(report.get('stop', {}).get(key) for key in
                                          ('zero_encoder', 'permit_expired', 'disabled',
                                           'command_source_isolated')):
            try:
                report['emergency_stop'] = adapter.stop_and_isolate()
            except Exception as stop_error:
                report['emergency_stop_fault'] = f'{type(stop_error).__name__}: {stop_error}'
    return report


def run_task(adapter, goal, *, replan_aligned=False, verify_parked_goal=None):
    state = ContinuousBypass()
    state.begin(goal)
    report = {'passed': False, 'phase_history': [state.phase.name], 'fault': None}

    def record():
        report['phase_history'].append(state.phase.name)
        if state.phase is Phase.ABORTED:
            raise RuntimeError(state.reason)

    def confirm_stop(*, final=False):
        confirmation = adapter.stop_and_isolate()
        if final and verify_parked_goal is not None and all(confirmation.values()):
            report['parked_goal'] = verify_parked_goal(goal)
        state.stopped(**confirmation)
        record()

    def accept_plan(path, plan):
        state.planned(path=path, map_fresh=plan['map_fresh'], scan_fresh=plan['scan_fresh'],
                      tf_fresh=plan['tf_fresh'], path_valid=plan['path_valid'],
                      goal_matches=plan['goal_matches'])
        record()

    try:
        outcome = adapter.approach(goal)
        if outcome != 'obstacle':
            raise RuntimeError('Approach ended without an obstacle stop')
        state.obstacle_detected()
        record()
        confirm_stop()

        observation = adapter.capture_post_stop_obstacle()
        if replan_aligned:
            path, plan = adapter.plan_alignment(goal, observation)
        else:
            path, plan = adapter.replan(goal, observation)
        report['replan'] = plan
        accept_plan(path, plan)

        if replan_aligned:
            adapter.align_to_path(path, lookahead=.12)
        else:
            adapter.align_to_path(path)
        state.aligned()
        record()
        confirm_stop()
        clearance = adapter.check_post_turn_clearance()
        state.clearance_checked(**clearance, replan_aligned=replan_aligned)
        record()

        if replan_aligned:
            path, report['aligned_replan'] = adapter.replan_after_alignment(goal, observation)
            accept_plan(path, report['aligned_replan'])
        result = adapter.follow_path(state.path)
        state.arrived(goal_matches=result['goal_matches'],
                      controller_succeeded=result['controller_succeeded'])
        record()
        confirm_stop(final=True)
        report['passed'] = state.phase is Phase.SUCCEEDED
    except (Exception, KeyboardInterrupt) as error:
        report['fault'] = f'{type(error).__name__}: {error}'
        if state.phase not in (Phase.ABORTED, Phase.SUCCEEDED):
            state.abort(report['fault'])
            report['phase_history'].append(state.phase.name)
        try:
            report['emergency_stop'] = adapter.stop_and_isolate()
        except Exception as stop_error:
            report['emergency_stop_fault'] = f'{type(stop_error).__name__}: {stop_error}'
    return report
