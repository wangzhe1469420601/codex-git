"""Validated board startup metadata; no device access and no motion planning."""
import re
from .kinematics import IDS, MANUAL_BOUNDS

FIRMWARE = 'roarm-servo-console-0.3.9'
REAL_FEEDBACK_FIRMWARE = 'roarm-servo-console-0.3.10'
GROUP_FIRMWARE = 'roarm-servo-console-0.3.11'
REAL_FEEDBACK_FIRMWARES = {REAL_FEEDBACK_FIRMWARE, GROUP_FIRMWARE}
FIRMWARES = {FIRMWARE, *REAL_FEEDBACK_FIRMWARES}
GROUP_POLICY = dict(hold_tolerance_ticks=8, group_near_ticks=24, group_progress_ticks=4,
                    axis_stall_ms=2500, near_stall_max_ms=8000)

POLICY = 'voltage_cycle_full_target-v1'

def metadata(reply):
    if (reply.get('startup_home') is not True or reply.get('startup_home_policy') != POLICY
            or type(reply.get('startup_home_active')) is not bool
            or reply.get('startup_home_phase') not in {'waiting_power','checking_pose','verifying_hold_target',
                'settling_hold','moving_to_saved_pose','complete','stopping','stopped','fault','emergency_released'}):
        raise ValueError('Invalid startup home capabilities or phase')
    if reply.get('build', reply.get('firmware')) == GROUP_FIRMWARE:
        diagnostic = reply.get('startup_diagnostic') or {}
        if any(type(diagnostic.get(k)) is not int or diagnostic[k]!=v for k,v in GROUP_POLICY.items()):
            raise ValueError('Invalid startup group progress thresholds')
    profile = reply.get('startup_home_profile')
    if (not isinstance(profile, dict) or profile.get('valid') is not True
            or profile.get('storage') != 'immutable_app_flash' or profile.get('ids') != list(IDS)
            or profile.get('command_policy') != 'single_full_target'
            or type(profile.get('speed_ticks_s')) is not int or profile['speed_ticks_s'] != 80
            or type(profile.get('acceleration_raw')) is not int or profile['acceleration_raw'] != 5):
        raise ValueError('Invalid startup home profile')
    for key in ('record_sha256','device_profile'):
        if not isinstance(profile.get(key),str) or not re.fullmatch('[0-9a-f]{64}',profile[key]):
            raise ValueError('Invalid startup home profile identity')
    positions = profile.get('positions')
    if not isinstance(positions,list) or len(positions)!=6:
        raise ValueError('Startup home profile requires six targets')
    for ident,value in zip(IDS,positions):
        if type(value) is not int or not MANUAL_BOUNDS[ident][0] <= value <= MANUAL_BOUNDS[ident][1]:
            raise ValueError('Startup home profile exceeds joint bounds')
    if abs(positions[1]+positions[2]-4096)>24:
        raise ValueError('Invalid startup home shoulder pair')
    measured = {m.get('id'): m.get('position_ticks') for m in reply.get('servos', []) if isinstance(m, dict)}
    residuals = None
    if reply.get('feedback_valid') is True and all(type(measured.get(i)) is int for i in IDS):
        residuals = [measured[i]-goal for i,goal in zip(IDS,positions)]
    return dict(supported=True,residuals=residuals,active=reply['startup_home_active'],phase=reply['startup_home_phase'],
                profile=dict(profile),diagnostic=reply.get('startup_diagnostic'),failure=reply.get('startup_home_failure','none'),
                power_mv=reply.get('startup_power_mv'),attempts=reply.get('startup_home_attempts'),
                target_writes=reply.get('startup_target_writes'),stop_writes=reply.get('startup_stop_writes'),
                stop_verified=reply.get('startup_stop_verified') is True)

def display_status(mode, board, reference, known):
    if mode=='simulation':
        return dict(supported=False,simulated=True,active=False,phase='simulation',profile=None,
                    matches_reference=None,message='离线仿真不触发真实上电回位；保存只更新仿真参考记录。')
    if not board:
        return dict(supported=False,simulated=False,active=False,phase='unsupported' if known else 'unknown',
                    profile=None,matches_reference=None,message='当前固件不支持上电回保存姿态。' if known
                    else '尚未读取主板上电回位配置；请做一次只读检查。')
    result=dict(board,simulated=False)
    positions=dict(zip(map(str,IDS),board['profile']['positions']))
    result['matches_reference']=reference.get('positions')==positions if reference else None
    match='与电脑端参考记录一致。' if result['matches_reference'] is True else (
          '与电脑端参考记录不同；下次上电使用下列板端目标。' if reference else '电脑端尚无参考记录。')
    result['message']='板端目标已固化，断电保留；保存电脑端参考不会更新板端目标。'+match
    if board.get('phase')=='fault' and board.get('stop_verified'):
        result['message'] += ' 本次回位未完成。'
        if board.get('stop_writes')==1:
            result['message'] += ' 停止后的连续反馈已确认静止。'
    return result
