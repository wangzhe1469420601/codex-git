"""Validated board startup metadata; no device access and no motion planning."""
import re
from .kinematics import IDS, RANGE_FIRMWARE, RANGE_FIRMWARES, SUPPLY_FIRMWARE, POSE_FIRMWARE, JOINT_LIMITS_PROFILE, bounds_for_firmware

FIRMWARE = 'roarm-servo-console-0.3.9'
REAL_FEEDBACK_FIRMWARE = 'roarm-servo-console-0.3.10'
GROUP_FIRMWARE = 'roarm-servo-console-0.3.11'
SNAPSHOT_FIRMWARE = 'roarm-servo-console-0.3.12'
SNAPSHOT_FIRMWARES = {SNAPSHOT_FIRMWARE, *RANGE_FIRMWARES}
REAL_FEEDBACK_FIRMWARES = {REAL_FEEDBACK_FIRMWARE, GROUP_FIRMWARE, *SNAPSHOT_FIRMWARES}
FIRMWARES = {FIRMWARE, *REAL_FEEDBACK_FIRMWARES}
GROUP_POLICY = dict(hold_tolerance_ticks=8, group_near_ticks=24, group_progress_ticks=4,
                    axis_stall_ms=2500, near_stall_max_ms=8000)

POLICY = 'voltage_cycle_full_target-v1'

def metadata(reply):
    if (reply.get('startup_home') is not True or reply.get('startup_home_policy') != ('explicit_only_saved_pose-v1' if reply.get('build',reply.get('firmware'))==POSE_FIRMWARE else POLICY)
            or type(reply.get('startup_home_active')) is not bool
            or reply.get('startup_home_phase') not in {'waiting_power','checking_pose','verifying_hold_target',
                'settling_hold','waiting_confirmation','moving_to_saved_pose','complete','stopping','stopped','fault','emergency_released'}):
        raise ValueError('Invalid startup home capabilities or phase')
    build = reply.get('build', reply.get('firmware'))
    if build in (SUPPLY_FIRMWARE,POSE_FIRMWARE):
        power_diag = reply.get('startup_diagnostic') or {}
        if (reply.get('startup_supply_policy') != 'qualified_power_explicit_hold-v1'
                or type(reply.get('startup_power_qualified')) is not bool
                or type(reply.get('startup_supply_recovery_available')) is not bool
                or type(power_diag.get('fault_power_mv')) is not int
                or not -1 <= power_diag['fault_power_mv'] <= 65535):
            raise ValueError('Invalid qualified supply recovery capability')
    if build in RANGE_FIRMWARES and reply.get('joint_limits_profile') != JOINT_LIMITS_PROFILE:
        raise ValueError('Invalid observed joint limits profile')
    if build in RANGE_FIRMWARES:
        if (reply.get('saved_home_request_policy') != 'explicit_held_full_target-v1'
                or reply.get('startup_trigger') not in ('requested','power_cycle')
                or type(reply.get('saved_home_request_id')) is not int
                or not 0 <= reply['saved_home_request_id'] <= 0xffffffff):
            raise ValueError('Invalid explicit saved home capability')
        previous=reply.get('previous_startup_diagnostic')
        if previous is not None and (not isinstance(previous,dict) or not valid_fault_snapshot(previous)):
            raise ValueError('Invalid retained earlier failure')
    if build in (GROUP_FIRMWARE, *SNAPSHOT_FIRMWARES):
        diagnostic = reply.get('startup_diagnostic') or {}
        if not isinstance(diagnostic, dict) or any(type(diagnostic.get(k)) is not int or diagnostic[k]!=v for k,v in GROUP_POLICY.items()):
            raise ValueError('Invalid startup group progress thresholds')
    if build in SNAPSHOT_FIRMWARES:
        if (type(diagnostic.get('fault_snapshot_version')) is not int or diagnostic['fault_snapshot_version']!=1
                or not valid_fault_snapshot(diagnostic)):
            raise ValueError('Invalid first-fault diagnostic contract')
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
        low, high = bounds_for_firmware(build)[ident]
        if type(value) is not int or not low <= value <= high:
            raise ValueError('Startup home profile exceeds joint bounds')
    if abs(positions[1]+positions[2]-4096)>24:
        raise ValueError('Invalid startup home shoulder pair')
    measured = {m.get('id'): m.get('position_ticks') for m in reply.get('servos', []) if isinstance(m, dict)}
    residuals = None
    if reply.get('feedback_valid') is True and all(type(measured.get(i)) is int for i in IDS):
        residuals = [measured[i]-goal for i,goal in zip(IDS,positions)]
    return dict(supported=True,automatic_saved_home=build!=POSE_FIRMWARE,policy=reply['startup_home_policy'],residuals=residuals,active=reply['startup_home_active'],phase=reply['startup_home_phase'],
                request_supported=build in RANGE_FIRMWARES,request_id=reply.get('saved_home_request_id'),
                trigger=reply.get('startup_trigger','power_cycle'),previous_diagnostic=reply.get('previous_startup_diagnostic'),
                profile=dict(profile),diagnostic=reply.get('startup_diagnostic'),failure=reply.get('startup_home_failure','none'),
                power_mv=reply.get('startup_power_mv'),attempts=reply.get('startup_home_attempts'),
                power_qualified=reply.get('startup_power_qualified'),
                supply_recovery_available=reply.get('startup_supply_recovery_available'),
                target_writes=reply.get('startup_target_writes'),stop_writes=reply.get('startup_stop_writes'),
                stop_verified=reply.get('startup_stop_verified') is True)

HEALTH_FIELDS = {
    'status_error_bits': ('应答状态位','status_error_bits'),
    'mode': ('运行模式','mode_raw'),
    'voltage_low': ('电压低于阈值（0.1 V）','voltage_decivolts'),
    'voltage_high': ('电压高于阈值（0.1 V）','voltage_decivolts'),
    'temperature_high': ('温度达到上限（°C）','temperature_c'),
    'torque_limit': ('扭矩上限寄存器','torque_limit_raw'),
    'torque_value': ('扭矩开关寄存器','torque_enabled_raw'),
    'limit_registers': ('位置限位寄存器',None),
    'position_eeprom_limits': ('实测位置超出舵机限位（tick）','position_ticks'),
    'position_joint_limits': ('实测位置超出关节限位（tick）','position_ticks'),
    'torque_required': ('要求扭矩开启','torque_enabled_raw'),
}

SAMPLE_FIELDS = (
    'id', 'sample_ms', 'position_ticks', 'goal_ticks', 'speed_steps_s', 'moving_raw',
    'goal_speed_ticks_s', 'acceleration_raw', 'status_error_bits', 'mode_raw', 'voltage_decivolts',
    'temperature_c', 'torque_enabled_raw', 'torque_limit_raw', 'min_ticks', 'max_ticks',
    'load_raw_signed', 'current_raw_signed',
)

def valid_fault_snapshot(diag):
    if 'health_check' not in diag or 'fault_sample' not in diag:
        return False
    sample, check = diag['fault_sample'], diag['health_check']
    if sample is None:
        return check is None
    if (not isinstance(sample,dict) or any(type(sample.get(k)) is not int for k in SAMPLE_FIELDS)
            or sample['id'] not in IDS or sample['id'] != diag.get('axis_id')
            or not 0 <= sample['sample_ms'] <= 0xffffffff
            or (check is not None and (not isinstance(check,str) or check not in HEALTH_FIELDS))):
        return False
    if sample['status_error_bits']:
        return (sample.get('first_status_read_address') in (3,9,33,40,56)
                and type(sample.get('first_status_bits')) is int and 0 < sample['first_status_bits'] <= 255
                and sample['first_status_bits'] & sample['status_error_bits'] == sample['first_status_bits'])
    return check != 'status_error_bits'

def health_message(diag):
    if (not isinstance(diag, dict) or diag.get('fault_snapshot_version')!=1
            or not diag.get('failure_phase') or not valid_fault_snapshot(diag)):
        return ''
    sample = diag.get('fault_sample')
    if sample is None:
        return '此次故障缺少可归属到单轴的完整样本。'
    check = diag.get('health_check')
    if not check:
        return ''
    label, key = HEALTH_FIELDS.get(check, (check, None))
    value = sample.get(key) if key else None
    msg = f"首故障 ID {sample['id']} 的检查项为{label}"
    if value is not None:
        msg += f'，当时读数 {value}'
    if check == 'limit_registers':
        msg += f"，当时上下限 {sample['min_ticks']} 至 {sample['max_ticks']} tick"
    if check == 'status_error_bits':
        msg += f"，首次异常应答的读取起始地址 {sample['first_status_read_address']}，状态字节 {sample['first_status_bits']}"
    return msg + f"。该舵机采样时刻为主板启动后 {sample['sample_ms']} ms。"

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
    if board.get('automatic_saved_home') is False:
        match='与电脑端参考记录一致。' if result['matches_reference'] is True else (
              '与电脑端参考记录不同。' if reference else '电脑端尚无参考记录。')
        result['message']='等待显式当前位置保持接管；上电、重新连接及故障后均不自动 HOME。原板端保存姿态保留，仅在明确确认后回位。'+match
    else:
        result['message']='板端目标已固化，断电保留；保存电脑端参考不会更新板端目标。'+match
    if board.get('phase')=='fault' and board.get('stop_verified'):
        result['message'] += ' 本次回位未完成。'
        if board.get('stop_writes')==1:
            result['message'] += ' 停止后的连续反馈已确认静止。'
    detail = (health_message(board.get('diagnostic'))
              if board.get('failure') not in {'none','startup_home_stopped'} else '')
    if detail:
        result['message'] += ' ' + detail
    return result
