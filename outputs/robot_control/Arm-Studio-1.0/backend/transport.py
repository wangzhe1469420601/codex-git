"""Independent, bounded client for the installed firmware; no release/home API."""
import json
import math
import secrets
import threading
import time
from .kinematics import IDS, LEADERS, MANUAL_PROFILE, bounds_for_firmware, ENVELOPE_FIRMWARE, ENVELOPE_FIRMWARES, SUPPLY_FIRMWARE, POSE_FIRMWARE
from . import startup_home

FIRMWARE = "roarm-servo-console-0.3.3"
CONTINUOUS_FIRMWARE = "roarm-servo-console-0.3.5"
MANUAL_FIRMWARE = "roarm-servo-console-0.3.6"
MOTION_FIRMWARE = "roarm-servo-console-0.3.7"
RECOVERY_FIRMWARE = "roarm-servo-console-0.3.8"
RECOVERY_FIRMWARES = frozenset({RECOVERY_FIRMWARE, *startup_home.FIRMWARES})
SESSION_FIRMWARES = frozenset({MOTION_FIRMWARE, *RECOVERY_FIRMWARES})
MANUAL_FIRMWARES = frozenset({MANUAL_FIRMWARE, *SESSION_FIRMWARES})
CONTINUOUS_TIMEOUT = .3
SNAPSHOT_START_ACK_TIMEOUT = .4  # Two servo scans plus the bounded .12 diagnostic reply.
STOP_ACK_TIMEOUT = .8  # Stop is sent immediately; only its acknowledgement gets more time.
SUPPORTED_FIRMWARE = frozenset({"roarm-servo-console-0.3.2", FIRMWARE,
                                "roarm-servo-console-0.3.4", CONTINUOUS_FIRMWARE, *MANUAL_FIRMWARES})

SERVO_ROW_FIELDS = (
    'id', 'position_ticks', 'goal_ticks', 'speed_steps_s', 'load_raw_signed', 'current_raw_signed',
    'voltage_v', 'temperature_c', 'torque_enabled_raw', 'torque_limit_raw', 'status_error_bits',
    'mode_raw', 'moving_raw', 'sample_ms', 'min_ticks', 'max_ticks', 'origin_ticks',
    'manual_min_ticks', 'manual_max_ticks',
)

class DeviceError(RuntimeError):
    pass


class ContinuousCancelled(DeviceError):
    """Cancellation before a serial mutation; it is not a device fault."""

def integer(value,low,high):
    return type(value) is int and low <= value <= high

class SerialLink:
    def __init__(self,port,profile):
        try:
            import serial
            from serial.tools import list_ports
        except ImportError as exc:
            raise DeviceError("Install pyserial before using hardware") from exc
        found = [p for p in list_ports.comports() if p.device.casefold() == port.casefold()]
        if len(found) != 1:
            raise DeviceError("Requested serial device was not found")
        device = found[0]
        if ((device.vid,device.pid) != (profile["adapter_vid"],profile["adapter_pid"])
                or device.serial_number != profile["adapter_serial"]):
            raise DeviceError("USB adapter identity does not match the arm profile")
        self.serial = serial.Serial(baudrate=115200,timeout=.08,write_timeout=.5,rtscts=False,dsrdtr=False)
        self.serial.dtr = self.serial.rts = False
        self.serial.port = device.device
        try:
            self.serial.open()
            self.serial.reset_input_buffer()
        except Exception as exc:
            self.serial.close()
            raise DeviceError("Cannot open port; another program may own it. No owner was stopped.") from exc
        self._lock = threading.Lock()
        self.closed = False

    def exchange(self,message,timeout=5):
        payload = json.dumps(message,separators=(",",":"),allow_nan=False).encode("ascii")+b"\n"
        with self._lock:
            if self.closed:
                raise DeviceError("Serial port is closed")
            deadline = time.monotonic()+timeout
            previous_timeout = self.serial.write_timeout
            try:
                self.serial.write_timeout = min(.5, timeout)
                if self.serial.write(payload) != len(payload):
                    raise DeviceError("Incomplete serial write; no retry")
            finally:
                self.serial.write_timeout = previous_timeout
            pending = bytearray()
            while time.monotonic()<deadline:
                pending.extend(self.serial.read(max(1,min(self.serial.in_waiting,4096))))
                if len(pending)>20000:
                    raise DeviceError("Serial reply exceeded its bounded size")
                while b"\n" in pending:
                    line,_,remaining = pending.partition(b"\n")
                    pending=bytearray(remaining)
                    try:
                        reply=json.loads(line)
                    except (ValueError,UnicodeError):
                        continue
                    status=reply.get('status') if isinstance(reply,dict) else None
                    if isinstance(reply,dict) and (reply.get('protocol') == 'arm-rebuild/1'
                            or isinstance(status,dict) and status.get('protocol') == 'arm-rebuild/1'):
                        raise DeviceError('Device protocol mismatch: arm-rebuild/1 received; this controller requires servo-console protocol 2. No retry, reset or torque release')
                    if not isinstance(reply,dict) or reply.get("req") != message["req"]:
                        continue
                    if reply.get("T") == message["T"]:
                        continue
                    return reply
            raise DeviceError("Device response timed out; no retry, reset or torque release")

    def close(self):
        with self._lock:
            if not self.closed:
                self.serial.close()
                self.closed=True

class FirmwareClient:
    def __init__(self,link):
        self.link=link
        self._sequence=secrets.randbelow(1000000000)
        self._board_session=None
        self._token=None
        self.build=None
        self.snapshot=None
        self.closed=False
        self.command_counts={}
        self.continuous_supported=False
        self.manual_range_supported=False
        self.full_range_entry_supported=False
        self.manual_hold_recovery_supported=False
        # Admit synchronous poses only after exact-version metadata validation.
        # Never infer capabilities from unrecognized advertisement fields.
        self.pose_control_supported=False
        self.pose_acceleration_supported=False
        self.pose_control_reason="Firmware has no verified synchronized absolute pose and acceleration interface"
        self.automatic_saved_home=None
        self.startup_home_policy=None
        self.startup_home_status=None
        self.manual_range_confirmed=False
        self._continuous_wide=False
        self._continuous_reference=None
        self._continuous_axis=None
        self._continuous_direction=None

    def _request(self,command,timeout=5,cancelled=None,**fields):
        allowed={510:set(),520:set(),521:{"confirm"},522:{"axis","delta","speed","expected","confirm"},523:set(),
                 530:{"axis","direction","speed","expected","confirm"},531:set(),532:set(),
                 540:{"expected","confirm"},541:set(),542:{"expected","confirm"},545:set(),546:{"expected","confirm","request_id"},
                 550:{"targets","expected","speed","acceleration","confirm"},551:set(),552:set()}
        if command not in allowed or set(fields)!=allowed[command]:
            raise DeviceError("Command is outside this client's allowlist")
        if command in (550,551,552) and not self.pose_control_supported:
            raise DeviceError(self.pose_control_reason)
        if command == 545 and not self.startup_home_status:
            raise DeviceError('Verified startup home capabilities are required')
        if command == 546 and not (self.startup_home_status or {}).get('request_supported'):
            raise DeviceError('Verified explicit saved home capability is required')
        if command == 542 and not self.manual_hold_recovery_supported:
            raise DeviceError('Verified manual hold recovery capabilities are required')
        if self.closed or (command!=510 and self.build not in SUPPORTED_FIRMWARE):
            raise DeviceError("A live capability handshake is required")
        if command in (530,531,532) and not self.continuous_supported:
            raise DeviceError("Verified continuous firmware capabilities are required")
        if command in (540,541) and not self.manual_range_supported:
            raise DeviceError("Verified manual range firmware capabilities are required")
        if cancelled is not None and cancelled():
            raise ContinuousCancelled("Continuous operation cancelled immediately before command write")
        self._sequence=(self._sequence+1)%2147483648
        message=dict(T=command,req=self._sequence,**fields)
        compact = (self.build in startup_home.SNAPSHOT_FIRMWARES
                   and command in (520,530,531,532,540,541,550,551,552) and timeout <= STOP_ACK_TIMEOUT)
        if compact:
            message['servo_rows_v1'] = True
        if command>=521:
            if self._board_session is None or self._token is None:
                raise DeviceError("Fresh feedback is required before a device command")
            message.update(session=self._board_session,token=self._token)
            self._token=None
        self.command_counts[str(command)]=self.command_counts.get(str(command),0)+1
        try:
            reply=self.link.exchange(message,timeout)
            if (not isinstance(reply,dict) or reply.get("req")!=message["req"]
                    or not integer(reply.get("req"),0,2147483647)
                    or not integer(reply.get("session"),0,4294967295)):
                raise DeviceError("Device response identity is invalid")
            if self._board_session is not None and reply["session"]!=self._board_session:
                raise DeviceError("Board restarted; the control session is invalid")
            if reply.get("T") not in (command*10+1,5299):
                raise DeviceError("Unexpected device response type")
            # The board can reach a boundary while a T531 is in flight. This
            # exact rejection carries the stopped status, still checked below
            # and by continuous_keepalive; all other rejections remain errors.
            boundary_stopped=(command==531 and reply.get('T')==5311 and reply.get('ok') is False
                              and reply.get('error')=='continuous_not_active'
                              and reply.get('continuous_reason')=='continuous_boundary'
                              and reply.get('continuous_active') is False
                              and reply.get('state')=='ready' and reply.get('paused') is False)
            final_audit_fault=(command==541 and self.build in SESSION_FIRMWARES
                               and reply.get('T')==5411 and reply.get('ok') is False
                               and reply.get('error')=='manual_session_end_position_deviation'
                               and reply.get('reason')==reply.get('error') and reply.get('state')=='fault'
                               and reply.get('manual_range_enabled') is False
                               and reply.get('continuous_active') is False)
            if reply.get("ok") is not True and not boundary_stopped and not final_audit_fault:
                raise DeviceError("Device rejected operation: "+str(reply.get("error","unknown")))
            if reply.get("T")!=command*10+1:
                raise DeviceError("Unexpected error response")
            if command in (530,531,532,540,541,542,545,550,551,552) and reply.get("token") == message["token"]:
                raise DeviceError("Device reused a consumed command token")
            if compact:
                rows = reply.get('servo_rows_v1')
                if (not isinstance(rows, list) or 'servos' in reply
                        or any(not isinstance(row,list) or len(row)!=len(SERVO_ROW_FIELDS) for row in rows)):
                    raise DeviceError("Invalid compact servo feedback")
                reply['servos'] = [dict(zip(SERVO_ROW_FIELDS, row)) for row in rows]
                del reply['servo_rows_v1']
                if self.build in startup_home.RANGE_FIRMWARES:
                    reply['previous_startup_diagnostic']=(self.startup_home_status or {}).get('previous_diagnostic')
                if self.build in ENVELOPE_FIRMWARES:
                    reply['manual_fault']=(self.snapshot or {}).get('manual_fault')
                diagnostic = reply.get('startup_diagnostic')
                if isinstance(diagnostic,dict) and 'fault_sample_row_v1' in diagnostic:
                    sample = diagnostic.pop('fault_sample_row_v1')
                    if (not isinstance(sample,list) or len(sample)!=20 or 'fault_sample' in diagnostic):
                        raise DeviceError("Invalid compact fault sample")
                    decoded = dict(zip(startup_home.SAMPLE_FIELDS, sample[:18]))
                    if sample[18:] != [None,None]:
                        decoded.update(first_status_read_address=sample[18],first_status_bits=sample[19])
                    diagnostic['fault_sample'] = decoded
            self._board_session=reply["session"]
            return reply
        except Exception:
            self._token=None
            self.snapshot=None
            self.manual_range_confirmed=False
            raise

    def handshake(self):
        self.build=None
        self.pose_control_reason="Firmware has no verified synchronized absolute pose and acceleration interface"
        self.continuous_supported=False
        self.manual_range_supported=False
        self.full_range_entry_supported=False
        self.manual_hold_recovery_supported=False
        self.pose_control_supported=False
        self.pose_acceleration_supported=False
        self.automatic_saved_home=None
        self.startup_home_policy=None
        self.startup_home_status=None
        self.manual_range_confirmed=False
        self._token=None
        self.snapshot=None
        reply=self._request(510)
        if (reply.get("build") not in SUPPORTED_FIRMWARE or reply.get("protocol")!=2
                or reply.get("startup_hold") is not True or reply.get("homing") is not (reply.get("build") in startup_home.FIRMWARES)
                or (reply.get("build") in {"roarm-servo-console-0.3.4", CONTINUOUS_FIRMWARE, *MANUAL_FIRMWARES}
                    and reply.get("readonly_servo_tuning") is not True)
                or reply.get("max_step_ticks")!=10 or reply.get("max_from_start_ticks")!=32):
            raise DeviceError("Unsupported firmware capabilities; controls remain disabled")
        if reply['build'] in MANUAL_FIRMWARES:
            if (reply.get('manual_range_control') is not True
                    or reply.get('manual_range_profile') != MANUAL_PROFILE):
                raise DeviceError('Unsupported manual range firmware capabilities; controls remain disabled')
        if reply["build"] in (CONTINUOUS_FIRMWARE, *MANUAL_FIRMWARES):
            if (reply.get("manual_continuous") is not True
                    or not integer(reply.get("continuous_watchdog_ms"),500,500)
                    or not integer(reply.get("continuous_max_speed_ticks_s"),100,100)
                    or not integer(reply.get("protocol"),2,2)
                    or not integer(reply.get("max_step_ticks"),10,10)
                    or not integer(reply.get("max_from_start_ticks"),32,32)):
                raise DeviceError("Unsupported continuous firmware capabilities; controls remain disabled")
        if reply["build"] in SESSION_FIRMWARES and reply.get("manual_audit_policy") != "session_boundaries-v1":
            raise DeviceError("Unsupported manual session audit policy")
        if reply['build'] in RECOVERY_FIRMWARES and (reply.get('manual_hold_recovery') is not True
                or reply.get('manual_hold_recovery_policy') != 'preserve_origins-v1'):
            raise DeviceError('Unsupported manual hold recovery policy')
        self.full_range_entry_supported=reply['build']in ENVELOPE_FIRMWARES
        if self.full_range_entry_supported and reply.get('manual_entry_policy')!='explicit_full_range-v1':
            raise DeviceError('Invalid full range manual entry capability')
        self.manual_hold_recovery_supported = reply['build'] in RECOVERY_FIRMWARES
        self.continuous_supported=reply['build'] in (CONTINUOUS_FIRMWARE, *MANUAL_FIRMWARES)
        self.manual_range_supported=reply['build'] in MANUAL_FIRMWARES
        if reply['build'] in startup_home.FIRMWARES:
            try:
                self.startup_home_status=startup_home.metadata(reply)
            except ValueError as exc:
                raise DeviceError(str(exc)) from exc
            if not integer(reply.get('token'),1,4294967295):
                raise DeviceError('Invalid startup stop command token')
            self._token=reply['token']
        if reply["build"] == POSE_FIRMWARE:
            self._validate_pose_metadata(reply)
            self.pose_control_supported=True
            self.pose_acceleration_supported=True
            self.pose_control_reason=""
        self.build=reply["build"]
        self.automatic_saved_home=self.build in startup_home.FIRMWARES and self.build != POSE_FIRMWARE
        self.startup_home_policy=reply.get('startup_home_policy','no_saved_home')
        return {"build":self.build,"protocol":2,"max_step_ticks":10,"max_from_start_ticks":32,
                "continuous_supported":self.continuous_supported,
                "manual_range_supported":self.manual_range_supported,
                "pose_control_supported":self.pose_control_supported,
                "pose_acceleration_supported":self.pose_acceleration_supported,
                "pose_control_reason":self.pose_control_reason,
                "automatic_saved_home":self.automatic_saved_home,
                "startup_home_policy":self.startup_home_policy}

    def _validate_pose_metadata(self, reply):
        if (reply.get('pose_control_supported') is not True
                or reply.get('pose_acceleration_supported') is not True
                or reply.get('pose_control_policy') != 'sync_absolute_targets-v1'
                or not integer(reply.get('pose_watchdog_ms'),500,500)
                or not integer(reply.get('pose_tolerance_ticks'),8,8)
                or reply.get('automatic_saved_home') is not False
                or reply.get('startup_home_policy') != 'explicit_only_saved_pose-v1'
                or type(reply.get('pose_active')) is not bool
                or type(reply.get('pose_stop_verified')) is not bool
                or not isinstance(reply.get('pose_reason'),str)
                or len(reply['pose_reason']) > 128):
            raise DeviceError('Invalid synchronized pose and explicit reset capability')

    def _feedback(self,reply):
        self._token = None
        self.snapshot = None
        if self.build == POSE_FIRMWARE:
            self._validate_pose_metadata(reply)
        if self.full_range_entry_supported and reply.get('manual_entry_policy')!='explicit_full_range-v1':
            raise DeviceError('Invalid full range manual entry policy')
        if self.full_range_entry_supported:
            fault=reply.get('manual_fault')
            if 'manual_fault' not in reply or fault is not None and (
                    not isinstance(fault,dict)
                    or fault.get('reason') not in {'observed_envelope_exceeded','position_changed_while_holding','manual_session_end_position_deviation'}
                    or not integer(fault.get('sample_ms'),0,4294967295)
                    or any(not isinstance(fault.get(key),list) or len(fault[key])!=6
                           or any(not integer(value,0,4095) for value in fault[key])
                           for key in ('origin_ticks','goal_ticks','position_ticks'))):
                raise DeviceError('Invalid original manual fault evidence')
        if reply.get("feedback_valid") is not True:
            raise DeviceError("Firmware did not provide complete servo feedback")
        motors=reply.get("servos")
        if (not isinstance(motors,list) or len(motors)!=6 or any(not isinstance(m,dict) for m in motors)
                or {m.get("id") for m in motors}!=set(IDS)):
            raise DeviceError("Expected six unique servo identities")
        if reply.get("state") not in {"ready","moving","fault","released","waiting_power"}:
            raise DeviceError("Unknown firmware state")
        if type(reply.get("paused")) is not bool or not integer(reply.get("token"),1,4294967295):
            raise DeviceError("Invalid pause flag or command token")
        if self.build in SESSION_FIRMWARES and reply.get("manual_audit_policy") != "session_boundaries-v1":
            raise DeviceError("Invalid manual session audit policy")
        if self.build in RECOVERY_FIRMWARES and reply.get('manual_hold_recovery_policy') != 'preserve_origins-v1':
            raise DeviceError('Invalid manual hold recovery policy')
        if self.manual_range_supported:
            if type(reply.get('manual_range_enabled')) is not bool:
                raise DeviceError('Invalid manual range grant feedback')
            if not reply['manual_range_enabled']:
                self.manual_range_confirmed=False
        if self.continuous_supported:
            active = reply.get("continuous_active")
            axis, direction = reply.get("continuous_axis"), reply.get("continuous_direction")
            if (type(active) is not bool or not isinstance(reply.get("continuous_reason"),str)
                    or len(reply["continuous_reason"]) > 128
                    or (active and not integer(axis,0,4))
                    or not integer(direction,-1,1) or (active and direction == 0)
                    or (not active and (not integer(axis,-1,-1) or direction != 0))):
                raise DeviceError("Invalid continuous feedback")
        for motor in motors:
            fields=(("position_ticks",0,4095),("goal_ticks",0,4095),("torque_enabled_raw",0,1),
                    ("status_error_bits",0,255),("temperature_c",0,255),("mode_raw",0,255),
                    ("moving_raw",0,1),("speed_steps_s",-32767,32767),("min_ticks",0,4095),
                    ("max_ticks",0,4095),("origin_ticks",0,4095),("torque_limit_raw",0,1000),
                    ("sample_ms",0,4294967295))
            for key,low,high in fields:
                if not integer(motor.get(key),low,high):
                    raise DeviceError("Invalid servo feedback: "+key)
            voltage=motor.get("voltage_v")
            if type(voltage) not in (float,int) or not math.isfinite(voltage) or not 0<=voltage<=25.5:
                raise DeviceError("Invalid servo voltage")
            if self.manual_range_supported:
                low,high = manual_bounds(motor, self.build)
                if (not integer(motor.get('manual_min_ticks'),low,low)
                        or not integer(motor.get('manual_max_ticks'),high,high)):
                    raise DeviceError('Manual range feedback does not match intersected bounds')
        if self.build in startup_home.FIRMWARES:
            try:
                self.startup_home_status=startup_home.metadata(dict(reply, firmware=self.build))
            except ValueError as exc:
                raise DeviceError(str(exc)) from exc
        self._token=reply["token"]
        self.snapshot={key:value for key,value in reply.items() if key not in {"T","req","session","token"}}
        self.snapshot["firmware"] = self.build
        return self.snapshot

    def refresh(self,timeout=5):
        try:
            return self._feedback(self._request(520,timeout=timeout))
        except Exception:
            self._token=None
            self.snapshot=None
            self.manual_range_confirmed=False
            raise

    def manual_range_enable(self,cancelled=lambda: False):
        if not self.manual_range_supported:
            raise DeviceError('Verified firmware 0.3.6 manual range capabilities are required')
        self.manual_range_confirmed=False
        current=self.refresh(timeout=CONTINUOUS_TIMEOUT)
        assert_ready(current)
        assert_fresh(current)
        if current.get('continuous_active') or current.get('home_active'):
            raise DeviceError('Manual range grant requires idle control')
        assert_manual_pose(current)
        by_id={m['id']:m for m in current['servos']}
        result=self._feedback(self._request(540,timeout=CONTINUOUS_TIMEOUT,cancelled=cancelled,
            expected=[by_id[i]['position_ticks'] for i in IDS],confirm='manual_range_reviewed'))
        assert_ready(result)
        assert_fresh(result)
        assert_unchanged_hold(current,result)
        if result['manual_range_enabled'] is not True or result.get('continuous_active'):
            raise DeviceError('Manual range enable was not acknowledged')
        self.manual_range_confirmed=not cancelled()
        if not self.manual_range_confirmed:
            raise ContinuousCancelled('Manual range confirmation cancelled after acknowledgement; explicit confirmation required')
        return result

    def manual_range_disable(self):
        if not self.manual_range_supported:
            raise DeviceError('Verified firmware 0.3.6 manual range capabilities are required')
        self.manual_range_confirmed=False
        current=self.refresh(timeout=CONTINUOUS_TIMEOUT)
        if current.get('continuous_active') or current.get('home_active') or current['state']=='moving':
            raise DeviceError('Manual range disable requires idle control')
        if not current['manual_range_enabled']:
            return current
        result=self._feedback(self._request(541,timeout=STOP_ACK_TIMEOUT))
        assert_unchanged_hold(current,result)
        if result['manual_range_enabled'] or result.get('continuous_active'):
            raise DeviceError('Manual range disable was not acknowledged')
        if self.build in SESSION_FIRMWARES and current['state'] != 'fault':
            if not ((result['state']=='ready' and result.get('reason')=='manual_session_end_verified')
                    or (result['state']=='fault' and result.get('reason')=='manual_session_end_position_deviation')):
                raise DeviceError('Manual session final audit was not verified')
        elif result['state']!=current['state'] or result.get('reason')!=current.get('reason') or result['paused']!=current['paused']:
            raise DeviceError('Manual range disable changed the controller state or fault')
        return result

    def _check_continuous(self, current):
        """Verify the selected axis, original envelope and unchanged other goals."""
        assert_held(current,stationary=False)
        if self._continuous_wide:
            assert_manual_pose(current)
        if self._continuous_reference is None:
            return current
        selected = {12,13} if self._continuous_axis == 1 else {LEADERS[self._continuous_axis]}
        reference = {m['id']:m for m in self._continuous_reference['servos']}
        for motor in current['servos']:
            before = reference[motor['id']]
            if motor['origin_ticks'] != before['origin_ticks']:
                raise DeviceError("Continuous operation changed an original hold origin")
            if motor['id'] not in selected and motor['goal_ticks'] != before['goal_ticks']:
                raise DeviceError("Continuous operation changed an unrelated servo target")
            if motor['id'] in selected:
                lower,upper = manual_bounds(motor, self.build) if self._continuous_wide else legacy_bounds(motor, self.build)
                if (not lower <= motor['goal_ticks'] <= upper
                        or not self._continuous_wide and abs(motor['goal_ticks']-before['origin_ticks']) > 32):
                    raise DeviceError("Continuous target exceeds original envelope or joint limits")
        if current['continuous_active']:
            if bool(current.get('manual_range_enabled')) != self._continuous_wide:
                raise DeviceError('Continuous manual range grant changed during movement')
            if self._continuous_axis == 1:
                pair={m['id']:m for m in current['servos']}
                unchanged=all(pair[key]['goal_ticks']==reference[key]['goal_ticks'] for key in (12,13))
                if not unchanged and pair[12]['goal_ticks']+pair[13]['goal_ticks'] != reference[12]['position_ticks']+reference[13]['position_ticks']:
                    raise DeviceError('Continuous shoulder targets changed the measured pair offset')
            if (current['continuous_axis'] != self._continuous_axis
                    or current['continuous_direction'] != self._continuous_direction):
                raise DeviceError("Continuous reply selected a different axis or direction")
            if current['state'] != 'moving' or current['paused']:
                raise DeviceError("Active continuous feedback is not a live moving state")
        return current

    def continuous_start(self,axis,direction,speed,expected,cancelled=lambda: False):
        if not self.continuous_supported:
            raise DeviceError("Verified continuous firmware capabilities are required")
        if not (integer(axis,0,4) and integer(direction,-1,1) and direction != 0
                and integer(speed,20,100) and integer(expected,0,4095)):
            raise DeviceError("Invalid continuous motion parameters")
        if cancelled():
            raise ContinuousCancelled("Continuous start cancelled before feedback")
        current=self.refresh(timeout=CONTINUOUS_TIMEOUT)
        assert_ready(current)
        if self.manual_range_supported:
            assert_fresh(current)
        if current['continuous_active']:
            raise DeviceError("A continuous operation is already active")
        wide=current.get('manual_range_enabled',False)
        if wide and not self.manual_range_confirmed:
            raise DeviceError('Firmware manual range grant requires fresh local confirmation')
        motor=next(m for m in current['servos'] if m['id']==LEADERS[axis])
        selected={12,13} if axis==1 else {LEADERS[axis]}
        if any(m['id'] in selected and (m['moving_raw'] or abs(m['speed_steps_s'])>2)
               for m in current['servos']):
            raise DeviceError('Selected joint has not stopped')
        if abs(motor['position_ticks']-expected)>2:
            raise DeviceError("Actual start changed; review before continuous motion")
        validate_hardware_target(current,axis,motor['position_ticks'],wide=wide)
        self._continuous_reference=current
        self._continuous_axis=axis
        self._continuous_direction=direction
        self._continuous_wide=wide
        start_timeout = SNAPSHOT_START_ACK_TIMEOUT if self.build in startup_home.SNAPSHOT_FIRMWARES else CONTINUOUS_TIMEOUT
        result=self._feedback(self._request(530,timeout=start_timeout,cancelled=cancelled,
            axis=axis,direction=direction,speed=speed,expected=expected,confirm='workspace_clear'))
        return self._check_continuous(result)

    def continuous_keepalive(self,cancelled=lambda: False):
        if not self.snapshot or not self.snapshot.get('continuous_active'):
            raise DeviceError("No active continuous operation to renew")
        reply=self._request(531,timeout=CONTINUOUS_TIMEOUT,cancelled=cancelled)
        result=self._feedback(reply)
        if reply.get('ok') is False:
            # _request permits only the exact normal-boundary rejection here.
            # Its cached samples can predate this heartbeat; validate their
            # identity/hold, then obtain one fresh read without another write.
            assert_ready(result)
            self._check_continuous(result)
            stopped=result
            result=self.refresh(timeout=CONTINUOUS_TIMEOUT)
            if (result.get('continuous_active') or result.get('continuous_reason')!='continuous_boundary'
                    or result.get('manual_range_enabled')!=stopped.get('manual_range_enabled')):
                raise DeviceError('Boundary verification changed stopped state or manual grant')
            assert_unchanged_hold(stopped,result)
        if not result['continuous_active']:
            assert_ready(result)
            assert_fresh(result)
        return self._check_continuous(result)

    def continuous_stop(self):
        # One read can reacquire a lost token after a transport failure. It must
        # match the same board session; no write is retried or guessed.
        current=self.snapshot if self._token is not None else self.refresh(timeout=CONTINUOUS_TIMEOUT)
        if not current or not current.get('continuous_active'):
            if current:
                self._check_continuous(current)
                if current['state'] == 'fault':
                    raise DeviceError("Continuous stop reported a firmware fault")
            return current
        result=self._feedback(self._request(532,timeout=STOP_ACK_TIMEOUT))
        if self.manual_range_supported:
            assert_fresh(result)
        self._check_continuous(result)
        if result['continuous_active']:
            raise DeviceError("Continuous stop was not acknowledged")
        if result['state'] == 'fault':
            raise DeviceError("Continuous stop reported a firmware fault")
        selected = {12,13} if self._continuous_axis == 1 else {LEADERS[self._continuous_axis]}
        if any(abs(m['goal_ticks']-m['position_ticks'])>hold_tolerance(result) for m in result['servos'] if m['id'] in selected):
            raise DeviceError("Continuous stop target was not verified near measured position")
        return result

    def request_saved_home(self, request_id, cancelled=lambda:False):
        if not (self.startup_home_status or {}).get('request_supported'):
            raise DeviceError('Firmware does not support explicitly requested saved home')
        current=self.refresh()
        assert_ready(current)
        assert_fresh(current)
        assert_manual_pose(current)
        if (current.get('manual_range_enabled') or current.get('home_active') or current.get('continuous_active')
                or current.get('startup_home_active') or current.get('startup_stop_pending')):
            raise DeviceError('Explicit saved home requires idle control outside manual range mode')
        by_id={m['id']:m for m in current['servos']}
        if not integer(request_id,1,0xffffffff) or request_id!=current['saved_home_request_id']+1:
            raise DeviceError('Saved home request already used or stale; confirm a new request explicitly')
        result=self._feedback(self._request(546,timeout=2,cancelled=cancelled,
            expected=[by_id[i]['position_ticks'] for i in IDS],request_id=request_id,confirm='saved_pose_path_clear'))
        if (result['saved_home_request_id']!=request_id or result['startup_trigger']!='requested'
                or not result['startup_home_active'] or result['startup_target_writes']!=0
                or result['bus_writes']!=current['bus_writes']):
            raise DeviceError('Explicit saved home acknowledgement mismatch; no retry')
        return result

    def cancel_startup_home(self):
        """One stop request, usable after handshake without a manual session."""
        reply=self._request(545,timeout=STOP_ACK_TIMEOUT)
        deadline=time.monotonic()+2.0
        while reply.get('startup_stop_pending') is True:
            remaining=deadline-time.monotonic()
            if remaining<=0:raise DeviceError('Startup home stop settling timed out; no retry')
            time.sleep(min(.05,remaining))
            reply=self._request(520,timeout=min(.5,remaining))
        try:
            self.startup_home_status=startup_home.metadata(reply)
        except ValueError as exc:
            raise DeviceError(str(exc)) from exc
        if reply.get('startup_home_active') or reply.get('reason')=='startup_stop_unverified':
            raise DeviceError('Startup home stop was not verified')
        if reply.get('startup_home_phase')=='stopped' and reply.get('startup_stop_verified') is not True:
            raise DeviceError('Startup home stillness was not verified')
        if reply.get('feedback_valid') is True:
            return self._feedback(reply)
        self._token=reply.get('token')
        return None

    def hold(self, cancelled=lambda: False):
        if cancelled():
            raise DeviceError("Current-position hold cancelled before feedback")
        current=self.refresh()
        if current.get('manual_range_enabled'):
            raise DeviceError('Current-position hold is disabled during manual range mode')
        if current["state"]!="released":
            raise DeviceError("Explicit hold is permitted only in released state")
        if cancelled():
            raise DeviceError("Current-position hold cancelled immediately before write")
        return self._feedback(self._request(521,confirm="hold_current"))

    def recover_startup_hold(self, cancelled=lambda: False):
        """One explicit hold attempt for an uninitialized, torque-off boot fault."""
        first = None
        for index in range(3):
            if cancelled():
                raise DeviceError("Startup hold recovery was cancelled")
            if index:
                time.sleep(.15)
            current = self.refresh()
            if current.get('manual_range_enabled'):
                raise DeviceError('Startup hold recovery is disabled during manual range mode')
            assert_startup_hold_candidate(current)
            positions = {motor["id"]: motor["position_ticks"] for motor in current["servos"]}
            if first is None:
                first = positions
            elif any(abs(positions[key] - first[key]) > 2 for key in first):
                raise DeviceError("Servo position changed during startup recovery checks")
        if cancelled():
            raise DeviceError("Startup hold recovery cancelled immediately before write")
        # Firmware replaces stale goals before enabling torque, then verifies
        # settling. Never retry this write, reset the board or send a movement.
        result = self._feedback(self._request(521, confirm="hold_current"))
        assert_ready(result)
        for motor in result["servos"]:
            if (abs(motor["position_ticks"] - positions[motor["id"]]) > 4
                    or abs(motor["goal_ticks"] - positions[motor["id"]]) > 2
                    or motor["origin_ticks"] != motor["goal_ticks"]):
                raise DeviceError("Startup hold position or origin verification failed")
        return result

    def recover_manual_hold(self, cancelled=lambda: False):
        """One explicitly confirmed recovery, retaining the original hold origins."""
        if not self.manual_hold_recovery_supported:
            raise DeviceError('Firmware 0.3.8 manual hold recovery is required')
        first = None
        for index in range(3):
            if cancelled():
                raise DeviceError('Manual hold recovery was cancelled')
            if index:
                time.sleep(.15)
            current = self.refresh()
            assert_manual_hold_candidate(current)
            positions = {m['id']: m['position_ticks'] for m in current['servos']}
            if first is None:
                first = positions
            elif any(abs(positions[key]-first[key]) > 2 for key in first):
                raise DeviceError('Servo position changed during manual hold recovery checks')
        if cancelled():
            raise DeviceError('Manual hold recovery cancelled immediately before write')
        origins = {m['id']: m['origin_ticks'] for m in current['servos']}
        result = self._feedback(self._request(542, expected=[positions[key] for key in IDS],
                                             confirm='hold_current_after_manual_fault'))
        assert_ready(result)
        assert_fresh(result)
        if result.get('reason') != 'manual_hold_recovered' or result.get('manual_range_enabled') or result.get('continuous_active'):
            raise DeviceError('Manual hold recovery state was not verified')
        for motor in result['servos']:
            expected_origin = (motor['goal_ticks'] if startup_fault_recovery(current) and current.get('hold_initialized') is False
                               else origins[motor['id']])
            if (motor['origin_ticks'] != expected_origin
                    or abs(motor['goal_ticks']-positions[motor['id']]) > 2
                    or abs(motor['position_ticks']-motor['goal_ticks']) > hold_tolerance(result)):
                raise DeviceError('Manual recovery changed origin or reviewed hold position')
        return result

    def move_pose(self, targets, speed, acceleration, cancelled, progress):
        """One native synchronized pose, bounded lease, measured stop, no retry."""
        if cancelled():
            raise ContinuousCancelled("Pose operation cancelled before serial access")
        if self.closed or self.build not in SUPPORTED_FIRMWARE:
            raise DeviceError("A live capability handshake is required for pose control")
        if not self.pose_control_supported or self.build != POSE_FIRMWARE:
            raise DeviceError(self.pose_control_reason)
        if (not isinstance(targets,dict) or set(targets)!={str(i) for i in IDS}
                or any(type(k) is not str or not integer(v,*bounds_for_firmware(self.build)[int(k)])
                       for k,v in targets.items())
                or not integer(speed,20,100) or not integer(acceleration,1,10)):
            raise DeviceError('Pose target or motion settings exceed soft limits')
        targets={int(k):v for k,v in targets.items()}
        if abs(targets[12]+targets[13]-4096)>24:
            raise DeviceError('Pose shoulder pair exceeds the existing alignment limit')
        current=self.refresh(timeout=CONTINUOUS_TIMEOUT)
        assert_ready(current);assert_fresh(current);assert_manual_pose(current)
        if not self.manual_range_confirmed or not current.get('manual_range_enabled'):
            raise DeviceError('Pose requires explicitly confirmed full-range control')
        for motor in current['servos']:
            low,high=manual_bounds(motor,self.build)
            if not low<=targets[motor['id']]<=high:
                raise DeviceError('Pose target exceeds EEPROM and soft limit intersection')
        expected={m['id']:m['position_ticks'] for m in current['servos']}
        span=max(abs(targets[i]-expected[i]) for i in IDS)
        deadline=time.monotonic()+span/speed+12
        submitted=False;stop_attempted=False
        writes_before=self.command_counts.get("550",0)
        try:
            if cancelled():
                raise ContinuousCancelled('Pose cancelled immediately before command write')
            submitted=True
            current=self._feedback(self._request(550,timeout=SNAPSHOT_START_ACK_TIMEOUT,
                cancelled=cancelled,targets=[targets[i] for i in IDS],expected=[expected[i] for i in IDS],
                speed=speed,acceleration=acceleration,confirm='workspace_clear'))
            progress(current)
            while current.get('pose_active'):
                if cancelled():
                    stop_attempted=True
                    current=self._feedback(self._request(552,timeout=STOP_ACK_TIMEOUT))
                    progress(current)
                    if current.get('pose_active') or current.get('pose_stop_verified') is not True:
                        raise DeviceError('Pose stop was not verified')
                    assert_ready(current)
                    raise ContinuousCancelled('Pose cancelled; measured stop verified and torque preserved')
                if time.monotonic()>=deadline:
                    raise DeviceError('Pose feedback deadline exceeded; no retry')
                time.sleep(.08)
                current=self._feedback(self._request(551,timeout=CONTINUOUS_TIMEOUT))
                progress(current)
                if current['state']=='fault':
                    raise DeviceError('Pose fault: '+str(current.get('pose_reason',current.get('reason'))))
            assert_ready(current)
            if current.get('pose_reason')!='pose_arrived':
                raise DeviceError('Pose ended without verified arrival')
            for motor in current['servos']:
                if motor['goal_ticks']!=targets[motor['id']] or abs(motor['position_ticks']-targets[motor['id']])>8:
                    raise DeviceError('Pose final goal identity or arrival check failed')
            return current
        except Exception:
            if submitted and self.command_counts.get("550",0)>writes_before and not stop_attempted:
                stop_attempted=True
                try:
                    # A lost mutation acknowledgement consumes the token. One read
                    # may recover it solely for one measured stop; no target retry.
                    if self._token is None:
                        self.refresh(timeout=CONTINUOUS_TIMEOUT)
                    stopped=self._feedback(self._request(552,timeout=STOP_ACK_TIMEOUT))
                    progress(stopped)
                except Exception:
                    self._token=None;self.snapshot=None
            raise

    def move(self,axis,delta,speed,expected,cancelled,progress):
        if not (integer(axis,0,4) and integer(delta,-10,10) and delta and integer(speed,20,100) and integer(expected,0,4095)):
            raise DeviceError("Move exceeds bounded commissioning limits")
        if cancelled():
            raise DeviceError("Cancelled before feedback acquisition")
        current=self.refresh()
        assert_ready(current)
        if current.get('manual_range_enabled'):
            raise DeviceError('Discrete movement is disabled during manual range mode')
        motor=next(m for m in current["servos"] if m["id"]==LEADERS[axis])
        if abs(motor["position_ticks"]-expected)>2:
            raise DeviceError("Actual start changed; replan before moving")
        raw_delta = -delta if axis == 0 else delta
        target_tick = motor["position_ticks"] + raw_delta
        validate_hardware_target(current, axis, target_tick)
        expected_goals = {m["id"]: m["goal_ticks"] for m in current["servos"]}
        expected_goals[LEADERS[axis]] = target_tick
        if axis == 1:
            peer = next(m for m in current["servos"] if m["id"] == 13)
            expected_goals[13] = peer["position_ticks"] - raw_delta
        if cancelled():
            raise DeviceError("Cancelled immediately before command write")
        current=self._feedback(self._request(522,axis=axis,delta=delta,speed=speed,expected=expected,confirm="workspace_clear"))
        progress(current)
        deadline=time.monotonic()+7
        pause_sent=False
        while current["state"]=="moving":
            if cancelled() and not pause_sent:
                current=self._feedback(self._request(523))
                pause_sent=True
                progress(current)
            if time.monotonic()>=deadline:
                raise DeviceError("Move feedback timeout; no retry or torque release")
            time.sleep(.1)
            current=self.refresh()
            progress(current)
        if current["state"]!="ready":
            raise DeviceError("Movement failed verification: "+str(current.get("reason",current["state"])))
        if cancelled():
            raise DeviceError("Later motion segments cancelled; torque preserved")
        assert_ready(current)
        if any(m["goal_ticks"] != expected_goals[m["id"]] for m in current["servos"]):
            raise DeviceError("Final servo target identity does not match the requested bounded step")
        return current

    def close(self):
        if not self.closed:
            try:
                self.link.close()
            finally:
                self.closed=True
                self._token=None
                self.manual_range_confirmed=False

def assert_startup_hold_candidate(snapshot):
    """Do not use recovery to reset an established commissioning envelope."""
    supply = snapshot.get('reason') == 'startup_supply_out_of_range'
    if supply:
        diagnostic = snapshot.get('startup_diagnostic') or {}
        if (snapshot.get('firmware') != SUPPLY_FIRMWARE
                or snapshot.get('startup_supply_policy') != 'qualified_power_explicit_hold-v1'
                or snapshot.get('startup_supply_recovery_available') is not True
                or snapshot.get('startup_power_qualified') is not True
                or not integer(snapshot.get('startup_power_mv'), 10000, 13000)
                or diagnostic.get('failure_phase') != 'waiting_power'
                or not integer(diagnostic.get('fault_power_mv'), 13001, 65535)
                or snapshot.get('startup_home_phase') != 'fault'
                or snapshot.get('startup_home_failure') != 'startup_supply_out_of_range'
                or snapshot.get('hold_initialized') is not False
                or snapshot.get('startup_stop_verified') is not True
                or any(snapshot.get(k) is not False for k in ('startup_home_active', 'startup_stop_pending', 'home_active', 'continuous_active', 'manual_range_enabled'))
                or any(type(snapshot.get(k)) is not int or snapshot[k] != 0 for k in
                       ('bus_writes', 'startup_home_attempts', 'startup_target_writes', 'startup_stop_writes'))):
            raise DeviceError('Supply recovery requires a qualified pre-motion fault with no servo writes')
        assert_fresh(snapshot)
    if (snapshot["state"] != "fault" or snapshot["paused"] is not True
            or (not supply and snapshot.get("reason") not in {"servos_not_stationary", "position_unstable_before_hold"})):
        raise DeviceError("This fault is not an uninitialized startup hold failure")
    by_id = {motor["id"]: motor for motor in snapshot["servos"]}
    for motor in snapshot["servos"]:
        if motor["torque_enabled_raw"] != 0 or motor["origin_ticks"] != 0 or motor["goal_ticks"] != 0:
            raise DeviceError("Startup recovery requires all torque off and no initialized hold")
        lower, upper = legacy_bounds(motor, snapshot.get('firmware'))
        if (motor["status_error_bits"] != 0 or motor["mode_raw"] != 0
                or not 10 <= motor["voltage_v"] <= 13 or motor["temperature_c"] >= 65
                or not 1 <= motor["torque_limit_raw"] <= 1000
                or lower >= upper or not lower <= motor["position_ticks"] <= upper):
            raise DeviceError(f"Servo {motor['id']} failed startup recovery health checks")
        if motor["moving_raw"] != 0 or abs(motor["speed_steps_s"]) > 2:
            raise DeviceError(f"Servo {motor['id']} is not stationary for startup recovery")
    if abs(by_id[12]["position_ticks"] + by_id[13]["position_ticks"] - 4096) > 24:
        raise DeviceError("Shoulder pair alignment does not permit startup recovery")


def hold_tolerance(snapshot):
    return 8 if snapshot.get('firmware') in startup_home.REAL_FEEDBACK_FIRMWARES else 4


def startup_fault_recovery(snapshot):
    return (snapshot.get('firmware') in startup_home.REAL_FEEDBACK_FIRMWARES
            and snapshot.get('startup_recovery_available') is True
            and snapshot.get('startup_home_phase') == 'fault'
            and snapshot.get('startup_home_failure') == snapshot.get('reason')
            and snapshot.get('startup_stop_verified') is True and snapshot.get('startup_stop_pending') is False
            and snapshot.get('startup_stop_writes') == 1 and snapshot.get('startup_home_active') is False
            and integer(snapshot.get('startup_power_mv'), 10000, 13000))


def assert_manual_hold_candidate(snapshot):
    startup = startup_fault_recovery(snapshot)
    envelope=(snapshot.get('firmware')in ENVELOPE_FIRMWARES and snapshot.get('reason')=='observed_envelope_exceeded'
              and snapshot.get('manual_entry_policy')=='explicit_full_range-v1')
    if startup and any(abs(m['goal_ticks']-m['position_ticks']) > hold_tolerance(snapshot) for m in snapshot['servos']):
        raise DeviceError('Startup stop residual exceeds verified hold tolerance')
    if (snapshot.get('firmware') not in RECOVERY_FIRMWARES
            or snapshot.get('manual_hold_recovery_policy') != 'preserve_origins-v1'
            or snapshot['state'] != 'fault' or snapshot['paused'] is not True
            or (not startup and not envelope and snapshot.get('reason') not in {'manual_session_end_position_deviation', 'position_changed_while_holding'})
            or snapshot.get('manual_range_enabled') or snapshot.get('continuous_active') or snapshot.get('home_active')):
        raise DeviceError('This state does not permit manual hold recovery')
    assert_fresh(snapshot)
    assert_held(snapshot, stationary=False)
    assert_manual_pose(snapshot)
    if any(m['moving_raw'] or abs(m['speed_steps_s']) > 2 for m in snapshot['servos']):
        raise DeviceError('Manual hold recovery requires all joints stationary')


def manual_motion_session(snapshot):
    return (snapshot.get('firmware') in SESSION_FIRMWARES
            and snapshot.get('manual_audit_policy') == 'session_boundaries-v1'
            and snapshot.get('manual_range_enabled') is True)


def assert_held(snapshot,stationary=True):
    for motor in snapshot["servos"]:
        if motor["torque_enabled_raw"]!=1:
            raise DeviceError(f"Servo {motor['id']} torque is disabled")
        if (motor["status_error_bits"]!=0 or not 10<=motor["voltage_v"]<=13
                or motor["temperature_c"]>=65 or motor["mode_raw"]!=0 or motor["torque_limit_raw"]<=0):
            raise DeviceError(f"Servo {motor['id']} failed health checks")
        if stationary and not manual_motion_session(snapshot) and (
                motor["moving_raw"]!=0 or abs(motor["speed_steps_s"])>2
                or abs(motor["goal_ticks"]-motor["position_ticks"])>hold_tolerance(snapshot)):
            raise DeviceError(f"Servo {motor['id']} is not verified stationary at its target")

def assert_ready(snapshot):
    if snapshot["state"]!="ready" or snapshot["paused"]:
        raise DeviceError("Controller is not ready: "+str(snapshot.get("reason",snapshot["state"])))
    assert_held(snapshot)

def legacy_bounds(motor, firmware=None):
    low,high = bounds_for_firmware(firmware)[motor['id']] if motor['id'] in (12,13,14) else (0,4095)
    return max(motor['min_ticks'],low),min(motor['max_ticks'],high)


def manual_bounds(motor, firmware=None):
    low,high = bounds_for_firmware(firmware)[motor['id']]
    low,high = max(low,motor['min_ticks']),min(high,motor['max_ticks'])
    if low > high:
        raise DeviceError('Invalid manual bounds: EEPROM has no intersection with factory software travel')
    return low,high


def assert_fresh(snapshot, maximum_age=100):
    sampled=snapshot.get('sample_ms')
    if not integer(sampled,0,4294967295):
        raise DeviceError('Fresh feedback timestamp is required')
    for motor in snapshot['servos']:
        if not integer(motor.get('sample_ms'),0,4294967295) or (sampled-motor['sample_ms'])%4294967296 > maximum_age:
            raise DeviceError('Servo feedback is stale')


def assert_manual_pose(snapshot):
    by_id={m['id']:m for m in snapshot['servos']}
    for motor in by_id.values():
        low,high=manual_bounds(motor, snapshot.get('firmware'))
        if not low <= motor['position_ticks'] <= high or not low <= motor['goal_ticks'] <= high:
            raise DeviceError('Current position or goal exceeds manual bounds')
    if abs(by_id[12]['position_ticks']+by_id[13]['position_ticks']-4096)>24:
        raise DeviceError('Shoulder measured pair offset exceeds the existing alignment limit')


def assert_unchanged_hold(before,after):
    if (not integer(before.get('bus_writes'),0,4294967295)
            or not integer(after.get('bus_writes'),0,4294967295)
            or before['bus_writes']!=after['bus_writes']):
        raise DeviceError('Manual grant unexpectedly changed servo bus write count')
    previous={m['id']:m for m in before['servos']}
    for motor in after['servos']:
        old=previous[motor['id']]
        if any(motor[key]!=old[key] for key in ('goal_ticks','origin_ticks','torque_enabled_raw','min_ticks','max_ticks','torque_limit_raw')):
            raise DeviceError('Manual grant unexpectedly changed goals, origins or servo configuration')
        if abs(motor['position_ticks']-old['position_ticks'])>2:
            raise DeviceError('Servo moved during manual grant verification')


def validate_hardware_target(snapshot,axis,target,wide=False):
    by_id={m["id"]:m for m in snapshot["servos"]}
    motor=by_id[LEADERS[axis]]
    lower,upper=manual_bounds(motor, snapshot.get('firmware')) if wide else legacy_bounds(motor, snapshot.get('firmware'))
    if not lower<=target<=upper or not wide and abs(target-motor["origin_ticks"])>32:
        raise DeviceError("Target exceeds native joint limits or the original +/-32 tick envelope")
    if axis==1:
        peer=by_id[13]
        peer_target=peer["position_ticks"]-(target-motor["position_ticks"])
        low,high=manual_bounds(peer, snapshot.get('firmware')) if wide else legacy_bounds(peer, snapshot.get('firmware'))
        if (not low<=peer_target<=high or not wide and abs(peer_target-peer["origin_ticks"])>32):
            raise DeviceError("Shoulder follower exceeds its allowed envelope")
