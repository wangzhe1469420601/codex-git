"""Offline fixed-station task and acceptance metrics."""

from dataclasses import dataclass
from math import ceil


MIN_LIFT_MM = 30
RETRY_LIFT_MM = 10
MIN_WINDOW_MS = 3000
MAX_CYCLE_MS = 25000


class Pause(Exception):
    def __init__(self, phase, code, actual=None):
        self.phase = phase
        self.code = code
        self.actual = actual or {}


@dataclass
class Transfer:
    ledger: object
    simulator: object
    run_id: str
    sample_id: str
    attempt: int = 1
    grasp_misses: int = 0
    cycle_start: int | None = None
    placed_at: int | None = None

    @property
    def now(self):
        return self.simulator.elapsed_ms

    def step(self, phase, check=None):
        started = self.now
        self.ledger.event(self.run_id, phase, self.attempt, "running", started, {})
        result = self.simulator.execute(phase, self.attempt)
        actual = result.actual
        code = result.code
        if code == "ok" and check and not check(actual, self.now - started):
            code = "evidence_incomplete"
        detail = {"code": code, "actual": actual, "duration_ms": self.now - started}
        status = "completed" if code == "ok" else "failed" if code == "grasp_missed" else "unknown"
        self.ledger.event(self.run_id, phase, self.attempt, status, self.now, detail)
        if code != "ok":
            raise Pause(phase, code, actual)
        return actual

    def expected(self, phase, **fields):
        return self.step(phase, lambda state, duration: all(
            state.get(key) == expected for key, expected in fields.items()
        ))

    def grasp(self):
        self.expected("grasp", closure_acknowledged=True)
        self.step("grasp_verify", lambda s, _: (
            s.get("telemetry_fresh") is True
            and s.get("contact_in_calibrated_band") is True
            and all(type(s.get(key)) is int for key in ("gripper_ticks", "load_raw", "current_raw"))
        ))

    def guarded_grasp(self):
        while True:
            try:
                self.grasp()
                return True
            except Pause as issue:
                if issue.phase != "grasp_verify" or issue.code != "grasp_missed":
                    raise
                self.grasp_misses += 1
                evidence = issue.actual
                verified_miss = (
                    evidence.get("sample_at_source") == self.sample_id
                    and all(evidence.get(key) is True for key in (
                        "device_known", "at_pick", "upright", "gripper_empty",
                    ))
                )
                route = "retry_path_verified" if self.attempt == 1 else "skip_path_verified"
                if not verified_miss or evidence.get(route) is not True:
                    raise Pause(issue.phase, "unverified_miss_or_recovery_path", evidence) from issue
                if self.attempt == 2:
                    self.expected("skip_open", gripper_open=True, contact_unlocked=True)
                    self.expected("skip_retreat", clear_of_source=True, sample_at_source=self.sample_id)
                    self.expected("return_initial", at_initial=True)
                    return False
                self.expected("retry_lift", delta_z_mm=RETRY_LIFT_MM)
                self.expected("retry_open", gripper_open=True, contact_unlocked=True)
                self.expected("retry_descend", at_target=True)
                self.attempt = 2

    def workflow(self):
        self.expected("prepare", at_initial=True, source_sample=self.sample_id,
                      destination_empty=True, gripper_empty=True, gripper_open=True,
                      source_upright=True)
        self.cycle_start = self.now
        self.expected("approach", at_target=True)
        self.expected("descend_pick", at_target=True)
        if not self.guarded_grasp():
            return "skipped_grasp"
        self.step("lift", lambda s, _: (
            s.get("sample_followed") == self.sample_id and s.get("lift_mm", -1) >= MIN_LIFT_MM
        ))
        self.step("lift_hold", lambda s, elapsed: (
            s.get("sample_id") == self.sample_id and s.get("no_slip") is True
            and s.get("stationary") is True and s.get("observed_ms", 0) >= MIN_WINDOW_MS
            and elapsed >= MIN_WINDOW_MS
        ))
        self.expected("transfer", at_target=True, sample_id=self.sample_id, no_slip=True)
        self.expected("descend_place", at_target=True, sample_id=self.sample_id,
                      no_slip=True, bottom_supported=True)
        self.expected("release", gripper_open=True)
        self.step("verify_place", lambda s, elapsed: (
            s.get("sample_at_destination") == self.sample_id
            and all(s.get(key) is True for key in ("upright", "stable", "separated"))
            and s.get("observed_ms", 0) >= MIN_WINDOW_MS and elapsed >= MIN_WINDOW_MS
        ))
        self.placed_at = self.now
        self.expected("retreat", clear_of_destination=True, sample_at_destination=self.sample_id)
        self.expected("return_initial", at_initial=True)
        return "completed" if self.now - self.cycle_start <= MAX_CYCLE_MS else "cycle_timeout"

    def run(self):
        self.ledger.start(self.run_id, self.sample_id)
        error = None
        try:
            status = self.workflow()
        except Pause as issue:
            status = "manual_confirmation"
            error = issue.code
            status_detail = {"code": error, "fault_phase": issue.phase, "actual": issue.actual}
            self.ledger.event(self.run_id, "exception_pause", self.attempt, "paused",
                              self.now, status_detail)
            if issue.code == "position_timeout":
                try:
                    self.step("stop_and_snapshot", lambda s, _: (
                        s.get("stationary") is True and len(s.get("joints_ticks", [])) == 6
                    ))
                except Pause as stop_issue:
                    error = stop_issue.code
                    status_detail = {**status_detail, "stop_code": error}
            self.ledger.event(self.run_id, "manual_confirmation", self.attempt, "waiting",
                              self.now, status_detail)
        task_ms = None if self.cycle_start is None else self.now - self.cycle_start
        place_ms = None if self.placed_at is None else self.placed_at - self.cycle_start
        summary = {
            "run_id": self.run_id, "sample_id": self.sample_id, "simulated": True,
            "status": status, "error": error, "cycle_ms": task_ms, "place_confirmed_ms": place_ms,
            "attempt_count": self.attempt, "grasp_misses": self.grasp_misses,
            "source": self.simulator.source, "destination": self.simulator.destination,
            "manual_required": status == "manual_confirmation",
            "manual_interventions": 0,
            "first_success": status == "completed" and self.attempt == 1,
            "retry_success": status == "completed" and self.attempt == 2,
            "complete_success": status == "completed",
        }
        self.ledger.finish(self.run_id, status, summary)
        return summary


def metrics(runs):
    times = sorted(
        r["cycle_ms"] for r in runs if r["status"] in {"completed", "cycle_timeout"}
    )
    count = len(runs)
    first = sum(r["first_success"] for r in runs)
    retries = sum(r["attempt_count"] == 2 for r in runs)
    retry_success = sum(r["retry_success"] for r in runs)
    complete = sum(r["complete_success"] for r in runs)
    return {
        "tasks": count, "first_success": first, "first_rate": first / count if count else None,
        "retry_attempts": retries, "retry_success": retry_success,
        "retry_rate": retry_success / retries if retries else None,
        "complete_success": complete, "complete_rate": complete / count if count else None,
        "failed_tasks": count - complete,
        "grasp_misses": sum(r.get("grasp_misses", 0) for r in runs),
        "skipped": sum(r["status"] == "skipped_grasp" for r in runs),
        "cycle_timeouts": sum(r["status"] == "cycle_timeout" for r in runs),
        "manual_required": sum(r["manual_required"] for r in runs),
        "manual_interventions": sum(r["manual_interventions"] for r in runs),
        "cycle_samples": len(times),
        "cycle_p50_ms": times[ceil(len(times) * .50) - 1] if times else None,
        "cycle_p95_ms": times[ceil(len(times) * .95) - 1] if times else None,
        "cycle_max_ms": times[-1] if times else None,
    }
