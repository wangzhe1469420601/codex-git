"""Deterministic fixtures for the fixed-station workflow. No device transport."""

from dataclasses import dataclass, field


DURATION_MS = {
    "prepare": 300, "approach": 1800, "descend_pick": 1200, "grasp": 700,
    "grasp_verify": 300, "retry_lift": 500, "retry_open": 400, "retry_descend": 500,
    "skip_open": 400, "skip_retreat": 1200, "lift": 1400, "lift_hold": 3000,
    "transfer": 3500, "descend_place": 1400, "release": 600, "verify_place": 3000,
    "retreat": 1200, "return_initial": 1700, "stop_and_snapshot": 100,
}


@dataclass(frozen=True)
class Result:
    code: str = "ok"
    actual: dict = field(default_factory=dict)


@dataclass
class Scene:
    stations: dict
    held: str | None = None
    gripper_open: bool = True
    source_upright: bool = True


@dataclass
class Simulator:
    sample_id: str
    scene: Scene
    source: str = "A"
    destination: str = "B"
    misses: int = 0
    fault_at: str | None = None
    fault_code: str = "position_timeout"
    slow_ms: int = 0
    retry_path_verified: bool = True
    stop_works: bool = True
    elapsed_ms: int = 0

    def execute(self, phase, attempt):
        self.elapsed_ms += DURATION_MS[phase]
        if phase == self.fault_at:
            return Result(self.fault_code, {"device_known": False})
        if phase == "prepare":
            return Result(actual={
                "at_initial": True, "source_sample": self.scene.stations.get(self.source),
                "destination_empty": self.scene.stations.get(self.destination) is None,
                "gripper_empty": self.scene.held is None,
                "gripper_open": self.scene.gripper_open,
                "source_upright": self.scene.source_upright,
            })
        if phase == "grasp":
            self.scene.gripper_open = False
            return Result(actual={"closure_acknowledged": True})
        if phase == "grasp_verify" and attempt <= self.misses:
            return Result("grasp_missed", {
                "device_known": True, "at_pick": True, "sample_at_source": self.scene.stations.get(self.source),
                "upright": True, "gripper_empty": True,
                "retry_path_verified": self.retry_path_verified,
                "skip_path_verified": self.retry_path_verified,
            })
        if phase == "grasp_verify":
            return Result(actual={
                "gripper_ticks": 2180, "load_raw": 156, "current_raw": 20,
                "telemetry_fresh": True, "contact_in_calibrated_band": True,
            })
        if phase == "retry_lift":
            return Result(actual={"delta_z_mm": 10})
        if phase in {"retry_open", "skip_open"}:
            self.scene.gripper_open = True
            return Result(actual={"gripper_open": True, "contact_unlocked": True})
        if phase == "lift":
            self.scene.held = self.scene.stations.pop(self.source, None)
            return Result(actual={"lift_mm": 35, "sample_followed": self.scene.held})
        if phase in {"lift_hold", "transfer", "descend_place"}:
            if phase == "transfer":
                self.elapsed_ms += self.slow_ms
            return Result(actual={
                "sample_id": self.scene.held, "no_slip": True, "at_target": True,
                "bottom_supported": phase == "descend_place",
                "stationary": phase == "lift_hold", "observed_ms": DURATION_MS[phase],
            })
        if phase == "release":
            self.scene.stations[self.destination] = self.scene.held
            self.scene.held = None
            self.scene.gripper_open = True
            return Result(actual={"gripper_open": True})
        if phase == "verify_place":
            return Result(actual={
                "sample_at_destination": self.scene.stations.get(self.destination),
                "upright": True, "stable": True, "separated": self.scene.held is None,
                "observed_ms": DURATION_MS[phase],
            })
        if phase == "retreat":
            return Result(actual={"clear_of_destination": True,
                                  "sample_at_destination": self.scene.stations.get(self.destination)})
        if phase == "skip_retreat":
            return Result(actual={"clear_of_source": True, "sample_at_source": self.scene.stations.get(self.source)})
        if phase == "return_initial":
            return Result(actual={"at_initial": True})
        if phase == "stop_and_snapshot":
            if not self.stop_works:
                return Result("stop_failure")
            return Result(actual={"stationary": True, "joints_ticks": [2000] * 6})
        return Result(actual={"at_target": True})
