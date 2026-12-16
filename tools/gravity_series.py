"""Gripper calibration design and offline path checks. No serial access."""
from statistics import median

from arm2.kinematics import fk, from_ticks
from arm2.planning import plan

PILOT = ("322", "321", "121", "122")
HOLDOUT = {"221", "222", "111", "132", "312", "331"}
EXPANSION = ("332", "232", "231", "131", "112", "212", "211", "311")
LEVELS = ((1937, 2017, 2097), (1969, 1989, 2009), (2459, 2659))


def design():
    for block, code in enumerate(PILOT + EXPANSION):
        for repeat in range(3):
            for d in (-1, 1):
                yield code, repeat + 1, d * (-1)**(block + repeat)


def target(base, drive, code, direction, setup, approach=20):
    if approach not in (20, 40):
        raise ValueError("invalid approach")
    if code not in PILOT + EXPANSION or direction not in (-1, 1):
        raise ValueError("invalid condition")
    s, e, w = [levels[int(k)-1] for levels, k in zip(LEVELS, code)]
    goal = base.copy()
    if setup:
        goal[1:5] = [s, base[1]+base[2]-s, e-approach*direction, w]
    else:
        if (e-base[3])*direction <= 0:
            raise ValueError("wrong approach side")
        goal[3] = e
    changes = [b-a for a,b in zip(base,goal)]
    if max(map(abs, changes)) > 150:
        raise ValueError("split repositioning required")
    for p in (base, goal, drive, [a+b for a,b in zip(drive,changes)]):
        if any(abs(x-y)>m for x,y,m in zip(p,[2047,2047,2049,2047,2559,2514],
                                            [160,160,160,160,160,10])):
            raise ValueError("outside verified window")
    return goal


def static_result(samples, direction):
    start = next(r["data"] for r in samples if r["op"]=="trajectory_begin")
    end = next(r["data"] for r in samples if r["op"]=="poll" and r["data"]["traj"]=="completed")
    group = []
    for row in samples:
        if row["op"] != "status":
            continue
        s = row["data"]
        if s["trajectory"]["id"] != start["id"] or s["lease"]:
            continue
        stop = s["stop_evidence"]
        if not (s["stationary"] and s["feedback_valid"] and not s["fault_active"]
                and stop and stop["verified"] and stop["mask"]==63):
            raise ValueError("unverified stop")
        dt = s["samples"][3]["at_ms"]-stop["verified_at"]
        if 3000 <= dt <= 5000:
            group.append(s["positions"][3])
    if len(group)<3:
        raise ValueError("short window")
    p = median(group)
    if (p-start["p"][3])*direction <= 0:
        raise ValueError("no directional motion")
    return p, p-end["target"][3], p-end["goal"][3]


def preview(approach=20):
    base = [2049,2056,2050,2072,2559,2510]
    drive = [2047,2047,2049,2047,2559,2514]
    for code, _, sign in design():
        for setup in (True, False):
            while True:
                try:
                    goal = target(base,drive,code,sign,setup,approach)
                    break
                except ValueError as exc:
                    if str(exc) != "split repositioning required":
                        raise
                    middle = base.copy()
                    middle[1:5] = [2017, sum(base[1:3])-2017, 1989, 2559]
                    if middle == base:
                        raise
                    yield base, middle, drive
                    drive = [g+b-a for g,a,b in zip(drive,base,middle)]
                    base = middle
            yield base, goal, drive
            drive = [g+b-a for g,a,b in zip(drive,base,goal)]
            base = goal


if __name__ == "__main__":
    xyz = []
    for start, goal, drive in preview():
        points = plan(start,"movej",dict(q=from_ticks(goal)),drive=drive)
        assert points[-1]["targets"] == goal
        xyz.extend(fk(from_ticks(p["targets"]))[:3] for p in points)
    print(len(list(design())),len(xyz),[(min(v),max(v)) for v in zip(*xyz)])
