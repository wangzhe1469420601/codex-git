"""One supervised encoder increment. No automatic return or retry."""
from tools.forward_100 import trial, RUN, SerialLink, UNIFIED, require


def endpoint(axis, ticks, start, drive):
    require(axis in (11, 12, 14, 15) and type(ticks) is int
            and 1 <= abs(ticks) <= 150, "invalid_increment")
    delta = [0]*6
    delta[axis-11] = ticks
    if axis == 12:
        delta[2] = -ticks
    goal = [x+d for x,d in zip(start,delta)]
    for pose in (start, drive, goal, [x+d for x,d in zip(drive,delta)]):
        require(all(abs(x-h)<=margin for x,h,margin in zip(
            pose,[2047,2047,2049,2047,2559,2514],[160,160,160,160,160,10])),
            "outside_test_window")
    return goal


def measure(label, axis, ticks, expected):
    require(label.replace("-","").isalnum(), "label")
    def increment(start, drive):
        require(start == expected, "start_changed")
        return endpoint(axis, ticks, start, drive)

    with (RUN/(label+".jsonl")).open("x") as out:
        link = SerialLink("COM3",UNIFIED)
        try:
            link.device.write_timeout = .15
            trial(link.wire, out, increment=increment)
        finally:
            link.close()
