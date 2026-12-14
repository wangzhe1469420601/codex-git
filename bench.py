"""Measure the local simulator only, without a physical connection."""
from statistics import median
from time import perf_counter, sleep
from arm2 import Arm

if __name__ == "__main__":
    arm = Arm()
    state = arm.status()
    if not state["simulation"] or state["mode"] != "idle":
        raise RuntimeError("idle_simulator_required")
    ack, sent, out = [], [], []
    try:
        for i in range(100):
            start = perf_counter()
            direction = 1 if i < 50 else -1
            key = arm.jog(j1=2*direction, j2=direction)["id"]
            ack.append(1000*(perf_counter()-start))
            while True:
                result = arm.result(key)
                if result["first_output_ms"] is not None:
                    if "first_sent_ms" in result:
                        sent.append(result["first_sent_ms"])
                    out.append(result["first_output_ms"])
                    break
                if perf_counter()-start > .2:
                    raise TimeoutError(result)
                sleep(.002)
    finally:
        arm.stop()
    for name, values in (("ack_ms",ack),("first_sent_ms",sent),("first_simulated_output_ms",out)):
        if not values:
            continue
        print(name, "n",len(values),"median",median(values),"p95",sorted(values)[94],"max",max(values))

