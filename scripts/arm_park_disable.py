#!/usr/bin/env python3
"""把机械臂安全收回 REST 并失能（保留刀片 J6 角度）。

用于停止 demo / 收工。已在 REST 附近则直接失能。
"""
import sys, os, time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_pick as ap
import calib_eye_to_hand as cal

PORT = "/dev/serial/by-id/usb-Robot_Embedded_Framework_REF_1.0_CDC_Interface_365D357B3334-if00"
REST = [0.0, -73.0, 180.0, 0.0, 0.0, 0.0]


def jread(ser):
    for _ in range(6):
        j = ser.joints()
        if j:
            return j
        time.sleep(0.3)
    return None


def main():
    ser = cal.agx.RefSerial(PORT)
    j = jread(ser)
    if j is None:
        print("读关节失败"); return 1
    print("当前 fw:", [round(v, 1) for v in j])
    rest = list(REST); rest[5] = round(j[5], 2)
    if np.max(np.abs(np.array(j) - np.array(rest))) > 6.0:
        print("收回 REST ...")
        for attempt in range(4):
            ser.cmd("!START", 1.5); time.sleep(1.2)
            js = ap.move_to(ser, rest, speed=15.0, timeout=60.0, park=True)
            if js is not None and np.max(np.abs(np.array(js) - np.array(rest))) < 3.0:
                print("REST 到位:", [round(v, 1) for v in js]); break
        else:
            print("!! 回 REST 失败（仍会尝试失能）")
    ok = False
    for k in range(6):
        r = ser.cmd("!DISABLE", 1.2)
        print("DISABLE:", repr(r))
        if "Disabled" in (r or ""):
            ok = True
            break
        time.sleep(0.8)
    print("DISABLE_OK" if ok else "DISABLE_REPLIES_EMPTY（以手感为准）")
    ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
