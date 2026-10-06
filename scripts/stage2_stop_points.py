#!/usr/bin/env python3
"""Driver parameters for one Stage 2 recording, printed as the one-line params.json.
Both drivers read speed and stop point as ROS parameters at start-up (ego_vehicle_driver: speed, stop_x in
world x; crossing_vehicle_driver: speed, stop_odom_x in its own odometry, which starts at 0 wherever the
SUV is placed). The stop points keep the committed 0.75 m wall clearance at any commanded speed v:
coasting distance at the plugins' 0.1 m/s^2 deceleration is v^2 / (2 * 0.1) = 5 v^2, and both vehicles'
footprints reach 0.3812 m ahead of base_link; the inner wall faces are at x = +-10.0.
  ego stop_x        = 10 - 0.3812 - 0.75 - 5 v_ego^2
  SUV stop world x  = -10 + 0.3812 + 0.75 + 5 v_suv^2,   stop_odom_x = suv_x0 - SUV stop world x
Measured (dry runs 2026-10-06): clearance 0.711 m (ego, 0.7 m/s) and 0.721 m (SUV, 0.8 m/s), the
shortfall being the stop trigger firing up to one 30 Hz odometry sample late.
Usage: stage2_stop_points.py suv <suv_speed> <suv_x0> <suv_y0> <ego_speed> | nosuv <ego_speed>
"""
import json, sys


def main():
    a = sys.argv[1:]
    if a[:1] == ['suv'] and len(a) == 5:
        sv, sx, sy, ev = map(float, a[1:])
    elif a[:1] == ['nosuv'] and len(a) == 2:
        ev = float(a[1])
    else:
        sys.exit(__doc__.strip().splitlines()[-1])
    p = {'mode': a[0]}
    if a[0] == 'suv':
        stop_w = round(-10 + 0.3812 + 0.75 + 5 * sv ** 2, 3)
        p.update(suv_speed=sv, suv_x0=sx, suv_y0=sy)
    p.update(ego_speed=ev, ego_stop_x=round(10 - 0.3812 - 0.75 - 5 * ev ** 2, 3))
    if a[0] == 'suv':
        p.update(suv_stop_world_x=stop_w, suv_stop_odom_x=round(sx - stop_w, 3))
    print(json.dumps(p))


if __name__ == '__main__':
    main()
