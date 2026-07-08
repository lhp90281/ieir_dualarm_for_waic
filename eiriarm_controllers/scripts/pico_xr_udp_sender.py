#!/usr/bin/env python3
"""Read Pico/XRoboToolkit state and stream it as UDP JSON."""

import argparse
import json
import socket
import sys
import time


def _as_list(value):
    try:
        return [float(x) for x in value]
    except Exception:
        return []


def _serial_to_str(value):
    if isinstance(value, bytes):
        return value.decode("utf-8", errors="replace")
    return str(value)


def _safe_call(fn, default=None):
    try:
        return fn()
    except Exception:
        return default


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=15050)
    parser.add_argument("--rate", type=float, default=60.0)
    parser.add_argument("--tracker-log-period", type=float, default=2.0)
    args = parser.parse_args()

    try:
        import xrobotoolkit_sdk as xrt
    except ModuleNotFoundError as exc:
        print(
            "ERROR: cannot import xrobotoolkit_sdk. Activate/install the XR SDK "
            "inside the pico_remote conda environment first.",
            file=sys.stderr,
        )
        raise exc

    xrt.init()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    period = 1.0 / max(args.rate, 1.0)
    print(f"Pico XR UDP sender -> {args.host}:{args.port} @ {args.rate:.1f} Hz")
    last_tracker_serials = None
    last_empty_tracker_log = 0.0

    try:
        while True:
            trackers = {}
            num_trackers = int(xrt.num_motion_data_available())
            if num_trackers > 0:
                poses = xrt.get_motion_tracker_pose()
                velocities = xrt.get_motion_tracker_velocity()
                accelerations = xrt.get_motion_tracker_acceleration()
                serials = xrt.get_motion_tracker_serial_numbers()
                for i in range(num_trackers):
                    serial = _serial_to_str(serials[i])
                    trackers[serial] = {
                        "pose": _as_list(poses[i]),
                        "velocity": _as_list(velocities[i]),
                        "acceleration": _as_list(accelerations[i]),
                    }
            tracker_serials = sorted(trackers.keys())
            if tracker_serials != last_tracker_serials:
                if tracker_serials:
                    print(f"motion trackers: {tracker_serials}", flush=True)
                else:
                    print(
                        "motion trackers: [] "
                        "(SDK num_motion_data_available() returned 0)",
                        flush=True)
                    last_empty_tracker_log = time.time()
                last_tracker_serials = tracker_serials
            elif not tracker_serials:
                now = time.time()
                if now - last_empty_tracker_log >= max(args.tracker_log_period, 0.5):
                    print(
                        "motion trackers: [] "
                        "(still no tracker data from XR SDK)",
                        flush=True)
                    last_empty_tracker_log = now

            packet = {
                "timestamp_ns": int(xrt.get_time_stamp_ns()),
                "controllers": {
                    "left": {
                        "pose": _as_list(xrt.get_left_controller_pose()),
                        "grip": float(xrt.get_left_grip()),
                        "trigger": float(xrt.get_left_trigger()),
                        "axis": _as_list(_safe_call(xrt.get_left_axis, [0.0, 0.0])),
                        "axis_click": bool(_safe_call(xrt.get_left_axis_click, False)),
                    },
                    "right": {
                        "pose": _as_list(xrt.get_right_controller_pose()),
                        "grip": float(xrt.get_right_grip()),
                        "trigger": float(xrt.get_right_trigger()),
                        "axis": _as_list(_safe_call(xrt.get_right_axis, [0.0, 0.0])),
                        "axis_click": bool(_safe_call(xrt.get_right_axis_click, False)),
                    },
                },
                "buttons": {
                    "A": bool(xrt.get_A_button()),
                    "B": bool(xrt.get_B_button()),
                    "X": bool(xrt.get_X_button()),
                    "Y": bool(xrt.get_Y_button()),
                },
                "trackers": trackers,
            }
            sock.sendto(json.dumps(packet).encode("utf-8"), (args.host, args.port))
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            xrt.close()
        except Exception:
            pass
        sock.close()
        print("Pico XR UDP sender stopped")


if __name__ == "__main__":
    main()
