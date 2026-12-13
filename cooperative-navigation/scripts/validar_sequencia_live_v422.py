"""EXP63D-B: live cooperative temporal rehearsal without actuation."""

import copy
import json
import math
import os
import subprocess

from pathlib import Path
from datetime import datetime

import simular_exp61g_v422 as g
import validar_ipc_m4_v422 as ipc

from src.navigation import conservative_supervisor_v422 as sup

from src.navigation.physical_feedback_v421 import (
    verify_stationary,
    verify_forward,
)

root = Path.cwd()
evidence = root / "evidencias/seguranca/v422"

source = evidence / (
    "exp63d_a_offline_20261212_010655_965224.json"
)

baseline = ipc.verified(
    source,
    "568ebfb4cb29fbda31be075f8b8ac795"
    "b418976436e61c7b5c581133acf732e7",
)

ipc.require(
    baseline["summary"]["nominal_pass"] == 20,
    "INVALID_OFFLINE_BASELINE",
)

ipc.require(
    baseline["summary"]["fault_tests_pass"] == 8,
    "INVALID_FAULT_BASELINE",
)

ipc.require(
    ipc.digest(Path(ipc.__file__)) ==
    "15377997af860bf714a847b6025a7f209"
    "8235275d0adee957bc82a116634d7f2",
    "IPC_SOURCE_CHANGED",
)

for name, sha in ipc.SOURCES.items():
    ipc.require(
        ipc.digest(root/name) == sha,
        "SOURCE_CHANGED:" + name,
    )

ipc.require(
    ipc.LIMITS == {"0": 6.0, "1": 8.0},
    "INVALID_POLICY",
)

ipc.require(
    sup.ADDITIONAL_MARGIN_CM == 3.0,
    "INVALID_MARGIN",
)

ipc.require(
    sup.POSITION_UNCERTAINTY_CM == 5.0,
    "INVALID_UNCERTAINTY",
)

folder = ipc.FOLDER

simulation = ipc.verified(
    folder / "measured_scene_simulation_20261211_232517_191052.json",
    "1a94bf48227d1b83bb3df2d1956701f3"
    "b69ced5d3746123a2961e712d57708a2",
)

scene = ipc.verified(
    folder / "reviewed_scene_20261211_231013_800144.json",
    "a2734db0684bb0523bb8ac7edb78007"
    "d526fe1f564b8b015b9332e0195dd8a90",
)

targets = simulation["physical_target_centers"]
observed = copy.deepcopy(targets)

for label, name in (
    ("bottle", "coca_cola"),
    ("cup", "cup"),
):
    observed[name]["measured_center_cm"] = (
        scene["target_summary"][label]["mean_contact_xy_cm"]
    )

cfg = g.load(g.CONFIG)

bodies = {
    rid: g.Footprint(*(
        cfg["robots"][rid][k]
        for k in (
            "front_cm",
            "rear_cm",
            "left_cm",
            "right_cm",
        )
    ))
    for rid in g.RIDS
}

motion = {
    rid: g.ExperimentalMotionModel(
        str(root/g.MOTION[rid])
    )
    for rid in g.RIDS
}

ipc.self_test()

ipc.require(
    input(
        "Motors physically disabled; robots at E; "
        "objects and camera checked. Type READY: "
    ) == "READY",
    "OPERATOR_CONFIRMATION_REQUIRED",
)

stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")

session = evidence / f"exp63a_ipc_exp63db_{stamp}"
session.mkdir(mode=0o700)

gate = ipc.ShadowFeedback(
    ipc.evaluate_size, ipc.LIMITS
)

child = None
frame = 0
rows = []
actions = []
error = None
pending_ack = None
reference = None


def acknowledge():

    global pending_ack

    if pending_ack is not None:

        ipc.publish(
            session / f"ack_{pending_ack:03}.json",
            {
                "frame_id": pending_ack,
                "session": session.name,
                "diagnostic_only": True,
            },
        )

        pending_ack = None


def read_next():

    global frame, pending_ack, reference

    acknowledge()

    frame += 1

    ipc.require(
        frame <= ipc.N,
        "FRAME_BUDGET_EXHAUSTED",
    )

    packet = ipc.await_file(
        session / f"frame_{frame:03}.json",
        child,
        1.2,
    )

    now = ipc.clock()
    raw = packet["row"]

    ipc.require(
        raw["session"] == session.name
        and raw["frame_id"] == frame,
        "IPC_BINDING_INVALID",
    )

    ipc.require(
        raw["sensor_timestamp_ns"]
        <= packet["published_ns"] <= now,
        "INVALID_PUBLICATION_TIME",
    )

    # Record timing even if freshness validation fails.
    age_ms = (
        now - raw["sensor_timestamp_ns"]
    ) / 1e6

    print(
        "FRAME:", frame,
        "| READ AGE MS:", round(age_ms, 3),
        flush=True,
    )

    row = gate.read(raw, now)

    pending_ack = frame

    if reference is None:
        reference = copy.deepcopy(row)
    else:
        verify_stationary(reference, row)

    rows.append(row)

    print(
        "FRAME:", frame,
        "| STATIONARY: PASS",
        flush=True,
    )

    return row


def after_cutoff(cutoff):

    while True:

        row = read_next()

        if row["sensor_timestamp_ns"] > cutoff:
            return row


def stationary_pair(cutoff):

    first = after_cutoff(cutoff)

    second = after_cutoff(
        first["sensor_timestamp_ns"] + 100_000_000
    )

    verify_stationary(first, second)

    return second


def static_check(row):

    for name, objects in (
        ("MEASURED", targets),
        ("OBSERVED", observed),
    ):

        result = sup.evaluate_static(
            row["robots"], bodies, objects
        )

        ipc.require(
            result["conservative_pass"] is True,
            "STATIC_REJECTED:" + name,
        )


try:

    env = os.environ.copy()

    env["PYTHONPATH"] = (
        str(root) + ":" + str(root/"scripts")
    )

    env.pop("PYTHONHOME", None)
    env.pop("LD_LIBRARY_PATH", None)

    child = subprocess.Popen(
        [
            "/usr/bin/python3",
            str(Path(ipc.__file__).resolve()),
            "--producer",
            str(session),
        ],
        cwd=root,
        env=env,
    )

    startup = ipc.await_file(
        session/"startup.json", child, 30
    )

    ipc.require(
        startup["session"] == session.name
        and startup["navigation_authorized"] is False,
        "STARTUP_BINDING_INVALID",
    )

    print("IPC STARTUP: PASS")

    initial = stationary_pair(ipc.clock())

    nominal = {"0": (24,27), "1": (72,39)}

    for rid in g.RIDS:

        pose = initial["robots"][rid]

        distance = math.dist(
            nominal[rid],
            (pose["x_cm"], pose["y_cm"]),
        )

        print(
            "INITIAL ROBOT:", rid,
            "| POSITION ERROR CM:", round(distance,3),
            "| HEADING:", round(pose["robot_heading_deg"],3),
        )

        ipc.require(
            distance <= 2
            and 85 <= pose["robot_heading_deg"] <= 95,
            "INITIAL_REGION_INVALID:" + rid,
        )

    static_check(initial)

    for rid, duration_ms in (("0",500), ("1",100)):

        before = stationary_pair(ipc.clock())

        static_check(before)

        predicted = g.predict(
            motion[rid],
            before["robots"][rid],
        )

        decision = {
            "robot_id": rid,
            "action": "FORWARD",
            "candidate_accepted": True,
            "predicted_pose": predicted,
            "physical_motion_authorized": False,
        }

        decisions = {}

        for name, objects in (
            ("MEASURED", targets),
            ("OBSERVED", observed),
        ):

            result = sup.evaluate_candidate(
                rid,
                before["robots"],
                copy.deepcopy(decision),
                bodies,
                objects,
            )

            ipc.require(
                result["candidate_accepted"] is True
                and result["conservative_pass"] is True
                and result["physical_motion_authorized"] is False,
                "CANDIDATE_REJECTED:" + rid + ":" + name,
            )

            decisions[name] = result

        dispatch_ns = ipc.clock()

        age_ms = (
            dispatch_ns-before["sensor_timestamp_ns"]
        ) / 1e6

        ipc.require(
            0 <= age_ms <= 500,
            "STALE_BEFORE_SIMULATED_DISPATCH",
        )

        # CORRECTION:
        # Continuous consumption instead of blocking sleep.
        # No physical actuator is instantiated or called.

        simulated_end_ns = (
            dispatch_ns + duration_ms * 1_000_000
        )

        intermediate_count = 0

        while ipc.clock() < simulated_end_ns:

            intermediate = read_next()

            verify_stationary(before, intermediate)

            static_check(intermediate)

            intermediate_count += 1

        # Logical STOP of the simulated actuator.
        # The consumer may finish processing a frame later.
        stop_ns = simulated_end_ns

        observation_delay_ms = max(
            0,
            (ipc.clock() - stop_ns) / 1e6,
        )

        cutoff = stop_ns + (
            500_000_000 if rid == "1" else 0
        )

        after = stationary_pair(cutoff)

        static_check(after)

        verify_stationary(before, after)

        # Synthetic motion is kept separate from real feedback.

        synthetic_after = copy.deepcopy(before)
        synthetic_after["robots"][rid].update(predicted)

        metrics = verify_forward(
            before,
            synthetic_after,
            rid,
        )

        action = {
            "robot_id": rid,
            "duration_ms": duration_ms,
            "before": before,
            "after": after,
            "decisions": decisions,
            "simulated_dispatch_age_ms": age_ms,
            "simulated_stop_ns": stop_ns,
            "post_stop_cutoff_ns": cutoff,
            "intermediate_frames": intermediate_count,
            "observation_delay_ms": observation_delay_ms,
            "post_stop_timestamp_pass":
                after["sensor_timestamp_ns"] > cutoff,
            "actual_stationary_pass": True,
            "synthetic_motion_metrics": metrics,
            "physical_commands_sent": 0,
            "result": "PASS",
        }

        actions.append(action)

        print(
            "ROBOT:", rid,
            "| DISPATCH AGE MS:", round(age_ms,3),
            "| INTERMEDIATE FRAMES:", intermediate_count,
            "| POST-STOP FRAME: PASS",
            "| ACTUAL STATIONARY: PASS",
            flush=True,
        )

    while frame < ipc.N:
        read_next()

    acknowledge()

    ipc.require(
        child.wait(timeout=5) == 0,
        "PRODUCER_FAILED",
    )

    print("IPC PRODUCER CLEANUP: PASS")

except (Exception, KeyboardInterrupt) as exc:

    error = repr(exc)
    print("ABORT:", error, flush=True)

finally:

    if child is not None and child.poll() is None:

        child.terminate()

        try:
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()

report = {
    "experiment": "EXP63D_B_LIVE_TEMPORAL_REHEARSAL",
    "revision": "CONTINUOUS_FEEDBACK",
    "script_sha256": ipc.digest(Path(__file__)),
    "source_sha256": ipc.digest(source),
    "frames_received": len(rows),
    "simulated_actions_completed": len(actions),
    "actions": actions,
    "rows": rows,
    "maximum_simulated_dispatch_age_ms": max(
        (a["simulated_dispatch_age_ms"] for a in actions),
        default=None,
    ),
    "real_camera_feedback": True,
    "real_monotonic_clock": True,
    "physical_motion_simulated": True,
    "remote_protocol_exercised": False,
    "physical_stopping_bound_certified": False,
    "continuous_corridor_validated": False,
    "error": error,
    "result": (
        "PASS" if error is None
        and len(actions) == 2
        and len(rows) == ipc.N
        else "FAIL"
    ),
    "operational_state_published": False,
    "physical_commands_sent": 0,
    "navigation_authorized": False,
}

output = session/"exp63db_summary.json"

ipc.publish(output, report)

print("\n========== EXP63D-B SUMMARY ==========")

print(json.dumps({
    k:v for k,v in report.items()
    if k not in ("actions","rows")
},indent=2))

print("REPORT:", output)
print("SHA256:", ipc.digest(output))

raise SystemExit(0 if report["result"] == "PASS" else 1)

