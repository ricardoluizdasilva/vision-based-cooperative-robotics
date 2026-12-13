"""V420.4.4.1 - Distributed autonomous mission simulation.

Real communication and safety software.
Simulated hardware only.
No physical GPIO initialization.
"""

import argparse
import json
import threading
import time
from contextlib import ExitStack
from unittest.mock import MagicMock

from src.communication.autonomous_mission_authorization import (
    AutonomousMissionAuthorization,
)
from src.communication.autonomous_mission_coordinator import (
    AutonomousMissionCoordinator,
)
from src.communication.autonomous_mission_safety_guard import (
    AutonomousMissionSafetyGuard,
)
from src.communication.autonomous_mission_supervisor import (
    AutonomousMissionSupervisor,
)
from src.communication.live_temporal_protocol import (
    LiveTemporalProtocol,
)
from src.communication.live_temporal_server import (
    LiveTemporalServer,
)
from src.communication.navigation_executor_state import (
    NavigationExecutorState,
)
from src.communication.navigation_safety_bridge import (
    NavigationSafetyBridge,
)
from src.communication.supervised_autonomous_mission import (
    SupervisedAutonomousMission,
)
from src.control.guarded_executor import WatchdogAdapter
from src.control.power_monitor import PowerMonitor
from src.control.safety_executor import (
    SafetyExecutor,
    SafetySupervisorAdapter,
)
from src.control.watchdog import Watchdog


class SimulationMissionServer(LiveTemporalServer):

    def __init__(
        self,
        protocol,
        supervisor,
        mission_id,
        *,
        port,
    ):
        super().__init__(
            protocol=protocol,
            port=port,
        )

        self.supervisor = supervisor
        self.mission_id = mission_id
        self.authorization_deadline = time.monotonic() + 30.0

    def _handle_client(self, conn, addr):

        try:
            if time.monotonic() >= self.authorization_deadline:
                raise RuntimeError(
                    "LOCAL_SIMULATION_AUTHORIZATION_EXPIRED"
                )

            self.supervisor.start()

            accepted, reason = (
                self.protocol.mission.authorize_local(
                    self.mission_id,
                    operator_confirmed=True,
                )
            )

            if not accepted:
                raise RuntimeError(reason)

            print("CLIENT ACCEPTED:", addr, flush=True)
            print("LOCAL SIMULATION AUTHORIZATION: PASS", flush=True)

            return super()._handle_client(conn, addr)

        except BaseException:

            self.protocol.fail_session(
                "SIMULATION_SESSION_FAILED"
            )

            raise

        finally:
            self.shutdown()


def wait_for_safety(executor, primary, secondary, power):

    deadline = time.monotonic() + 2.0

    while time.monotonic() < deadline:

        state = executor.status()

        if (
            state["supervision_valid"]
            and primary.status()["running"]
            and primary.status()["cycles"] > 0
            and secondary.status()["running"]
            and secondary.status()["cycles"] > 0
            and power.status()["healthy"]
        ):
            return

        time.sleep(0.001)

    raise RuntimeError("SAFETY_STARTUP_TIMEOUT")


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument("--mission-id", required=True)

    parser.add_argument(
        "--maximum-pulses",
        type=int,
        default=1,
        choices=(1,),
        metavar="1",
    )

    parser.add_argument(
        "--port",
        type=int,
        default=18769,
    )

    args = parser.parse_args()

    if not 1 <= args.port <= 65535:
        parser.error("INVALID_PORT")

    if not AutonomousMissionAuthorization.valid_id(
        args.mission_id
    ):
        parser.error("INVALID_MISSION_ID")

    print("=" * 65)
    print("V420.4.5b TEMPORAL SIMULATION SERVER")
    print("MODE: SIMULATION ONLY")
    print("MISSION ID:", args.mission_id)
    print("MAXIMUM SIMULATED PULSES:", args.maximum_pulses)
    print("PHYSICAL MOTION ENABLED: False")
    print("=" * 65)

    confirmation = input(
        "Type SIMULATION ONLY to authorize this test: "
    )

    if confirmation != "SIMULATION ONLY":
        raise RuntimeError("LOCAL_CONFIRMATION_DENIED")

    with ExitStack() as stack:

        motor = MagicMock()

        executor = SafetyExecutor(
            motor_factory=lambda: motor,
            watchdog_timeout=0.5,
            supervision_timeout=0.05,
        )

        stack.callback(executor.close)
        executor.start()

        primary = Watchdog(
            WatchdogAdapter(executor),
            interval_s=0.01,
        )

        stack.callback(primary.stop)
        primary.start()

        power = PowerMonitor(
            on_fault=executor.power_fault,
            reader=lambda: 0,
            interval_s=0.01,
        )

        stack.callback(power.stop)
        power.start()

        secondary = Watchdog(
            SafetySupervisorAdapter(executor),
            interval_s=0.01,
        )

        stack.callback(secondary.stop)
        secondary.start()

        wait_for_safety(
            executor, primary, secondary, power
        )

        executor.enable_safety(power, secondary)

        authorization = AutonomousMissionAuthorization(
            maximum_pulses=args.maximum_pulses,
            mission_timeout_s=60.0,
        )

        bridge = NavigationSafetyBridge(executor)
        observed = NavigationExecutorState(bridge)

        guard = AutonomousMissionSafetyGuard(
            authorization,
            observed,
            bridge,
        )

        if observed.read()["disarmed"] is not True:
            raise RuntimeError("EXECUTOR_NOT_DISARMED")

        supervisor = AutonomousMissionSupervisor(
            guard,
            interval_s=0.02,
            heartbeat_timeout_s=0.5,
        )

        stack.callback(supervisor.stop)

        coordinator = AutonomousMissionCoordinator(
            authorization
        )

        mission = SupervisedAutonomousMission(
            coordinator,
            supervisor,
        )

        protocol = LiveTemporalProtocol(
            mission,
            mission_id=args.mission_id,
            operator_confirmed=True,
        )

        server = SimulationMissionServer(
            protocol,
            supervisor,
            args.mission_id,
            port=args.port,
        )

        stack.callback(server.shutdown)

        timer = threading.Timer(
            90.0,
            server.shutdown,
        )

        timer.start()

        stack.callback(timer.join, 2.0)
        stack.callback(timer.cancel)

        print("SAFETY INITIALIZATION: PASS", flush=True)
        print(
            f"SERVER STARTING: 127.0.0.1:{args.port}",
            flush=True,
        )
        print(
            "Connect client within 30 seconds.",
            flush=True,
        )

        try:
            server.serve_forever()

        finally:
            server.shutdown()
            supervisor.stop()

            model_state = authorization.status()

            report = {
                "version": "V420.4.5b",
                "mode": "DISTRIBUTED_SIMULATION_ONLY",
                "authorization": model_state,
                "temporal": protocol.temporal.status(),
                "temporal_consumed": protocol.temporal.consumed,
                "supervisor": supervisor.status(),
                "mock_motor_move_calls": motor.move.call_count,
                "physical_commands_sent": 0,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }

            report["result"] = (
                "PASS"
                if (
                    model_state["completed"] is True
                    and model_state["fault_reason"] is None
                    and motor.move.call_count == 0
                )
                else "INCOMPLETE_OR_REVOKED"
            )

            print(json.dumps(report, indent=2), flush=True)

            motor.move.assert_not_called()

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
