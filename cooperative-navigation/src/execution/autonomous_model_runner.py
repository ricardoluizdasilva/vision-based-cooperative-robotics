"""V420.4.3.5 - Autonomous model mission runner.

Model execution and simulated KRCP communication only.
No physical movement or visual stop certification.
"""

from src.execution.autonomous_mission_session import (
    AutonomousMissionSession,
)


class AutonomousModelRunner:

    ACTIONS = frozenset({
        "FORWARD",
        "TURN_LEFT",
        "TURN_RIGHT",
    })

    def __init__(
        self,
        session,
        *,
        maximum_actions=10,
    ):

        if type(session) is not AutonomousMissionSession:
            raise TypeError("MISSION_SESSION_REQUIRED")

        if (
            type(maximum_actions) is not int
            or not 1 <= maximum_actions <= 100
        ):
            raise ValueError("INVALID_ACTION_LIMIT")

        self.session = session
        self.maximum_actions = maximum_actions

        self.steps = []
        self.completed = False
        self.started = False
        self.fault_reason = None
        self.final_pose = None

    def run(
        self,
        manager,
        initial_pose,
        thymio_position,
        *,
        mission_id,
    ):

        if self.started:
            raise RuntimeError("RUNNER_REUSE_FORBIDDEN")

        self.started = True

        pose = initial_pose

        try:

            self.session.connect()
            self.session.start_mission(mission_id)

            for index in range(self.maximum_actions + 1):

                self.session.check_communication()

                decision = manager.next_step(
                    pose,
                    thymio_position,
                )

                action = decision["action"]

                if decision.get(
                    "navigation_authorized"
                ) is not False:

                    raise RuntimeError(
                        "UNEXPECTED_NAVIGATION_AUTHORIZATION"
                    )

                if manager.completed:

                    if action != "GOAL_REACHED":
                        raise RuntimeError(
                            "INVALID_COMPLETION_DECISION"
                        )

                    self.session.complete_mission(
                        simulated_goal_verified=True,
                    )

                    self.completed = True
                    self.final_pose = pose

                    return self.status()

                if action not in self.ACTIONS:
                    raise RuntimeError("INVALID_MODEL_ACTION")

                if index >= self.maximum_actions:
                    raise RuntimeError("ACTION_LIMIT_REACHED")

                predicted_pose = type(initial_pose)(
                    **decision["predicted_pose"]
                )

                response = self.session.request_action(
                    action,
                    simulated_perception_valid=True,
                )

                self.session.verify_action(
                    simulated_stop_verified=True,
                )

                self.steps.append({
                    "index": index + 1,
                    "action": action,
                    "command_id": response["command_id"],
                    "decision": decision,
                    "verification_mode": "MODEL_ONLY",
                })

                pose = predicted_pose

            raise RuntimeError("MISSION_INCOMPLETE")

        except BaseException as exc:

            self.fault_reason = str(exc)

            self.session.fail(self.fault_reason)

            raise

        finally:

            self.session.close()

    def status(self):

        return {
            "version": "V420.4.3.5",
            "mode": "MODEL_ONLY_KRCP_SIMULATION",
            "started": self.started,
            "completed": self.completed,
            "maximum_actions": self.maximum_actions,
            "total_actions": len(self.steps),
            "steps": list(self.steps),
            "fault_reason": self.fault_reason,
            "session": self.session.status(),
            "physical_commands_sent": 0,
            "physical_motion_enabled": False,
            "navigation_authorized": False,
        }
