"""V417.5.4 - Visual closed-loop navigation preparation.

Observation and motion proposal only.
Physical execution remains disabled.
"""

from src.navigation.incremental_controller import Waypoint


class KeyestudioClosedLoop:

    def __init__(self, feedback, navigator):

        self.feedback = feedback
        self.navigator = navigator

        self.last_observation = None
        self.last_proposal = None

    def next_step(
        self,
        waypoint,
        *,
        after_stop_ns=None,
    ):

        if not isinstance(waypoint, Waypoint):
            raise ValueError("INVALID_WAYPOINT")

        observation = self.feedback.observe(
            after_stop_ns=after_stop_ns,
        )

        proposal = self.navigator.propose(
            observation["pose"],
            waypoint,
        )

        if proposal["navigation_authorized"] is not False:
            raise RuntimeError(
                "UNEXPECTED_NAVIGATION_AUTHORIZATION"
            )

        if proposal["physical_motion_authorized"] is not False:
            raise RuntimeError(
                "UNEXPECTED_PHYSICAL_AUTHORIZATION"
            )

        result = {
            "version": "V417.5.4",
            "robot_id": "1",
            "source_session": observation["session"],
            "source_frame": observation["frame_id"],
            "sensor_timestamp_ns": (
                observation["sensor_timestamp_ns"]
            ),
            "after_stop_ns": after_stop_ns,
            "proposal": proposal,
            "physical_commands_sent": 0,
            "navigation_authorized": False,
        }

        self.last_observation = observation
        self.last_proposal = result

        return result
