"""V420.4.2.3.3 - Autonomous mission TCP server.

Single-session loopback simulation.
Physical movement is forbidden.
"""

from src.communication.autonomous_mission_protocol import (
    AutonomousMissionProtocol,
)
from src.communication.server import KRCPServer


class AutonomousMissionServer(KRCPServer):

    def __init__(
        self,
        protocol,
        *,
        host="127.0.0.1",
        port=0,
        allowed_client="127.0.0.1",
        client_timeout=1.0,
    ):

        if type(protocol) is not AutonomousMissionProtocol:
            raise TypeError("AUTONOMOUS_PROTOCOL_REQUIRED")

        if host != "127.0.0.1":
            raise ValueError("LOOPBACK_REQUIRED")

        if allowed_client != "127.0.0.1":
            raise ValueError("LOOPBACK_CLIENT_REQUIRED")

        super().__init__(
            protocol=protocol,
            host=host,
            port=port,
            allowed_client=allowed_client,
            client_timeout=client_timeout,
        )

    def _process_frame(self, frame, history):

        response = super()._process_frame(
            frame,
            history,
        )

        if response["status"] == "ERROR":

            self.protocol.fail_session(
                response["payload"].get(
                    "code",
                    "TCP_PROTOCOL_ERROR",
                )
            )

        return response

    def _handle_client(self, conn, addr):

        try:
            return super()._handle_client(
                conn,
                addr,
            )

        finally:
            try:
                self.protocol.invalidate_session()

            finally:
                self.shutdown()
