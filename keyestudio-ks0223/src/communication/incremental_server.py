"""V411.3 - Incremental simulation TCP server."""

from src.communication.server import KRCPServer

from src.communication.incremental_protocol import (
    IncrementalProtocol,
)


class IncrementalServer(KRCPServer):

    def __init__(self, protocol, **kwargs):

        if type(protocol) is not IncrementalProtocol:
            raise TypeError(
                "INCREMENTAL_SIMULATION_PROTOCOL_REQUIRED"
            )

        super().__init__(
            protocol=protocol,
            **kwargs,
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

            self.protocol.invalidate_session()
