"""V404.12 - Single-trial TCP server policy."""

from src.communication.arena_protocol import ArenaProtocol
from src.communication.server import KRCPServer


class ArenaServer(KRCPServer):

    def __init__(self, protocol, **kwargs):

        if not isinstance(protocol, ArenaProtocol):
            raise TypeError("ARENA_PROTOCOL_REQUIRED")

        super().__init__(protocol=protocol, **kwargs)

    def _process_frame(self, frame, history):

        response = super()._process_frame(
            frame, history
        )

        if response["status"] == "ERROR":

            if not self.protocol.terminal:

                self.protocol.invalidate_session()

        return response

    def _handle_client(self, conn, addr):

        try:

            return super()._handle_client(conn, addr)

        finally:

            # Revoke the experimental authorization.
            # The inherited server is responsible for
            # notifying the executor of disconnection.

            with self.protocol.policy_lock:

                self.protocol.terminal = True
