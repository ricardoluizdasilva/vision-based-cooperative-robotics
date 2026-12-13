"""
V402 - Keyestudio KS0223
KRCP v1.0 - Diagnostic TCP Server

No GPIO or motor operations are performed.
"""

import json
import logging
import socket
import time

HOST = "192.168.1.184"
PORT = 8765
ALLOWED_CLIENT = "192.168.1.129"

ROBOT_ID = "keyestudio"
PROTOCOL_VERSION = 1
MAX_MESSAGE_SIZE = 4096
CLIENT_TIMEOUT = 10

START_TIME = time.monotonic()

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s | %(levelname)s | %(message)s",
)

logger = logging.getLogger("KRCP")


def make_response(command_id, status, payload):
    return {
        "protocol_version": PROTOCOL_VERSION,
        "command_id": command_id,
        "robot_id": ROBOT_ID,
        "status": status,
        "payload": payload,
    }


def process_message(raw_message):
    command_id = None

    try:
        request = json.loads(raw_message.decode("utf-8"))

        if not isinstance(request, dict):
            raise ValueError("Request must be a JSON object")

        command_id = request.get("command_id")

        if not isinstance(command_id, str) or not command_id:
            raise ValueError("Invalid command_id")

        if request.get("protocol_version") != PROTOCOL_VERSION:
            raise ValueError("Unsupported protocol version")

        if request.get("robot_id") != ROBOT_ID:
            raise ValueError("Invalid robot identifier")

        command = request.get("command")

        logger.info("Command received: %s (%s)", command, command_id)

        if command == "PING":
            payload = {"response": "PONG"}

        elif command == "STATUS":
            payload = {
                "state": "DIAGNOSTIC",
                "motors_enabled": False,
                "uptime_seconds": round(time.monotonic() - START_TIME, 3),
            }

        elif command == "HEARTBEAT":
            payload = {"response": "ALIVE"}

        else:
            raise ValueError("Unsupported command")

        return make_response(command_id, "ACK", payload)

    except (ValueError, UnicodeError) as exc:
        return make_response(
            command_id,
            "ERROR",
            {"message": str(exc)},
        )


def handle_client(conn, addr):
    logger.info("Client connected: %s", addr)

    conn.settimeout(CLIENT_TIMEOUT)
    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    with conn.makefile("rb") as stream:
        while True:
            raw = stream.readline(MAX_MESSAGE_SIZE + 1)

            if not raw:
                break

            if len(raw) > MAX_MESSAGE_SIZE or not raw.endswith(b"\n"):
                logger.warning("Invalid message framing")
                break

            response = process_message(raw)

            encoded = (json.dumps(response, separators=(",", ":")) + "\n").encode(
                "utf-8"
            )

            conn.sendall(encoded)

            logger.info("Response sent: %s", response["status"])


def main():
    logger.info("Starting KRCP diagnostic server")
    logger.info("Motor control disabled")

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

        server.bind((HOST, PORT))
        server.listen(1)

        logger.info("Listening on %s:%s", HOST, PORT)

        while True:
            conn, addr = server.accept()

            with conn:
                if addr[0] != ALLOWED_CLIENT:
                    logger.warning("Rejected client: %s", addr)
                    continue

                try:
                    handle_client(conn, addr)

                except TimeoutError:
                    logger.warning("Client timeout")

                except OSError as exc:
                    logger.warning("Connection error: %s", exc)

                finally:
                    logger.info("Client disconnected")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        logger.info("Server stopped by user")
