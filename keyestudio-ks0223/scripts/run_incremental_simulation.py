"""V411.3 - Network integration without physical GPIO."""

import logging

from src.communication.incremental_protocol import (
    IncrementalProtocol,
    IncrementalSimulatedExecutor,
)

from src.communication.incremental_server import (
    IncrementalServer,
)


def main():

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s | %(levelname)s | %(message)s",
    )

    executor = IncrementalSimulatedExecutor()

    protocol = IncrementalProtocol(
        executor,
        max_pulses=10,
    )

    server = IncrementalServer(
        protocol=protocol,
        host="127.0.0.1",
        port=18769,
        allowed_client="127.0.0.1",
        client_timeout=3,
    )

    print("=" * 65)
    print("V411.3 - INCREMENTAL KRCP SERVER")
    print("MODE: SIMULATION_ONLY")
    print("LISTEN: 127.0.0.1:18769")
    print("MAXIMUM PULSES: 10")
    print("PHYSICAL GPIO: DISABLED")
    print("NAVIGATION AUTHORIZED: FALSE")
    print("=" * 65)

    try:

        server.serve_forever()

    except KeyboardInterrupt:

        print("CONTROLLED SHUTDOWN")

    finally:

        protocol.invalidate_session()
        server.shutdown()

        print("FINAL POLICY:", protocol.policy.status())
        print("SIMULATED MOVES:", len(executor.moves))
        print("PHYSICAL COMMANDS SENT: 0")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
