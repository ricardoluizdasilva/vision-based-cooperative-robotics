"""V415.3 - Common bench executor interface.

Interface definition only.
No physical hardware initialization.
"""

from typing import Protocol, runtime_checkable


@runtime_checkable
class BenchExecutorInterface(Protocol):

    @property
    def healthy(self) -> bool:
        ...

    def status(self) -> dict:
        ...

    def heartbeat(self) -> bool:
        ...

    def arm(self) -> bool:
        ...

    def move(
        self,
        left: int,
        right: int,
        duration_ms: int,
    ) -> bool:
        ...

    def stop(self) -> bool:
        ...

    def disarm(self) -> bool:
        ...

    def reset(self) -> bool:
        ...

    def disconnect(self):
        ...
