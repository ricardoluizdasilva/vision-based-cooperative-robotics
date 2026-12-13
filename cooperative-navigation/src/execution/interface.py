"""Common executor interface."""

from abc import ABC, abstractmethod


class RobotExecutor(ABC):

    @abstractmethod
    def connect(self):
        pass

    @abstractmethod
    def status(self):
        pass

    @abstractmethod
    def arm(self):
        pass

    @abstractmethod
    def move(self, command):
        pass

    @abstractmethod
    def poll(self):
        pass

    @abstractmethod
    def stop(self):
        pass

    @abstractmethod
    def disarm(self):
        pass

    @abstractmethod
    def close(self):
        pass
