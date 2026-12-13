"""V407.2 - Thymio physical communication diagnostics."""

import sys
import time

from pathlib import Path


LEGACY = Path(
    "/dados/projetos/mestrado_ai_estudos/"
    "robotica_visao/thymio_autonomo"
)

LEGACY_NAVIGATION = LEGACY / "src/navegacao"


class ThymioPhysicalAdapter:

    def __init__(self):

        self.controller = None

        self.connected = False
        self.fault_latched = False

        self.navigation_authorized = False

    def connect(self):

        if self.fault_latched:
            raise RuntimeError("FAULT_LATCHED")

        if self.controller is not None:
            raise RuntimeError("SESSION_ALREADY_CREATED")

        if not LEGACY_NAVIGATION.is_dir():
            raise FileNotFoundError(LEGACY_NAVIGATION)

        sys.path.insert(
            0, str(LEGACY_NAVIGATION)
        )

        from controlar_thymio_watchdog import (
            ControladorThymioWatchdog,
        )

        self.controller = ControladorThymioWatchdog()

        try:

            self.controller.ligar()

            self.connected = True

            return self.status()

        except BaseException:

            self.fault_latched = True

            raise

    def status(self):

        if not self.connected:
            raise RuntimeError("NOT_CONNECTED")

        if self.fault_latched:
            raise RuntimeError("FAULT_LATCHED")

        try:

            motor_state = (
                self.controller.verificar_imobilidade()
            )

        except BaseException:

            self.fault_latched = True
            raise

        stopped = (
            motor_state["left_target"] == 0
            and motor_state["right_target"] == 0
            and motor_state["left_speed"] == 0
            and motor_state["right_speed"] == 0
        )

        return {
            "robot_id": "0",
            "robot_name": "Thymio",
            "baseline": "V308",
            "connected": True,
            "state": "DIAGNOSTIC_ONLY",
            "executor_loaded": (
                self.controller.executor_carregado
            ),
            "stopped": stopped,
            "motor_state": motor_state,
            "timestamp_boottime_ns": (
                time.clock_gettime_ns(
                    time.CLOCK_BOOTTIME
                )
            ),
            "navigation_authorized": False,
        }

    def arm(self):

        raise RuntimeError(
            "PHYSICAL_ARM_DISABLED"
        )

    def move(self, command):

        raise RuntimeError(
            "PHYSICAL_MOVEMENT_DISABLED"
        )

    def stop(self):

        self.fault_latched = True

        if self.controller is not None:

            self.controller.parar()

    def close(self):

        self.fault_latched = True

        try:

            if self.controller is not None:

                try:
                    self.controller.parar()

                finally:
                    self.controller.fechar()

        finally:

            self.connected = False
