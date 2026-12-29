import time
from abc import ABC, abstractmethod
from dataclasses import dataclass
from threading import Thread

from simple_pid import PID

from simulator.robots.softwares_base.software_config import SoftwareConfig
from simulator.robots.softwares_base.wifi_driver_software import WifiDriverSoftware


@dataclass
class SoftwareResources:
    software: SoftwareBase
    software_config: SoftwareConfig
    motors_speeds: list[float]
    motors_consigns: list[float]


class SoftwareBase(Thread, ABC):
    def __init__(self, config: SoftwareConfig, motors_speeds: list[float], motors_consigns: list[float], num_motors: int) -> None:
        super().__init__(daemon=True)
        self.config = config

        self.wifi_driver = WifiDriverSoftware(self.config.wifi)

        self.pids = tuple(PID(Kp=5, Ki=20, Kd=0, sample_time=0.02, output_limits=(0, 255)) for _ in range(num_motors))

        self.motors_consigns = motors_consigns
        self.motors_speeds = motors_speeds

    def init(self):
        self.wifi_driver.init()

    @abstractmethod
    def calculate_motor_consigns(self, command_x: float, command_y: float, command_rotation: float) -> list[float]:
        pass

    def run(self):
        while True:
            try:
                commands = self.wifi_driver.receive_wifi_data()
            except OSError:
                self.wifi_driver.close_client()
                self.motors_consigns[:] = [0.0] * len(self.motors_consigns)
                continue

            if commands is None:
                time.sleep(0.001)
                continue

            command_x, command_y, command_rotation = commands

            command_x = max(min(command_x, self.config.max_command), -self.config.max_command)
            command_y = max(min(command_y, self.config.max_command), -self.config.max_command)
            command_rotation = max(min(command_rotation, self.config.max_command), -self.config.max_command)

            scale = self.config.max_motor_speed / self.config.max_command
            command_x *= scale
            command_y *= scale
            command_rotation *= scale

            motors_consigns = self.calculate_motor_consigns(command_x, command_y, command_rotation)

            for pid, consign in zip(self.pids, motors_consigns):
                pid.setpoint = abs(consign)

            self.motors_consigns[:] = motors_consigns