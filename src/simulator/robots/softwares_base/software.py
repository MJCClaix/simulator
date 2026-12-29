import math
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
    reduction_ratio: float  # tours moteur par tour de roue
    # Listes partagées avec le simulateur : modifier leur contenu, ne jamais les remplacer
    motors_speeds: list[float]  # vitesses mesurées (tours/s moteur), écrites par le simulateur
    motors_commands: list[float]  # commandes PWM signées (-255 à 255), écrites par le logiciel
    sim_clock: list[float]  # temps simulé (s) dans un seul élément, écrit par le simulateur


class SoftwareBase(Thread, ABC):
    def __init__(self, config: SoftwareConfig, motors_speeds: list[float], motors_commands: list[float], sim_clock: list[float], num_motors: int) -> None:
        super().__init__(daemon=True)
        self.config = config

        self.wifi_driver = WifiDriverSoftware(self.config.wifi)

        # Les PID suivent le temps simulé : la régulation reste juste si la simulation ralentit
        self.pids = tuple(
            PID(Kp=5, Ki=20, Kd=0, sample_time=0.02, output_limits=(0, 255), time_fn=lambda: sim_clock[0])
            for _ in range(num_motors)
        )

        self.motors_commands = motors_commands
        self.motors_speeds = motors_speeds

    def init(self):
        self.wifi_driver.init()

    @abstractmethod
    def calculate_motor_consigns(self, command_x: float, command_y: float, command_rotation: float) -> list[float]:
        pass

    def run(self):
        motors_consigns = [0.0] * len(self.pids)  # vitesses voulues (tours/s moteur)

        while True:
            try:
                commands = self.wifi_driver.receive_wifi_data()
            except OSError:
                # Client déconnecté : arrêt des moteurs
                self.wifi_driver.close_client()
                motors_consigns = [0.0] * len(self.pids)
                commands = None

            if commands is not None:
                command_x, command_y, command_rotation = commands

                command_x = max(min(command_x, self.config.max_command), -self.config.max_command)
                command_y = max(min(command_y, self.config.max_command), -self.config.max_command)
                command_rotation = max(min(command_rotation, self.config.max_command), -self.config.max_command)

                # Mise à l'échelle : commande (±max_command) → vitesse motrice (tours/s)
                scale = self.config.max_motor_speed / self.config.max_command
                command_x *= scale
                command_y *= scale
                command_rotation *= scale

                motors_consigns = self.calculate_motor_consigns(command_x, command_y, command_rotation)

            # À chaque tour, même sans nouvelle trame : la dernière consigne reste active
            self._regulate_motors(motors_consigns)
            time.sleep(0.001)

    def _regulate_motors(self, motors_consigns: list[float]) -> None:
        """Calcule la commande PWM signée de chaque moteur à partir de sa consigne et de sa vitesse mesurée"""
        for i, (pid, consign) in enumerate(zip(self.pids, motors_consigns)):
            if consign == 0:
                # Arrêt demandé : commande coupée tout de suite et terme intégral remis à zéro
                pid.reset()
                self.motors_commands[i] = 0.0
            else:
                # Le PID régule la vitesse sans son signe, le sens est ajouté à la commande
                pid.setpoint = abs(consign)
                self.motors_commands[i] = math.copysign(pid(abs(self.motors_speeds[i])) or 0, consign)
