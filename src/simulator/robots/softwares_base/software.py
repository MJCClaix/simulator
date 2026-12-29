from abc import ABC, abstractmethod
from dataclasses import dataclass
from threading import Thread

import mujoco
from mujoco_robot_devices import attach_interrupt

from simulator.robots.softwares_base.motor_regulator import MotorRegulator
from simulator.robots.softwares_base.software_config import SoftwareConfig
from simulator.robots.softwares_base.wifi_driver_software import WifiDriverSoftware


@dataclass
class SoftwareResources:
    software: SoftwareBase
    software_config: SoftwareConfig
    reduction_ratio: float  # tours moteur par tour de roue
    # Listes partagées avec le simulateur : modifier leur contenu, ne jamais les remplacer
    motors_commands: list[float]  # commandes PWM signées (-255 à 255), écrites par le logiciel
    sim_clock: list[float]  # temps simulé (s) dans un seul élément, écrit par le simulateur


class SoftwareBase(Thread, ABC):
    def __init__(self, config: SoftwareConfig, motor_pulses_per_revolution, motors_commands: list[float], sim_clock: list[float]) -> None:
        super().__init__(daemon=True)
        self.config = config

        self.wifi_driver = WifiDriverSoftware(self.config.wifi)

        # Les PID suivent le temps simulé : la régulation reste juste si la simulation ralentit
        self.motors_regulators = tuple(
            MotorRegulator(motor_pulses_per_revolution, sim_clock, motors_commands, i)
            for i in range(len(motors_commands))
        )

        self.motors_commands = motors_commands

    def init(self):
        self.wifi_driver.init()

    def attach_encoders(self, sim_data: mujoco.MjData) -> None:
        """Attache l'on_pulse de chaque boucle de régulation au codeur de son moteur"""
        # Le régulateur n°i commande sim_data.ctrl[i], donc l'actionneur n°i
        for motor_id, motor_regulator in enumerate(self.motors_regulators):
            attach_interrupt(sim_data, motor_id, motor_regulator.on_pulse)

    @abstractmethod
    def calculate_motor_consigns(self, command_x: float, command_y: float, command_rotation: float) -> list[float]:
        pass

    def run(self):
        motors_consigns = [0.0] * len(self.motors_regulators)  # vitesses voulues (tours/s moteur)

        while True:
            try:
                commands = self.wifi_driver.receive_wifi_data()
            except OSError:
                # Client déconnecté : arrêt des moteurs
                self.wifi_driver.close_client()
                motors_consigns = [0.0] * len(self.motors_regulators)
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
            for motor_regulator, consign in zip(self.motors_regulators, motors_consigns):
                motor_regulator.set_consign(consign)
                motor_regulator.execute()