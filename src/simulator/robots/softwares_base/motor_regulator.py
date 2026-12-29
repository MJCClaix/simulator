import math

from mujoco_robot_devices import Pulse
from simple_pid import PID


class MotorRegulator:
    def __init__(self, pulses_per_revolution: int, sim_clock: list[float], motors_commands: list[float], motor_command_id) -> None:
        self.pulses_per_revolution = pulses_per_revolution
        self.motors_commands = motors_commands
        self.motor_command_id = motor_command_id
        self.sim_clock = sim_clock

        self.pulse_counter = 0
        self.prev_time = 0
        self.prev_impulsion_time = 0
        self.dt = 0

        self.consign = 0

        self.pid = PID(Kp=5, Ki=20, Kd=0, sample_time=0.02, output_limits=(0, 255), time_fn=lambda: self.sim_clock[0])

    def on_pulse(self, pulse: Pulse):
        self.pulse_counter += 1

        if self.pulse_counter >= 4:
            self.pulse_counter = 0
            self.dt = pulse.time - self.prev_time
            self.prev_time = pulse.time

        self.prev_impulsion_time = pulse.time

    def set_consign(self, consign: float) -> None:
        self.consign = consign

    def execute(self):
        if self.consign == 0:
            # Arrêt demandé : commande coupée tout de suite et terme intégral remis à zéro
            self.pid.reset()
            self.motors_commands[self.motor_command_id] = 0.0
            return

        speed = 4 / self.pulses_per_revolution / self.dt if self.dt > 0 else 0

        if self.sim_clock[0] - self.prev_impulsion_time - 0.004 > min(self.sim_clock[0] - 0.004, 1):
            speed = 0
            self.dt = 0  # Oublie l'ancienne mesure : elle fausserait la vitesse au redémarrage
            self.pulse_counter = 0 # Réinitialise le compteur d'impulsion pour éviter d'avoir de la vitesse aberrante au prochain démarrage de la roue

        # Le PID régule la vitesse sans son signe, le sens est ajouté à la commande
        self.pid.setpoint = abs(self.consign)
        self.motors_commands[self.motor_command_id] = math.copysign(self.pid(speed) or 0, self.consign)