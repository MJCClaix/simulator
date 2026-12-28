from simulator.robots.softwares_base.software import SoftwareBase


class Software2026(SoftwareBase):
    def calculate_motor_consigns(self, command_x: float, command_y: float, command_rotation: float) -> list[float]:
        motor1_consign = -command_x - command_y + command_rotation
        motor2_consign = command_x + command_y + command_rotation
        motor3_consign = command_x - command_y + command_rotation
        motor4_consign = -command_x + command_y + command_rotation

        max_motor_consign = max(abs(motor1_consign), abs(motor2_consign), abs(motor3_consign), abs(motor4_consign))
        if max_motor_consign > self.config.max_motor_consign:
            correction = self.config.max_motor_consign / max_motor_consign
            motor1_consign *= correction
            motor2_consign *= correction
            motor3_consign *= correction
            motor4_consign *= correction

        return [motor1_consign, motor2_consign, motor3_consign, motor4_consign]