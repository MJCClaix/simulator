from pydantic import BaseModel, field_validator


class RobotMotorSpecs(BaseModel):
    locking_torque: float
    no_load_speed: float  # tr/min, côté roue (après le réducteur)
    reduction_ratio: float
    base_rotor_inertia: float
    dead_zone: float
    tolerance: float  # écart de fabrication maximal sur le couple et la vitesse (0.08 : ±8 %)
    pulses_per_revolution: int

    @field_validator("locking_torque", mode="before")
    @classmethod
    def locking_pair_converter(cls, value: float) -> float:
        return value * 0.0980665


class RobotWheelSpecs(BaseModel):
    nominal_friction: float
    nominal_friction_uncertainty: float


class RobotSpecs(BaseModel):
    motors: RobotMotorSpecs
    wheels: RobotWheelSpecs
