from pydantic import BaseModel

class WifiProtocolSoftwareConfig(BaseModel):
    frame_size: int
    sync1: int
    sync2: int
    device_id: int


class WifiSoftwareConfig(BaseModel):
    ip: str
    port: int
    protocol: WifiProtocolSoftwareConfig


class SoftwareConfig(BaseModel):
    wifi: WifiSoftwareConfig
    max_command: int
    max_motor_consign: int