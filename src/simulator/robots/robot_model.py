from abc import ABC, abstractmethod

import mujoco

from simulator.robots.softwares_base.software import SoftwareResources


class RobotModelBase(ABC):
    @abstractmethod
    def assemble(self, sim_spec: mujoco.MjSpec) -> mujoco.MjSpec:
        pass

    @abstractmethod
    def get_software(self) -> SoftwareResources:
        pass