
"""
Controlador lógico del myCobot 280 M5.
Gestiona posiciones articulares recibidas desde el PLC.
"""

from dataclasses import dataclass, field


@dataclass
class RobotState:
    joints: list[float] = field(
        default_factory=lambda: [0.0] * 6
    )
    status: int = 0
    sequence_id: int = 0


class MyCobotController:

    def __init__(self):
        self.state = RobotState()

    def update_joints(self, angles: list[float]) -> bool:
        if len(angles) != 6:
            raise ValueError("Se requieren exactamente 6 ángulos")

        if not all(isinstance(a, (int, float)) for a in angles):
            raise ValueError("Los ángulos deben ser numéricos")

        self.state.joints = [float(a) for a in angles]
        return True

    def get_state(self) -> dict:
        return {
            "joints": self.state.joints.copy(),
            "status": self.state.status,
            "sequence_id": self.state.sequence_id
        }
