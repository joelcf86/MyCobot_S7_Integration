import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from config.settings import Settings  # noqa: E402
from robot.driver import SimulatedRobotDriver  # noqa: E402
from service.cell import RobotCell  # noqa: E402


@pytest.fixture
def cell():
    settings = Settings(
        driver="sim",
        poll_interval=0.01,
        heartbeat_timeout=1.0,
        motion_timeout=5.0,
        max_speed=100,
    )
    driver = SimulatedRobotDriver()
    driver.connect()
    robot_cell = RobotCell(settings, driver=driver)
    robot_cell._last_step = 0.0
    robot_cell._heartbeat_emitted_at = robot_cell._last_step
    robot_cell._heartbeat_at = robot_cell._last_step
    # Igual que en producción: el bloque TX arranca en 0 y un 0 no es latido.
    robot_cell._last_heartbeat = 0
    return robot_cell
