from pathlib import Path
import argparse
import sys

import yaml


SCRIPT_PATH = Path(__file__).resolve()
PROJECT_ROOT = SCRIPT_PATH.parents[1]
SRC_ROOT = SCRIPT_PATH.parent / "src" / "mujoco"
if str(SRC_ROOT) not in sys.path:
    sys.path.insert(0, str(SRC_ROOT))

from core import MuJoCoSim
from config import MuJoCoSimConfig

DEFAULT_ROBOT_NAME = "airbot"
CONFIG_DIR = SCRIPT_PATH.parent / "config"


def load_config(config_path: Path) -> MuJoCoSimConfig:
    if not config_path.exists():
        raise FileNotFoundError(f"MuJoCo sim config not found: {config_path}")

    with config_path.open("r", encoding="utf-8") as file:
        raw = yaml.safe_load(file)

    if not isinstance(raw, dict):
        raise ValueError(f"MuJoCo sim config must be a map: {config_path}")

    raw["package_root"] = PROJECT_ROOT / str(raw["package_root"])
    raw["source_urdf_path"] = PROJECT_ROOT / str(raw["source_urdf_path"])
    raw["temp_dir"] = PROJECT_ROOT / str(raw["temp_dir"])

    return MuJoCoSimConfig(**raw)


def resolve_config_path(robot_name: str) -> Path:
    config_path = CONFIG_DIR / f"{robot_name}.yaml"
    if not config_path.exists():
        raise FileNotFoundError(
            f"MuJoCo sim config not found for robot '{robot_name}': {config_path}"
        )
    return config_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run MuJoCo simulator for a selected robot."
    )
    parser.add_argument(
        "robot_arg",
        nargs="?",
        default=None,
        help=f"Robot config name under simulators/config (default: {DEFAULT_ROBOT_NAME}).",
    )
    parser.add_argument(
        "--robot",
        default=DEFAULT_ROBOT_NAME,
        help=f"Robot config name under simulators/config (default: {DEFAULT_ROBOT_NAME}).",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    robot_name = args.robot_arg if args.robot_arg is not None else args.robot
    config = load_config(resolve_config_path(robot_name))
    sim = MuJoCoSim(config)
    try:
        sim.run()
    except KeyboardInterrupt:
        return


if __name__ == "__main__":
    main()
