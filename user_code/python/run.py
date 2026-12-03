#!/usr/bin/env python3
"""Entry point for running SmartCarSim Python controllers (map1 / map2 / map3)."""

import argparse
from pathlib import Path
import sys


def main() -> None:
    parser = argparse.ArgumentParser(description="Run SmartCarSim Python UserController")
    parser.add_argument("--map", type=int, choices=[1, 2, 3], default=3,
                        help="Select controller folder user_code/python/map{1,2,3} (default: 3)")
    parser.add_argument("--host", default="127.0.0.1", help="Simulator server host")
    parser.add_argument("--port", type=int, default=9000, help="Simulator server port")
    args = parser.parse_args()

    py_root = Path(__file__).resolve().parent
    sdk_dir = py_root.parent.parent / "sdk" / "python"
    map_dir = py_root / f"map{args.map}"

    sys.path.insert(0, str(sdk_dir))
    sys.path.insert(0, str(map_dir))

    from mini_ros import run_controller  # noqa: E402
    from my_controller import MyController  # noqa: E402

    run_controller(MyController, host=args.host, port=args.port)


if __name__ == "__main__":
    main()
