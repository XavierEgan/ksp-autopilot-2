import argparse
from dataclasses import dataclass

@dataclass
class Args:
    roll: bool
    pitch: bool
    yaw: bool

    altitude: float
    speed: float
    rang: float = 30

def parse_args() -> Args:
    parser = argparse.ArgumentParser(
        "tools for benchmarking autopilot performance on each axis"
    )

    _ = parser.add_argument("--roll", "-r", action="store_true")
    _ = parser.add_argument("--pitch", "-p", action="store_true")
    _ = parser.add_argument("--yaw", "-y", action="store_true")

    _ = parser.add_argument("--range", "-g")
    _ = parser.add_argument("--altitude", "-a")
    _ = parser.add_argument("--speed", "-s")

    ns = parser.parse_args()

    return Args(
        roll=ns.roll,
        pitch=ns.pitch,
        yaw=ns.yaw,

        altitude=ns.altitude,
        speed=ns.speed,
        rang=ns.range
    )

def setup_autopilot(args: Args):
    

def main() -> None:
    args = parse_args()

    setup_autopilot()