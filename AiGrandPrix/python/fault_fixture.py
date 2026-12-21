"""Trusted local fixtures for exercising the host's controller failure rules."""

from __future__ import annotations

import argparse
import sys
from threading import Event

from ai_grand_prix_sdk import PROTOCOL_VERSION, Command, Observation, Track, serve
from baseline import BaselineDriver


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", required=True, choices=("timeout", "crash", "invalid", "nonfinite"))
    parser.add_argument("--at-tick", type=int, default=0)
    options = parser.parse_args()
    if options.at_tick < 0:
        parser.error("--at-tick must be non-negative")
    pipe = sys.stdout.buffer

    def make_driver(car_id: str, track: Track):
        baseline = BaselineDriver(track, "pit" if car_id == "car-01" else "stay")

        def drive(observation: Observation) -> Command:
            tick = observation["tick"]
            if tick < options.at_tick:
                return baseline(observation)
            if options.mode == "crash":
                raise SystemExit(17)
            if options.mode == "invalid":
                return Command(1.5, 1.0, 0.0)
            if options.mode == "nonfinite":
                pipe.write((
                    f'{{"type":"command","version":{PROTOCOL_VERSION},"tick":{tick},'
                    '"steering":1e999,"throttle":1,"brake":0,"ers_deploy":0,"pit":null}\n'
                ).encode("utf-8"))
                pipe.flush()
            Event().wait()
            raise RuntimeError("Fault fixture unexpectedly resumed")

        return drive

    serve(make_driver)


if __name__ == "__main__":
    main()
