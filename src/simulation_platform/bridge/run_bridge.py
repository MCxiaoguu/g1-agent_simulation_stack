#!/usr/bin/env python3
"""Standalone DDS-to-ZMQ bridge — run as a separate process.

Same role as lerobot's run_g1_server.py on the real robot.
Launch: python -m simulation_platform.bridge.run_bridge [--dex3]
"""

import argparse
import signal
import sys

from unitree_sdk2py.core.channel import ChannelFactoryInitialize

from simulation_platform.bridge.dds_zmq_bridge import DDSZMQBridge


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dex3", action="store_true")
    parser.add_argument("--hz", type=float, default=500.0)
    args = parser.parse_args()

    ChannelFactoryInitialize(1)

    bridge = DDSZMQBridge(state_hz=args.hz, dex3=args.dex3)
    bridge.start()

    def shutdown(*_):
        bridge.stop()
        sys.exit(0)

    signal.signal(signal.SIGTERM, shutdown)

    try:
        signal.pause()
    except KeyboardInterrupt:
        bridge.stop()


if __name__ == "__main__":
    main()
