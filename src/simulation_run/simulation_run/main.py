#!/usr/bin/env python3
"""
@file main.py

"""


import atexit
import os
import signal
import threading

from ament_index_python.packages import get_package_share_directory

from simulation_run import simulation_runner, utils

# ----------------------------------------------------------------------
# Globals
# ----------------------------------------------------------------------
executor = None
shutdown_flag = False
shutdown_flag_lock = threading.Lock()

atexit.register(lambda: simulation_runner.stop_simulation(executor))


# ----------------------------------------------------------------------
# Signal Handling
# ----------------------------------------------------------------------
def signal_handler(signum, frame):
    """
    Handle Ctrl+C (SIGINT) gracefully by stopping the simulation.
    """
    global shutdown_flag
    print("\033[91m\nReceived Ctrl+C! Cleaning up and exiting...\033[0m")
    with shutdown_flag_lock:
        shutdown_flag = True
    simulation_runner.stop_simulation(executor)
    exit(0)


# ----------------------------------------------------------------------
# Main Entry Point
# ----------------------------------------------------------------------
def main():
    """
    Main entry point — loads config, sets up signal handling, and starts the simulation.
    """
    args = utils.get_cli_args()

    print(f"\033[93m[DEBUG] Debug mode is {'ENABLED' if args.debug else 'DISABLED'}\033[0m")
    print(f"\033[93m[DEBUG] GUI mode is {'ENABLED' if args.gui else 'DISABLED'}\033[0m")

    # Determine config path
    try:
        package_share_directory = get_package_share_directory("simulation_run")
        config_path = os.path.join(package_share_directory, "config", args.config)
    except Exception:
        package_share_directory = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
        config_path = os.path.join(package_share_directory, "config", args.config)

    config_path = os.path.normpath(config_path)
    if not os.path.exists(config_path):
        raise FileNotFoundError(
            f"Configuration file not found: {config_path}\nExpected in {os.path.dirname(config_path)}"
        )

    print(f"Using configuration file: {config_path}")

    # Setup signal handling
    signal.signal(signal.SIGINT, signal_handler)

    # Load config
    config = utils.load_config_from_json(config_path)
    print("Configuration loaded successfully.")

    # Parse config
    world_file, agents, aerial_enabled = utils.parse_simulation_config(config)

    # Run simulation
    print("Starting Simulation...")
    simulation_runner.run_simulation(
        world_file, agents, aerial_domain=aerial_enabled, debug_mode=args.debug, gui=args.gui
    )


if __name__ == "__main__":
    main()
