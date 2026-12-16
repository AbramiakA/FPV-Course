import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.signals import SignalHandlerOptions

from .flight_test_node import FlightTestNode
from .flight_state import FlightState


def load_timeouts(node):
    defaults = {
        FlightState.WAITING_FOR_SYSTEM: 120.0,
        FlightState.PREARM_CHECK: 30.0,
        FlightState.SETTING_GUIDED: 30.0,
        FlightState.ARMING: 30.0,
        FlightState.TAKING_OFF: 60.0,
        FlightState.WAITING_FOR_ALTITUDE: 60.0,
        FlightState.PLANNING: 30.0,
        FlightState.FOLLOWING_PATH: 900.0,
        FlightState.LANDING: 30.0,
        FlightState.WAITING_FOR_LANDING: 120.0
    }

    timeouts = {}

    for state, default in defaults.items():
        timeouts[state] = node.declare_parameter(
            f"timeout_{state.name.lower()}",
            default
        ).value

    replan_wall_min = node.declare_parameter(
        "replan_wall_min_timeout", 120.0
    ).value

    replan_wall_factor = node.declare_parameter(
        "replan_wall_factor", 6.0
    ).value

    timeouts[FlightState.REPLANNING] = max(
        replan_wall_min,
        node.replan_timeout * replan_wall_factor
    )

    interrupt_timeout = node.declare_parameter(
        "interrupt_landing_timeout", 120.0
    ).value

    spin_timeout = node.declare_parameter(
        "executor_spin_timeout", 0.2
    ).value

    return timeouts, interrupt_timeout, spin_timeout


def main(args=None):
    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO
    )

    node = FlightTestNode()

    mission_started = None
    previous_state = node.state
    state_started = time.monotonic()

    terminal_states = (
        FlightState.FINISHED,
        FlightState.ERROR
    )

    timeouts, interrupt_timeout, spin_timeout = load_timeouts(node)

    try:
        while rclpy.ok() and node.state not in terminal_states:
            if node.state != previous_state:
                previous_state = node.state
                state_started = time.monotonic()

                node.get_logger().info(
                    f"State: {node.state.name}"
                )

            if (
                node.state == FlightState.TAKING_OFF
                and mission_started is None
            ):
                mission_started = node.get_clock().now()

            elapsed = time.monotonic() - state_started
            timeout = timeouts.get(node.state)

            if timeout is not None and elapsed >= timeout:
                node.fail(
                    f"Wall-time limit in state "
                    f"{node.state.name}"
                )
                continue

            rclpy.spin_once(node, timeout_sec=spin_timeout)

    except KeyboardInterrupt:
        node.fail("Mission interrupted by user")

        deadline = time.monotonic() + interrupt_timeout

        while (
            rclpy.ok()
            and node.state not in terminal_states
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(node, timeout_sec=spin_timeout)

    finally:
        duration = 0.0

        if mission_started is not None:
            duration = (
                node.get_clock().now() - mission_started
            ).nanoseconds / 1e9

        success = node.state == FlightState.FINISHED

        results_dir = Path("results")
        results_dir.mkdir(exist_ok=True)

        timestamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S"
        )

        filename = results_dir / (
            f"mission_{node.max_speed}_{timestamp}.json"
        )

        node.mission_logger.save(
            filename,
            duration,
            success
        )

        node.get_logger().info(
            f"Results saved: {filename.resolve()}"
        )

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
