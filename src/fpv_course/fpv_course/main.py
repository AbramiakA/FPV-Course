import time
import math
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

    values = list(timeouts.values()) + [
        interrupt_timeout,
        spin_timeout,
        replan_wall_min,
        replan_wall_factor
    ]

    if not all(
        math.isfinite(value) and value > 0
        for value in values
    ):
        raise ValueError("Timeouts must be positive and finite")

    return timeouts, interrupt_timeout, spin_timeout


def run_startup_check(node, timeout, spin_timeout):
    deadline = time.monotonic() + timeout

    while rclpy.ok() and time.monotonic() < deadline:
        if node.state == FlightState.PREARM_CHECK:
            node.get_logger().info("STARTUP DATA AND TF READY")
            return 0

        rclpy.spin_once(node, timeout_sec=spin_timeout)

    node.get_logger().error("Startup readiness timeout")
    return 1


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

    startup_only = node.declare_parameter(
        "startup_only", False
    ).value

    if startup_only:
        try:
            return run_startup_check(
                node,
                timeouts[FlightState.WAITING_FOR_SYSTEM],
                spin_timeout
            )
        except KeyboardInterrupt:
            return 130
        finally:
            node.destroy_node()

            if rclpy.ok():
                rclpy.shutdown()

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

            if (
                mission_started is not None
                and not node.mission_failed
                and node.state not in (
                    FlightState.LANDING,
                    FlightState.WAITING_FOR_LANDING
                )
            ):
                mission_elapsed = (
                    node.get_clock().now() - mission_started
                ).nanoseconds / 1e9

                if (
                    mission_elapsed < 0
                    or mission_elapsed >= node.mission_timeout
                ):
                    node.fail("Mission time limit or clock reset")
                    continue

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
    raise SystemExit(main())
