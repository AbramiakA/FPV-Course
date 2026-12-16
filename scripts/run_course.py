import argparse
import json
import os
import shutil
import signal
import subprocess
import time
from datetime import datetime
from pathlib import Path


ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "results"
CONFIG = ROOT / "config" / "mission.yaml"
SLAM_CONFIG = ROOT / "config" / "slam.yaml"
OBSTACLE = ROOT / "models" / "obstacle.sdf"


def query(command, timeout=10):
    try:
        result = subprocess.run(
            command,
            capture_output=True,
            text=True,
            timeout=timeout
        )

        if result.returncode == 0:
            return result.stdout

    except subprocess.TimeoutExpired:
        pass

    return ""


def check_environment():
    for command in ("ros2", "gz"):
        if shutil.which(command) is None:
            raise RuntimeError(f"Command not found: {command}")

    for file in (
        CONFIG,
        SLAM_CONFIG,
        OBSTACLE,
        ROOT / "scripts" / "dynamic_obstacle.py"
    ):
        if not file.is_file():
            raise RuntimeError(f"Missing file: {file}")

    for package in (
        "fpv_course",
        "slam_toolbox",
        "ardupilot_gz_bringup"
    ):
        if not query(["ros2", "pkg", "prefix", package]).strip():
            raise RuntimeError(f"Package not found: {package}")

        print(f"PASS: {package}")

    print("ENVIRONMENT CHECK PASSED")


def wait_until(condition, process, description, timeout=120):
    deadline = time.monotonic() + timeout

    print(f"Waiting for {description}...", flush=True)

    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(
                f"Process exited while waiting for {description}"
            )

        if condition():
            print(f"READY: {description}", flush=True)
            return

        time.sleep(1)

    raise RuntimeError(f"Timeout: {description}")


def simulator_ready():
    services = query(["gz", "service", "-l"]).splitlines()
    topics = query(["ros2", "topic", "list"]).splitlines()

    return (
        "/world/maze/create" in services
        and "/ap/v1/status" in topics
        and "/scan" in topics
        and "/odometry" in topics
    )


def slam_ready():
    topics = query(["ros2", "topic", "list"]).splitlines()
    return "/map" in topics


def create_static_obstacle():
    request = (
        f"sdf_filename: {json.dumps(str(OBSTACLE))}, "
        'name: "static_obstacle", '
        "pose: {position: {x: 0.05, y: 1.2, z: 1.5}}"
    )

    output = query([
        "gz", "service",
        "-s", "/world/maze/create",
        "--reqtype", "gz.msgs.EntityFactory",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", "5000",
        "--req", request
    ], timeout=15)

    if "data: true" not in output:
        raise RuntimeError("Static obstacle creation failed")

    print("Static obstacle created")


def group_alive(process):
    process.poll()

    try:
        os.killpg(process.pid, 0)
        return True

    except ProcessLookupError:
        return False


def stop_process(process, grace):
    for sig, timeout in (
        (signal.SIGINT, grace),
        (signal.SIGTERM, 5),
        (signal.SIGKILL, 2)
    ):
        if not group_alive(process):
            return True

        try:
            os.killpg(process.pid, sig)

        except ProcessLookupError:
            return True

        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            if not group_alive(process):
                return True

            time.sleep(0.2)

    return not group_alive(process)


def main():
    parser = argparse.ArgumentParser(
        description="FPV course simulation runner"
    )

    parser.add_argument(
        "scenario",
        choices=[
            "check",
            "startup",
            "baseline",
            "static",
            "dynamic"
        ]
    )

    parser.add_argument(
        "--speed",
        type=float,
        choices=[0.3, 0.5, 0.7],
        default=0.5
    )

    args = parser.parse_args()

    if args.scenario in ("static", "dynamic") and args.speed != 0.5:
        parser.error("Obstacle scenarios use the baseline speed 0.5")

    processes = []
    exit_code = 0

    RESULTS.mkdir(exist_ok=True)

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    prefix = f"auto_{args.scenario}_{timestamp}"

    def start(name, command, grace=20):
        logfile = RESULTS / f"{prefix}_{name}.log"

        with logfile.open("w", encoding="utf-8") as stream:
            process = subprocess.Popen(
                command,
                cwd=ROOT,
                stdout=stream,
                stderr=subprocess.STDOUT,
                start_new_session=True
            )

        processes.append((name, process, grace))

        print(f"Started {name}: {logfile}", flush=True)

        return process, logfile

    try:
        check_environment()

        if args.scenario == "check":
            return 0

        services = query(["gz", "service", "-l"]).splitlines()
        topics = query(["ros2", "topic", "list"]).splitlines()

        if (
            "/world/maze/control" in services
            or "/ap/v1/status" in topics
            or "/map" in topics
        ):
            raise RuntimeError(
                "Existing simulation detected. Stop it first."
            )

        sim, _ = start("simulator", [
            "ros2", "launch",
            "ardupilot_gz_bringup",
            "iris_maze.launch.py"
        ])

        wait_until(simulator_ready, sim, "simulator")

        if args.scenario == "static":
            create_static_obstacle()

        slam, _ = start("slam", [
            "ros2", "launch",
            "slam_toolbox",
            "online_async_launch.py",
            "use_sim_time:=true",
            f"slam_params_file:={SLAM_CONFIG}"
        ])

        wait_until(slam_ready, slam, "SLAM map topic")

        if args.scenario == "startup":
            print("STARTUP CHECK PASSED")

        else:
            if args.scenario == "dynamic":
                spawner, spawner_log = start("obstacle", [
                    "python3",
                    str(ROOT / "scripts" / "dynamic_obstacle.py"),
                    "--ros-args",
                    "-p", "use_sim_time:=true"
                ])

                wait_until(
                    lambda: "Waiting for a new flight path"
                    in spawner_log.read_text(
                        encoding="utf-8",
                        errors="replace"
                    ),
                    spawner,
                    "dynamic obstacle spawner"
                )

            mission, mission_log = start("mission", [
                "ros2", "run", "fpv_course", "flight_test",
                "--ros-args",
                "--params-file", str(CONFIG),
                "-p", f"max_speed:={args.speed}"
            ], grace=135)

            with mission_log.open(
                encoding="utf-8",
                errors="replace"
            ) as stream:

                while mission.poll() is None:
                    print(stream.read(), end="", flush=True)
                    time.sleep(0.2)

                print(stream.read(), end="", flush=True)

            if mission.returncode != 0:
                raise RuntimeError("Mission process failed")

            text = mission_log.read_text(
                encoding="utf-8",
                errors="replace"
            )

            result_files = [
                line.split("Results saved: ", 1)[1].strip()
                for line in text.splitlines()
                if "Results saved: " in line
            ]

            if not result_files:
                raise RuntimeError("Mission result file not found")

            result = json.loads(
                Path(result_files[-1]).read_text()
            )

            if not result.get("success"):
                raise RuntimeError("Mission was not successful")

            print("MISSION SUCCESS")

    except KeyboardInterrupt:
        print("\nInterrupted. Stopping system safely.")
        exit_code = 130

    except Exception as error:
        print(f"ERROR: {error}")
        exit_code = 1

    finally:
        for name, process, grace in reversed(processes):
            print(f"Stopping {name}...", flush=True)

            if not stop_process(process, grace):
                print(f"Could not stop {name}")
                exit_code = 1

        if processes:
            print(
                "SHUTDOWN COMPLETE"
                if all(
                    not group_alive(process)
                    for _, process, _ in processes
                )
                else "SHUTDOWN INCOMPLETE"
            )

    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
