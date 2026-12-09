#!/usr/bin/env python3
"""Run one bounded Stage 1 sea case, preserving results and all raw artifacts."""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from xml.etree import ElementTree as ET

from render_case import CAMERA_PROFILES, CASES, ROOT, load_case, render_case

PROJECT = ROOT.parent
EVIDENCE = PROJECT / "evidence" / "phase1"
TOPICS = [
    "/bluerov2/stereo/left/image_color", "/bluerov2/stereo/right/image_color",
    "/bluerov2/stereo/left/camera_info", "/bluerov2/stereo/right/camera_info",
    "/bluerov2/imu", "/bluerov2/pressure", "/bluerov2/msis/last_beam",
    "/bluerov2/odometry", "/bluerov2/setpoint/pwm", "/bluerov2/thrusters_state",
    "/bluerov2/cmd_pose", "/stage1/current/velocity", "/stage1_sim/current_velocity_applied",
    "/inspection/contact/seafloor", "/inspection/contact/pillar_main",
    "/inspection/contact/pillar_side", "/inspection/contact/storage_crate",
    "/inspection/contact/inspection_panel", "/inspection/contact/panel_frame",
]


def wait_or_raise(process, timeout, label, dependencies):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for name, dependency in dependencies:
            code = dependency.poll()
            if code is not None:
                raise RuntimeError(f"{name} exited early with {code}; see run.log")
        code = process.poll()
        if code is not None:
            if code:
                raise RuntimeError(f"{label} exited with {code}")
            return
        time.sleep(0.1)
    raise RuntimeError(f"{label} exceeded {timeout}s")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=CASES)
    parser.add_argument("sequence", type=int)
    parser.add_argument("--duration", type=float, default=27)
    parser.add_argument("--spawn", type=float, nargs=3)
    parser.add_argument("--hold-pose", action="store_true")
    parser.add_argument("--wake", action="store_true")
    parser.add_argument("--camera-profile", choices=CAMERA_PROFILES, default="480p")
    parser.add_argument("--msis-preview", choices=("external", "legacy", "off"), default="legacy",
                        help="Legacy simulator preview (default), external 5 Hz preview, or preview off")
    parser.add_argument("--msis-readback", choices=("sync", "async"), default="sync",
                        help="Async raw U8 GPU readback is available with external/off preview")
    parser.add_argument("--spectator-hz", type=float,
                        help="Cap the spectator window update and presentation rate (1–60 Hz)")
    parser.add_argument("--capture-present-hz", type=float,
                        help="Cap window redraw and presentation during capture-only (1–60 Hz)")
    args = parser.parse_args()
    if args.sequence < 1 or not math.isfinite(args.duration) or not 5 <= args.duration <= 120:
        parser.error("sequence must be positive and duration between 5 and 120 seconds")
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or os.environ.get("ROS_DOMAIN_ID") in (None, "0", "73"):
        parser.error("use an isolated ROS domain via stage1/run_case.sh")
    config = load_case(args.case, args.spawn, args.wake)
    config["camera_profile"] = args.camera_profile
    stock = os.environ.get("STONEFISH16_STOCK") == "1"
    capture_only = os.environ.get("STAGE1_CAPTURE_ONLY") == "1"
    preview = args.msis_preview
    if stock and preview != "legacy":
        parser.error("external/off MSIS preview requires the project-built Stage 1 simulator")
    if args.msis_readback == "async" and preview == "legacy":
        parser.error("async MSIS readback requires --msis-preview external or off")
    if args.spectator_hz is not None:
        if stock or not 1 <= args.spectator_hz <= 60:
            parser.error("--spectator-hz requires the project build and a rate from 1 to 60 Hz")
        if capture_only:
            parser.error("--spectator-hz cannot be used with STAGE1_CAPTURE_ONLY=1")
        os.environ["STAGE1_SPECTATOR_HZ"] = str(args.spectator_hz)
    if args.capture_present_hz is not None:
        if not capture_only or stock or not 1 <= args.capture_present_hz <= 60:
            parser.error("--capture-present-hz requires STAGE1_CAPTURE_ONLY=1, the project build and 1–60 Hz")
        # The core's existing display/HUD limiter also works with the trackball disabled.
        os.environ["STAGE1_SPECTATOR_HZ"] = str(args.capture_present_hz)
        config["capture_present_hz"] = args.capture_present_hz
    os.environ["STAGE1_MSIS_EXTERNAL_PREVIEW"] = "0" if preview == "legacy" else "1"
    os.environ["STAGE1_MSIS_ASYNC_READBACK"] = "1" if args.msis_readback == "async" else "0"
    config["msis_preview"] = preview
    config["msis_readback"] = args.msis_readback
    if args.camera_profile == "720p":
        os.environ.setdefault("STAGE1_CAMERA_READBACK", "rgba")
    if (args.msis_readback == "async"
            and (capture_only or args.spectator_hz is not None)
            and os.environ.get("STAGE1_CAMERA_READBACK") == "rgba"):
        # Preserve the unrestricted legacy GUI path and explicit profiling overrides.
        os.environ.setdefault("STAGE1_STEREO_ASYNC_READBACK", "1")
        os.environ.setdefault("STAGE1_MSIS_STEREO_COSCHEDULE", "1")
    config["stereo_async_readback"] = os.environ.get("STAGE1_STEREO_ASYNC_READBACK") == "1"
    config["msis_stereo_coschedule"] = os.environ.get("STAGE1_MSIS_STEREO_COSCHEDULE") == "1"
    config["spectator_hz"] = os.environ.get("STAGE1_SPECTATOR_HZ") if args.capture_present_hz is None else None
    out = EVIDENCE / f"{args.case}_truth_{args.sequence:02d}"
    if out.exists() or out.with_name(out.name + "_failed").exists():
        parser.error(f"output already used: {out.name}")
    out.mkdir(parents=True)
    (out / "roslogs").mkdir()
    os.environ["ROS_LOG_DIR"] = str(out / "roslogs")
    print(out, flush=True)
    summary = {
        "case": args.case, "feedback_source": "truth",
        "camera_profile": args.camera_profile,
        "camera_readback": os.environ.get("STAGE1_CAMERA_READBACK", "legacy"),
        "msis_preview": preview,
        "msis_readback": args.msis_readback,
        "stereo_async_readback": config["stereo_async_readback"],
        "msis_stereo_coschedule": config["msis_stereo_coschedule"],
        "spectator_hz": config["spectator_hz"],
        "truth_use": "fixed-reference control and comparison, not SVIn2",
        "case_run_complete": False, "stage1_acceptance": "not assessed by this runner",
        "failures": [], "process_exit": {},
    }
    if args.capture_present_hz is not None:
        summary["capture_present_hz"] = args.capture_present_hz
    processes = []
    with (out / "run.log").open("w", buffering=1) as log:
        def launch(label, command):
            log.write(f"START {label}: {command!r}\n")
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                       cwd=PROJECT, start_new_session=True)
            processes.append((label, process))
            return process
        try:
            scene = render_case(config, out / "config_snapshot")
            bridge = Path(subprocess.check_output(["ros2", "pkg", "prefix", "stonefish_ros2"], text=True).strip())
            simulator = bridge / "lib" / "stonefish_ros2" / "stonefish_simulator"
            os.environ["LD_LIBRARY_PATH"] = f"{bridge / 'lib'}:{os.environ.get('LD_LIBRARY_PATH', '')}"
            bridge_pkg = ET.parse(bridge / "share" / "stonefish_ros2" / "package.xml").getroot()
            linked = subprocess.check_output(["ldd", str(simulator)], text=True)
            core_line = next((line.strip() for line in linked.splitlines() if "libStonefish.so => /" in line), "")
            interface_line = next((line.strip() for line in linked.splitlines() if "libstonefish_ros2_interface.so => /" in line), "")
            if not (bridge_pkg.findtext("version", "").startswith("1.6") and core_line
                    and str(bridge / "lib") in interface_line
                    and "/underwater-inspection-ros2/.local/stonefish/" not in core_line):
                raise RuntimeError(f"expected 1.6 bridge and non-1.3 core; selected {bridge}, {core_line}")
            summary.update(bridge=str(bridge), core_library=core_line, domain=os.environ["ROS_DOMAIN_ID"],
                           trajectory="matched_pose" if args.hold_pose else "truth_fixed_reference")
            (out / "config_snapshot" / "linked_libraries.txt").write_text(linked)
            phase0_install = PROJECT / "install"
            assets = phase0_install / "share" / "stonefish_description"
            control = phase0_install / "share" / "stonefish_control"
            params = [assets / "data/robots/bluerov2/config/dynamics_params.yaml",
                      control / "config/bluerov2/hybrid_controller.yaml"]
            for f in params:
                (out / "config_snapshot" / f.name).write_bytes(f.read_bytes())
            (out / "config_snapshot" / "dds.xml").write_bytes((ROOT / "config" / "fastdds.xml").read_bytes())
            (out / "config_snapshot" / "reference.py").write_bytes((ROOT / "tools" / "drive_segment.py").read_bytes())
            (out / "config_snapshot" / "current_profile.py").write_bytes((ROOT / "tools" / "current_profile.py").read_bytes())
            bag = launch("rosbag2", ["ros2", "bag", "record", "--storage", "sqlite3", "--output",
                                    str(out / "raw"), *TOPICS])
            ppi = None
            if preview == "external" or args.msis_readback == "async":
                sensor = ET.parse(out / "config_snapshot" / "robot.scn").find(".//sensor[@type='msis']")
                if sensor is None:
                    raise ValueError("external preview and async readback require an MSIS sensor")
                if args.msis_readback == "async" and sensor.find("specs").get("output_format") != "uint8":
                    raise ValueError("async MSIS readback requires uint8 sensor output")
            if preview == "external":
                settings = sensor.find("settings")
                specs = sensor.find("specs")
                display = sensor.find("display")
                worker = ROOT / "bridge" / "msis_preview.py"
                (out / "config_snapshot" / worker.name).write_bytes(worker.read_bytes())
                ppi = launch("msis_preview", [sys.executable, str(worker), "--hz", "5",
                                              "--range-min", settings.attrib["range_min"],
                                              "--range-max", settings.attrib["range_max"],
                                              "--size", specs.attrib["bins"],
                                              "--colormap", display.attrib["colormap"]])
            sim = launch("stonefish", [str(simulator), str(assets), str(scene), "100.0", "640", "480", "low",
                                      "--ros-args", "-r", "__ns:=/stage1_sim"])
            launch("allocator", ["ros2", "launch", "stonefish_thruster_manager", "thruster_manager.launch.py",
                                 "vehicle_name:=bluerov2","use_sim_time:=false"])
            launch("controller", [str(phase0_install / "lib/stonefish_control/hybrid_controller_node"),
                                  "--ros-args", "-r", "__ns:=/bluerov2", "-r", "__node:=hybrid_controller",
                                  "--params-file", str(params[0]), "--params-file", str(params[1]),
                                  "-p", "initial_mode:=position", "-p", "use_sim_time:=false"])
            drive = [sys.executable, str(ROOT / "tools" / "drive_segment.py"),
                     str(out / "config_snapshot" / "condition.yaml"), str(out / "trajectory.csv"),
                     "--duration", str(args.duration)]
            if args.hold_pose:
                drive.append("--hold-pose")
            if args.wake:
                launch("wake", [sys.executable, str(ROOT / "bridge" / "wake_node.py"), "--robot",
                                str(out / "config_snapshot" / "robot.scn"), "--thruster-topic",
                                "/bluerov2/thrusters_state", "--enabled"])
            driver = launch("reference", drive)
            # Visualization must not determine whether the raw capture runs.
            wait_or_raise(driver, args.duration + 25, "reference",
                          [(label, process) for label, process in processes[:-1] if label != "msis_preview"])
            if ppi is not None and ppi.poll() is not None:
                summary["msis_preview_early_exit"] = ppi.returncode
            if not (bag.poll() is None and sim.poll() is None):
                raise RuntimeError("simulator or recorder exited before the segment ended")
            summary["case_run_complete"] = True
        except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
            summary["failures"].append(str(error))
            log.write(f"FAILURE {error}\n")
        finally:
            for label, process in reversed(processes):
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                try:
                    summary["process_exit"][label] = process.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    summary["process_exit"][label] = process.wait()
            if any(label == "rosbag2" for label, _ in processes) and not (out / "raw" / "metadata.yaml").is_file():
                summary["case_run_complete"] = False
                summary["failures"].append("rosbag2 did not finalize metadata")
            summary["capture_complete"] = summary["case_run_complete"]
            if summary["case_run_complete"] and summary["process_exit"].get("stonefish") != 0:
                summary["case_run_complete"] = False
                summary["failures"].append("simulator did not exit cleanly; recorded capture preserved")
            log.write(f"RESULT {json.dumps(summary, ensure_ascii=False)}\n")
    summary["allocator_saturation_warnings"] = (out / "run.log").read_text(errors="replace").count("Thruster demand exceeds")
    (out / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n")
    if not summary["case_run_complete"]:
        failed = out.with_name(out.name + "_failed")
        out.rename(failed)
        print(failed, file=sys.stderr)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
