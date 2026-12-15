import json
from pathlib import Path
import struct
import sys
import time

import rclpy
from pipeline_scheduler_msgs.msg import StepCommand, StepStatus
from sensor_msgs.msg import CameraInfo, Image
from vision_interfaces.msg import Frame, Instance, RequestHeader, SegmentationResult, ObjectGeometryArray

ROW = "{:<27} | {:>9} | {:>9} | {:>9} | {}"


def request(data):
    w, h = data["width"], data["height"]

    def image(encoding, size, pixels):
        return Image(width=w, height=h, encoding=encoding, step=w * size, data=pixels)

    header = RequestHeader(request_id="example", frame_id="camera_color_optical_frame")
    depth = struct.pack(f"<{w*h}H", *(p for row in data["depth_mm"] for p in row))
    frame = Frame(header=header, color=image("rgb8", 3, bytes(w*h*3)),
                  depth=image(data["encoding"], 2, depth),
                  camera_info=CameraInfo(width=w, height=h, k=data["k"]))
    instances = [
        Instance(instance_id=item["instance_id"], confidence=0.9,
                 mask=image("mono8", 1, bytes(p for row in item["mask"] for p in row)))
        for item in data["instances"]]
    return frame, SegmentationResult(header=header, prompt_name=data["prompt_name"], instances=instances)


def text(value):
    if not isinstance(value, float):
        return str(value)
    shown = f"{value:.6f}"
    return shown.lstrip("-") if float(shown) == 0 else shown


def compare(status, geometries, expected):
    results = []
    rows = [ROW.format("item", "actual", "expected", "tolerance", "result")]

    def check(name, actual, want, tol=None):
        ok = actual == want if tol is None else abs(actual - want) <= tol
        results.append(ok)
        if tol is not None:
            actual, want, tol = float(actual), float(want), float(tol)
        shown = ("-" if tol is None else text(tol))
        rows.append(ROW.format(name, text(actual), text(want), shown, "PASS" if ok else "FAIL"))

    check("state", {StepStatus.DONE: "DONE", StepStatus.FAILED: "FAILED"}[status.state], expected["status"]["state"])
    check("detail", status.detail, expected["status"]["detail"])
    check("geometries", len(geometries), len(expected["geometries"]))
    for i, (g, want) in enumerate(zip(geometries, expected["geometries"])):
        prefix = f"geometries[{i}]."
        check(prefix + "prompt_name", g.prompt_name, want["prompt_name"])
        check(prefix + "instance_id", g.instance_id, want["instance_id"])
        check(prefix + "n_points", g.points.width * g.points.height, want["n_points"])
        centroid = [g.centroid.x, g.centroid.y, g.centroid.z]
        for key, axes, values in (("centroid", "xyz", centroid), ("coef", "abcd", g.plane.coef)):
            for axis, value, target in zip(axes, values, want[key], strict=True):
                check(prefix + key + "." + axis, value, target, expected["abs_tol"][key])
    return all(results), "".join(row + "\n" for row in rows)


def run(node, example, report):
    frame, seg = request(json.loads((example / "input.json").read_text()))
    expected = json.loads((example / "expected.json").read_text())
    cmd = StepCommand(request_id=frame.header.request_id, step="depth", mode=StepCommand.ONCE,
                      timeout_ms=10000)
    statuses, arrays = [], []

    def status_received(msg):
        if msg.request_id == cmd.request_id and msg.step == cmd.step and msg.state in (StepStatus.DONE, StepStatus.FAILED):
            statuses.append(msg)

    def geometry_received(msg):
        if msg.header.request_id == cmd.request_id:
            arrays.append(msg)

    status = node.create_subscription(StepStatus, "~/step_status", status_received, 100)
    output = node.create_subscription(ObjectGeometryArray, "/mask_geometry/output/geometry", geometry_received, 10)
    command = node.create_publisher(StepCommand, "~/step_command", 10)
    frames = node.create_publisher(Frame, "/mask_geometry/input/frame", 10)
    masks = node.create_publisher(SegmentationResult, "/mask_geometry/input/segmentation", 10)

    def wait_for(condition, seconds, label):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() >= deadline:
                raise TimeoutError(f"{label}: nothing within {seconds} s "
                                   f"(step_status: {len(statuses)}, geometry: {len(arrays)})")
            rclpy.spin_once(node, timeout_sec=0.1)

    wait_for(lambda: all(p.get_subscription_count() for p in (command, frames, masks))
             and node.count_publishers(status.topic_name) and node.count_publishers(output.topic_name),
             30, "ROS endpoints")
    frames.publish(frame)
    masks.publish(seg)
    command.publish(cmd)
    wait_for(lambda: statuses and (arrays or statuses[-1].state == StepStatus.FAILED), 15, "step result")
    ok, table = compare(statuses[-1], arrays[0].geometries if arrays else [], expected)
    report.write_text(table)
    return ok


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("e2e_scheduler")
    try:
        sys.exit(not run(node, Path(sys.argv[1]), Path(sys.argv[2])))
    finally:
        node.destroy_node()
        rclpy.shutdown()
