"""End-to-end client for 04_e2e.bats (rclpy; runs in the module test image).

Plays the scheduler for one running mask_geometry node (pipeline_scheduler
v0.1.1 doc/contract.md §1.2-1.5, §5): sends StepCommand on
<sched>/step_command, records StepStatus from <sched>/step_status and the
ObjectGeometryArray on the node's output; sends the request's data itself:
a Frame (8x6, 16UC1 depth, CameraInfo K) and a SegmentationResult with the
same request_id.

Usage:
  e2e_client.py run <node> <sched> <cmd step> <request_id> <scenario> <order> <wait s>
    scenario: valid    wall at 1500 mm, instance 7 = 4x4 rectangle at the centre
              invalid  depth 0 everywhere, same instance 7
              partial  row v=0 has no depth; instance 3 = row 0 (8 px, no
                       depth), instance 7 = the 4x4 rectangle
              empty    wall at 1500 mm, no instance
    order:    data-first  data, then the ONCE command
              cmd-first   the ONCE command, then (after 1 s) the data
              data-only   data, no command
    Prints one JSON line: {"statuses": [{request_id, step, state, detail}],
    "arrays": [{request_id, geometries: [{prompt_name, instance_id,
    centroid, coef, n_points}]}]} with what arrived within <wait s> after
    the last message was sent.
  e2e_client.py wiring <node fqn> <sched> <step> <port> <topic> <wait s>
    Publishes a Wiring (transient local) with one entry and reports whether
    node <node fqn> publishes on <topic> within <wait s>:
    {"rewired": true|false}.
Exit 0 unless setup failed (endpoints not matched within 30 s: exit 2).
"""

import json
import struct
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from pipeline_scheduler_msgs.msg import StepCommand, StepStatus, Wiring, WiringEntry
from sensor_msgs.msg import CameraInfo, Image
from vision_interfaces.msg import (Frame, Instance, ObjectGeometryArray,
                                   RequestHeader, SegmentationResult)

W, H = 8, 6
FX = FY = 500.0
CX, CY = 3.5, 2.5            # principal point at the image centre
RECT_U, RECT_V = range(2, 6), range(1, 5)   # 4x4, centred on (CX, CY)
PROMPT = "A"


def qos(depth, transient=False):
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if transient else DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST, depth=depth)


def header(request_id):
    h = RequestHeader()
    h.request_id = request_id
    h.stamp.sec = 1796745600
    h.frame_id = "camera_color_optical_frame"
    return h


def image(encoding, step, data):
    img = Image()
    img.height, img.width = H, W
    img.encoding, img.is_bigendian, img.step = encoding, 0, step
    img.data = bytes(data)
    return img


def mask(pred):
    return image("mono8", W, [255 if pred(u, v) else 0 for v in range(H) for u in range(W)])


def instance(iid, m):
    i = Instance()
    i.instance_id, i.mask, i.confidence = iid, m, 0.9
    return i


def request(request_id, scenario):
    if scenario == "invalid":
        depth = [0] * (W * H)
    elif scenario == "partial":
        depth = [0 if v == 0 else 1500 for v in range(H) for _ in range(W)]
    else:
        depth = [1500] * (W * H)
    f = Frame()
    f.header = header(request_id)
    f.color = image("rgb8", 3 * W, [0] * (3 * W * H))
    f.depth = image("16UC1", 2 * W, struct.pack("<%dH" % (W * H), *depth))
    ci = CameraInfo()
    ci.height, ci.width = H, W
    ci.k = [FX, 0.0, CX, 0.0, FY, CY, 0.0, 0.0, 1.0]
    f.camera_info = ci
    rect = instance(7, mask(lambda u, v: u in RECT_U and v in RECT_V))
    instances = {
        "valid": [rect],
        "invalid": [rect],
        "partial": [instance(3, mask(lambda u, v: v == 0)), rect],
        "empty": [],
    }[scenario]
    s = SegmentationResult()
    s.header = header(request_id)
    s.prompt_name = PROMPT
    s.instances = instances
    return f, s


def spin_until(node, cond, seconds):
    end = time.monotonic() + seconds
    while not cond() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    return cond()


def run(node, args):
    target, sched, cmd_step, request_id, scenario, order, wait = args
    out_topic = target + "/output/geometry"
    statuses, arrays = [], []
    node.create_subscription(StepStatus, sched + "/step_status", statuses.append, qos(100))
    node.create_subscription(ObjectGeometryArray, out_topic, arrays.append, qos(10))
    pub_cmd = node.create_publisher(StepCommand, sched + "/step_command", qos(10))
    pub_f = node.create_publisher(Frame, target + "/input/frame", qos(10))
    pub_s = node.create_publisher(SegmentationResult, target + "/input/segmentation", qos(10))
    ready = lambda: (all(p.get_subscription_count() > 0 for p in (pub_cmd, pub_f, pub_s))
                     and node.count_publishers(out_topic) > 0
                     and node.count_publishers(sched + "/step_status") > 0)
    if not spin_until(node, ready, 30):
        print("e2e_client: node endpoints not matched within 30 s", file=sys.stderr)
        return 2
    spin_until(node, lambda: False, 0.5)

    frame, seg = request(request_id, scenario)
    cmd = StepCommand()
    cmd.request_id, cmd.step, cmd.mode, cmd.timeout_ms = request_id, cmd_step, StepCommand.ONCE, 10000

    def send_data():
        pub_f.publish(frame)
        pub_s.publish(seg)

    if order == "data-first":
        send_data()
        spin_until(node, lambda: False, 0.5)
        pub_cmd.publish(cmd)
    elif order == "cmd-first":
        pub_cmd.publish(cmd)
        spin_until(node, lambda: False, 1.0)
        send_data()
    else:
        send_data()
    spin_until(node, lambda: False, float(wait))
    print(json.dumps({
        "statuses": [{"request_id": s.request_id, "step": s.step, "state": s.state,
                      "detail": s.detail} for s in statuses],
        "arrays": [{
            "request_id": a.header.request_id,
            "geometries": [{
                "prompt_name": g.prompt_name,
                "instance_id": g.instance_id,
                "centroid": [g.centroid.x, g.centroid.y, g.centroid.z],
                "coef": list(g.plane.coef),
                "n_points": g.points.width * g.points.height,
            } for g in a.geometries],
        } for a in arrays],
    }))
    return 0


def wiring(node, args):
    target_fqn, sched, step, port, topic, wait = args
    pub = node.create_publisher(Wiring, sched + "/wiring", qos(1, transient=True))
    w = Wiring()
    e = WiringEntry()
    e.step, e.port, e.topic = step, port, topic
    w.entries = [e]
    pub.publish(w)
    ns, name = target_fqn.rsplit("/", 1)
    ns = ns or "/"

    def rewired():
        return any(i.node_name == name and i.node_namespace == ns
                   for i in node.get_publishers_info_by_topic(topic))
    print(json.dumps({"rewired": spin_until(node, rewired, float(wait))}))
    return 0


def main(argv):
    rclpy.init()
    node = rclpy.create_node("mask_geometry_e2e_scheduler")
    try:
        if argv[0] == "run" and len(argv) == 8:
            return run(node, argv[1:])
        if argv[0] == "wiring" and len(argv) == 7:
            return wiring(node, argv[1:])
        print(__doc__, file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
