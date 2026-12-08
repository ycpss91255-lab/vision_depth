"""End-to-end client for 04_e2e.bats (rclpy; runs in the module test image).

Publishes one request to a running mask_geometry node: a Frame (8x6,
16UC1 depth, CameraInfo K) and a SegmentationResult with one rectangular
instance, both carrying the same request_id; then waits for an
ObjectGeometryArray on the output topic.

Usage: e2e_client.py <ns node> <request_id> <valid|invalid> <timeout s>
  valid:   depth 1500 mm everywhere (a wall facing the camera at 1.5 m)
  invalid: depth 0 everywhere (no valid point)
Prints one JSON line: {"received": false} or {"received": true,
"request_id": ..., "geometries": [{prompt_name, instance_id, centroid:
[x, y, z], coef: [a, b, c, d], n_points}]}. Exit 0 unless setup failed.
"""

import json
import struct
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CameraInfo, Image
from vision_interfaces.msg import (Frame, Instance, ObjectGeometryArray,
                                   RequestHeader, SegmentationResult)

W, H = 8, 6
FX = FY = 500.0
CX, CY = 3.5, 2.5          # principal point at the image centre
MASK_U = range(2, 6)       # 4 columns, centred on CX
MASK_V = range(1, 5)       # 4 rows, centred on CY
PROMPT, INSTANCE_ID = "A", 7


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


def frame(request_id, depth_mm):
    f = Frame()
    f.header = header(request_id)
    f.color = image("rgb8", 3 * W, [0] * (3 * W * H))
    f.depth = image("16UC1", 2 * W, struct.pack("<%dH" % (W * H), *([depth_mm] * (W * H))))
    ci = CameraInfo()
    ci.height, ci.width = H, W
    ci.k = [FX, 0.0, CX, 0.0, FY, CY, 0.0, 0.0, 1.0]
    f.camera_info = ci
    return f


def segmentation(request_id):
    mask = [255 if (u in MASK_U and v in MASK_V) else 0 for v in range(H) for u in range(W)]
    inst = Instance()
    inst.instance_id = INSTANCE_ID
    inst.mask = image("mono8", W, mask)
    inst.confidence = 0.9
    s = SegmentationResult()
    s.header = header(request_id)
    s.prompt_name = PROMPT
    s.instances = [inst]
    return s


def wait_matched(node, pubs, deadline):
    while time.monotonic() < deadline:
        if all(p.get_subscription_count() > 0 for p in pubs):
            return True
        rclpy.spin_once(node, timeout_sec=0.1)
    return False


def main(argv):
    ns_node, request_id, mode, timeout = argv[0], argv[1], argv[2], float(argv[3])
    qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=10)
    rclpy.init()
    node = rclpy.create_node("mask_geometry_e2e_client")
    got = []
    out_topic = ns_node + "/output/geometry"
    node.create_subscription(ObjectGeometryArray, out_topic, got.append, qos)
    pub_f = node.create_publisher(Frame, ns_node + "/input/frame", qos)
    pub_s = node.create_publisher(SegmentationResult, ns_node + "/input/segmentation", qos)
    deadline = time.monotonic() + 30
    if not wait_matched(node, [pub_f, pub_s], deadline):
        print("e2e_client: node inputs not matched within 30 s", file=sys.stderr)
        return 2
    # Let the output publisher discover our subscription too.
    while time.monotonic() < deadline and node.count_publishers(out_topic) == 0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.count_publishers(out_topic) == 0:
        print("e2e_client: no publisher on output/geometry within 30 s", file=sys.stderr)
        return 2
    pub_f.publish(frame(request_id, 1500 if mode == "valid" else 0))
    pub_s.publish(segmentation(request_id))
    end = time.monotonic() + timeout
    while time.monotonic() < end and not got:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not got:
        print(json.dumps({"received": False}))
    else:
        a = got[0]
        print(json.dumps({
            "received": True,
            "request_id": a.header.request_id,
            "geometries": [{
                "prompt_name": g.prompt_name,
                "instance_id": g.instance_id,
                "centroid": [g.centroid.x, g.centroid.y, g.centroid.z],
                "coef": list(g.plane.coef),
                "n_points": g.points.width * g.points.height,
            } for g in a.geometries],
        }))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
