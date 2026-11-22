"""Worker executed by the sourced ROS workspace's own Python 3 (including Python 3.8)."""

import array
import json
import os
import select
import signal
import subprocess
import sys
import threading
import time
import uuid
from collections import deque


def plain(obj):
    if hasattr(obj, "get_fields_and_field_types"):
        return {k: plain(getattr(obj, k)) for k in obj.get_fields_and_field_types()}
    if hasattr(obj, "__slots__"):
        return {k: plain(getattr(obj, k)) for k in obj.__slots__}
    if isinstance(obj, (tuple, list, array.array, bytes, bytearray)):
        return [plain(v) for v in obj]
    return obj


def poll(predicate, tick, timeout, description):
    end = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= end:
            raise TimeoutError(description)
        tick()


def check_motion_status(msg):
    if (msg.ctrl_mode, msg.arm_status, msg.motion_status, msg.err_code) != (1, 0, 0, 0):
        raise RuntimeError("Physical motion requires healthy stationary CAN feedback on arm_status")


def check_subscribers(expected, names):
    controllers = [
        name for name in names if name.rsplit("/", 1)[-1].startswith("piper_ctrl_single_node")
    ]
    if controllers != [expected]:
        raise RuntimeError(
            "Joint/pose topic must reach the intended PiPER node exclusively among PiPER controllers: "
            + repr(controllers)
        )


def noetic(req):
    import rosgraph
    import rospy
    from genpy.message import fill_message_args
    from roslib.message import get_message_class, get_service_class

    rospy.init_node("armrobot_mcp", anonymous=True, disable_signals=True)
    op, name = req["op"], req.get("name")
    if op == "graph":
        master = rosgraph.Master(rospy.get_name())
        pubs, subs, srvs = master.getSystemState()
        return {
            "topics": master.getTopicTypes(),
            "publishers": pubs,
            "subscribers": subs,
            "services": srvs,
        }
    if op == "param_get":
        return {"value": rospy.get_param(name)}
    if op == "param_set":
        rospy.set_param(name, req["value"])
        return {"stored": rospy.get_param(name), "driver_restart_may_be_required": True}
    if op == "service":
        cls = get_service_class(req["type"])
        if cls is None:
            raise RuntimeError("Missing workspace service class: " + req["type"])
        msg = cls._request_class()
        fill_message_args(msg, [req["data"]])
        rospy.wait_for_service(name, timeout=req["timeout"])
        return {"service_response": plain(rospy.ServiceProxy(name, cls)(msg))}
    cls = get_message_class(req["type"])
    if cls is None:
        raise RuntimeError("Missing workspace message class: " + req["type"])
    if op == "read":
        return {"message": plain(rospy.wait_for_message(name, cls, timeout=req["timeout"]))}
    pub = rospy.Publisher(name, cls, queue_size=None, latch=False)
    msg = cls()
    fill_message_args(msg, [req["data"]])
    poll(
        lambda: pub.get_num_connections() > 0,
        lambda: time.sleep(0.05),
        req["timeout"],
        "No matching subscriber",
    )
    if req.get("status_topic"):
        subscribers = dict(rosgraph.Master(rospy.get_name()).getSystemState()[1]).get(name, [])
        check_subscribers(req["driver"], subscribers)
        status = rospy.wait_for_message(
            req["status_topic"], get_message_class("piper_msgs/PiperStatusMsg"), timeout=req["timeout"]
        )
        check_motion_status(status)
    pub.publish(msg)
    return {"published_once": True, "topic": name}


def foxy(req):
    import rclpy
    from rosidl_runtime_py.set_message import set_message_fields
    from rosidl_runtime_py.utilities import get_message, get_service

    rclpy.init(args=[])
    node = rclpy.create_node("armrobot_mcp_" + uuid.uuid4().hex[:12])
    tick = lambda: rclpy.spin_once(node, timeout_sec=0.05)
    op, name = req["op"], req.get("name")
    try:
        if op == "graph":
            until = time.monotonic() + 1.2
            while time.monotonic() < until:
                tick()
            return {
                "topics": node.get_topic_names_and_types(),
                "services": node.get_service_names_and_types(),
                "nodes": node.get_node_names_and_namespaces(),
            }
        if op == "service":
            pkg, typ = req["type"].split("/")
            cls = get_service(pkg + "/srv/" + typ)
            client = node.create_client(cls, name)
            if not client.wait_for_service(timeout_sec=req["timeout"]):
                raise TimeoutError("Service unavailable: " + name)
            msg = cls.Request()
            set_message_fields(msg, req["data"])
            future = client.call_async(msg)
            poll(future.done, tick, req["timeout"], "Service reply timed out; command outcome unknown")
            return {"service_response": plain(future.result())}
        pkg, typ = req["type"].split("/")
        cls = get_message(pkg + "/msg/" + typ)
        if op == "read":
            messages = []
            node.create_subscription(cls, name, messages.append, 10)
            poll(lambda: bool(messages), tick, req["timeout"], "No fresh topic sample")
            return {"message": plain(messages[-1])}
        pub = node.create_publisher(cls, name, 10)
        msg = cls()
        set_message_fields(msg, req["data"])
        poll(lambda: pub.get_subscription_count() > 0, tick, req["timeout"], "No matching subscriber")
        if req.get("status_topic"):
            endpoints = node.get_subscriptions_info_by_topic(name)
            names = [ep.node_namespace.rstrip("/") + "/" + ep.node_name for ep in endpoints]
            check_subscribers(req["driver"], names)
            samples = []
            node.create_subscription(
                get_message("piper_msgs/msg/PiperStatusMsg"), req["status_topic"], samples.append, 10
            )
            poll(lambda: bool(samples), tick, req["timeout"], "No fresh driver status")
            check_motion_status(samples[-1])
        pub.publish(msg)
        # DDS delivery is asynchronous. Keep the writer alive briefly; execution is confirmed from telemetry.
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            tick()
        return {"published_once": True, "topic": name}
    finally:
        node.destroy_node()
        rclpy.shutdown()


def supervise(argv):
    # stdin is a lease held by the MCP server. Closing the pipe also stops the launched group.
    child = subprocess.Popen(
        argv,
        start_new_session=True,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    tail = deque(maxlen=8)

    def drain():
        while True:
            chunk = child.stdout.read1(512)
            if not chunk:
                break
            tail.append(chunk)

    drainer = threading.Thread(target=drain, daemon=True)
    drainer.start()
    try:
        print(json.dumps({"pid": child.pid}), flush=True)
        while child.poll() is None:
            if select.select([sys.stdin], [], [], 0.3)[0]:
                break
    finally:
        for sig, seconds in ((signal.SIGINT, 4), (signal.SIGTERM, 1), (signal.SIGKILL, 1)):
            try:
                os.killpg(child.pid, sig)
            except ProcessLookupError:
                break
            try:
                child.wait(timeout=seconds)
            except subprocess.TimeoutExpired:
                continue
            # roslaunch normally reaps its descendants; also handle an orphaned process group.
            try:
                os.killpg(child.pid, 0)
            except ProcessLookupError:
                break
        child.wait(timeout=2)
    drainer.join(timeout=1)
    return {"exit_code": child.returncode, "log_tail": b"".join(tail)[-2048:].decode("utf-8", "replace")}


if __name__ == "__main__":
    req = json.loads(sys.argv[1])
    if os.environ.get("ROS_DISTRO") != req["distro"]:
        sys.exit("Sourced ROS_DISTRO does not match " + req["distro"])
    if req["op"] == "launch":
        result = supervise(req["argv"])
    elif req["op"] == "param_cli":
        p = subprocess.run(
            req["argv"], check=True, stdout=subprocess.PIPE, text=True, timeout=req["timeout"]
        )
        result = {"output": p.stdout.strip(), "driver_restart_may_be_required": True}
    else:
        result = (noetic if req["distro"] == "noetic" else foxy)(req)
    print("ARMROBOT_RESULT " + json.dumps(result, allow_nan=False), flush=True)
    if req["op"] == "launch" and result["exit_code"]:
        code = result["exit_code"]
        sys.exit(code if code > 0 else 128 - code)
