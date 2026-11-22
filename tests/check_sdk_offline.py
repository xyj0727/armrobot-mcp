"""Offline regression checks against the actual SDK's virtual CAN backend."""
import inspect
import json
import os
from pathlib import Path
import struct
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sdk_backend import CLASSES, REVISION, catalog, parameters, register
from sdk_worker import Feedback, call


def must_fail(fn, match):
    try:
        fn()
    except (RuntimeError, ValueError) as exc:
        assert match in str(exc), (match, str(exc))
    else:
        raise AssertionError(f"Expected failure {match}")


class Registry(dict):
    def tool(self):
        def register(func):
            self[func.__name__] = func
            return func
        return register


def matrix(cls, protocol):
    import can
    arm = cls("matrix-" + protocol, can_auto_init=False, start_sdk_joint_limit=True, start_sdk_gripper_limit=True)
    arm.CreateCanBus("matrix-" + protocol, bustype="virtual")
    port = arm.GetCanBus()
    feedback = Feedback(arm)
    def inject(identifier, data):
        port.callback_function(can.Message(timestamp=time.time(), arbitration_id=identifier, is_extended_id=False, data=data))
    def refresh(mode):
        inject(0x2A1, bytes([1, 0, mode, 0, 0, 0, 0, 0]))
        for i in range(1, 7):
            inject(0x260 + i, bytes([0, 0, 0, 0, 0, 64, 0, 0]))
            inject(0x473, struct.pack(">BhhHx", i, 1000 + i, -1000 - i, 100))
            inject(0x47C, struct.pack(">BH5x", i, 100+i))
    def invoke(name, args):
        return call(arm, protocol, "virtual", feedback, name, args)
    for name, op in catalog(protocol).items():
        refresh({"JointCtrl": 1, "EndPoseCtrl": 2, "MoveCAxisUpdateCtrl": 3,
                 "JointMitCtrl": 6 if protocol == "v3" else 4}.get(name, 1))
        args = {}
        for key, spec in op["parameters"].items():
            if "default" in spec:
                continue
            args[key] = spec.get("enum", [1 if key == "motor_num" else 0])[0]
        if name == "SetInstructionResponse":
            must_fail(lambda: invoke(name, args), "deprecated")
            continue
        result = invoke(name, args)
        if name == "GetAllMotorAngleLimitMaxSpd":
            motors = result["result"]["all_motor_angle_limit_max_spd"]["motor"]
            assert all(motors[i]["motor_num"] == i and motors[i]["max_angle_limit"] == 1000+i for i in range(1,7))
        if name == "GetAllMotorMaxAccLimit":
            motors = result["result"]["all_motor_max_acc_limit"]["motor"]
            assert all(motors[i]["joint_motor_num"] == i and motors[i]["max_joint_acc"] == 100+i for i in range(1,7))
        if op["kind"] in ("query", "command") and not name.startswith("SetSDK"):
            assert result["frames_sent"] > 0 and result["device_outcome_verified"] is False, name
        if name == "EndPoseCtrl":
            assert result["frames_sent"] == 3 and not result["site_axis_limits_checked"]
            original_send = port.SendCanMessage
            pending = [port.CAN_STATUS.SEND_MESSAGE_SUCCESS, port.CAN_STATUS.SEND_MESSAGE_FAILED]
            port.SendCanMessage = lambda *v, **kw: pending.pop(0)
            try:
                must_fail(lambda: invoke(name, args), "interrupted after 1 CAN frame")
                assert pending == []
            finally:
                port.SendCanMessage = original_send
        if name == "JointCtrl":
            assert result["frames_sent"] == 3
            feedback.drives[1] = time.monotonic() - 1.2
            must_fail(lambda: invoke(name, args), "stale individual")
            refresh(1)
            changed = dict(args, joint_2=160000)
            must_fail(lambda: invoke(name, changed), "hardware limit")
        if name == "MoveCAxisUpdateCtrl":
            refresh(2)
            pose = dict.fromkeys(("X", "Y", "Z", "RX", "RY", "RZ"), 0)
            os.environ["ARMROBOT_SDK_CARTESIAN_LIMITS"] = "{}"
            must_fail(lambda: invoke("EndPoseCtrl", pose), "requires exactly")
            os.environ["ARMROBOT_SDK_CARTESIAN_LIMITS"] = json.dumps(dict.fromkeys(pose, [0, 1]))
            assert invoke("EndPoseCtrl", pose)["site_axis_limits_checked"]
            del os.environ["ARMROBOT_SDK_CARTESIAN_LIMITS"]
    original = arm.SearchPiperFirmwareVersion
    arm.SearchPiperFirmwareVersion = lambda: None
    must_fail(lambda: invoke("SearchPiperFirmwareVersion", {}), "without submitting")
    arm.SearchPiperFirmwareVersion = original
    port.Close()


def main():
    import piper_sdk
    os.environ.pop("ARMROBOT_SDK_CARTESIAN_LIMITS", None)
    registry = Registry()
    register(registry)
    for protocol in CLASSES:
        os.environ.update(ARMROBOT_SDK_PROTOCOL=protocol, ARMROBOT_SDK_CHANNEL="qa-offline",
                          ARMROBOT_SDK_BUS="virtual", ARMROBOT_SDK_WRITES="0")
        cls = getattr(piper_sdk, CLASSES[protocol])
        ops = catalog(protocol)
        verified = 0
        for name, op in ops.items():
            sig = inspect.signature(getattr(cls, name))
            assert list(op["parameters"]) == [k for k in sig.parameters if k != "self"], name
        extras = sorted(n for n, member in inspect.getmembers(cls, inspect.isroutine)
                        if not n.startswith("_") and n not in ops)
        assert set(extras) <= {"get_instance","CreateCanBus","ConnectPort","DisconnectPort","GetCanBus","ParseCANFrame"}
        assert registry["sdk_catalog"](protocol)["revision"] == REVISION
        opened = registry["sdk_open"]()
        assert opened["transport_open"] and not opened["hardware_feedback_verified"], opened
        for name, op in ops.items():
            if op["kind"] == "read":
                args = {}
                for key, spec in op["parameters"].items():
                    if "default" not in spec:
                        args[key] = spec["enum"][0]
                reply = registry["sdk_read"](name, args)
                assert reply["frames_sent"] == 0
                json.dumps(reply, allow_nan=False)
                verified += 1
        status = registry["sdk_read"]("GetArmStatus")["result"]
        assert status["time_stamp"] == 0 and "ctrl_mode" in status["arm_status"], status
        assert registry["sdk_call"]("EnableArm", protocol=protocol)["preview"]
        must_fail(lambda: registry["sdk_call"]("EnableArm", execute=True, protocol=protocol), "writes are off")
        assert registry["sdk_call"]("ArmParamEnquiryAndConfig", {"param_enquiry": 1}, True, protocol)["frames_sent"] == 1
        assert registry["sdk_call"]("PiperInit", execute=True, protocol=protocol)["frames_sent"] == 13
        registry["sdk_close"]()
        os.environ["ARMROBOT_SDK_WRITES"] = "1"
        registry["sdk_open"]()
        must_fail(lambda: registry["sdk_call"]("EnableArm", execute=True, protocol=protocol), "No recent")
        assert registry["sdk_call"]("EmergencyStop", {"emergency_stop": 1}, True, protocol)["frames_sent"] == 1
        registry["sdk_close"]()
        matrix(cls, protocol)
        print(protocol, len(ops), "operations,", verified, "reads, extras", extras)
    must_fail(lambda: parameters("v2", "JointMitCtrl", {"motor_num": 1, "pos_ref": float("nan"),
              "vel_ref": 0, "kp": 0, "kd": 0, "t_ref": 0}), "Invalid pos_ref")
    must_fail(lambda: parameters("v2", "MotionCtrl_2", {"move_spd_rate_ctrl": 101}), "within")


if __name__ == "__main__":
    main()
