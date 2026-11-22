"""End-to-end joint test using an isolated, responsive python-can virtual device."""
import json
import os
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import threading
import time
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sdk_backend import Session
from sdk_targets import register
from sdk_worker import run as worker
from check_sdk_offline import Registry, must_fail


def device(bus, scenario, log, finished):
    import can
    def send(identifier, data):
        bus.send(can.Message(arbitration_id=identifier, is_extended_id=False, data=data))
    angles = [2500, 10000, -31500, 0, 4000, 9000]
    mode = 2
    last = 0
    while not finished.is_set():
        now = time.monotonic()
        if now - last >= .02:
            send(0x2A1, bytes([1, 0, mode, 0, 0, 0, 0, 0]))
            for i in range(6):
                send(0x261 + i, bytes([0, 0, 0, 0, 0, 64, 0, 0]))
            for i in range(3):
                if scenario != "missing" or i != 1:
                    send(0x2A5+i, struct.pack(">ii", *angles[2*i:2*i+2]))
            last = now
        frame = bus.recv(.005)
        if frame is None:
            continue
        identifier = frame.arbitration_id
        data = frame.data
        with log.open("a", encoding="utf8") as sink:
            print(json.dumps([identifier, list(data)]), file=sink)
        if identifier == 0x151 and scenario != "no_mode_ack":
            mode = data[1]
        if identifier == 0x472 and data[1] == 1:
            send(0x473, struct.pack(">BhhHx", data[0], 1500, -1500, 100))
        if 0x155 <= identifier <= 0x157:
            first = 2 * (identifier - 0x155)
            angles[first:first+2] = struct.unpack(">ii", data)


def virtual_worker(pipe):
    import can
    from piper_sdk.hardware_port.can_encapsulation_v0_4_0 import C_STD_CAN
    assert os.environ["ARMROBOT_SDK_BUS"] == "virtual"
    finished = threading.Event()
    with can.Bus(interface="virtual", channel=os.environ["ARMROBOT_SDK_CHANNEL"]) as bus:
        peer = threading.Thread(target=device, args=(bus, os.environ["QA_SCENARIO"],
                                Path(os.environ["QA_CAN_LOG"]), finished), daemon=True)
        peer.start()
        def fail_second_frame(port, identifier, *args, **kwargs):
            if identifier == 0x156 and os.environ["QA_SCENARIO"] == "partial":
                return port.CAN_STATUS.SEND_MESSAGE_FAILED
            return original(port, identifier, *args, **kwargs)
        original = C_STD_CAN.SendCanMessage
        try:
            with patch.object(C_STD_CAN, "SendCanMessage", fail_second_frame):
                worker(pipe)
        finally:
            finished.set()
            peer.join()


def exercise(scenario, protocol, log):
    session, tools = Session(worker_script=__file__), Registry()
    register(tools, session)
    os.environ.update(ARMROBOT_SDK_BUS="virtual", ARMROBOT_SDK_CHANNEL="joint-e2e-" + scenario + protocol,
                      ARMROBOT_SDK_PROTOCOL=protocol, ARMROBOT_SDK_WRITES="1",
                      QA_SCENARIO=scenario, QA_CAN_LOG=str(log))
    session.open()
    try:
        until = time.monotonic() + 2
        while time.monotonic() < until and session.call("GetArmStatus", {})["age_seconds"] is None:
            time.sleep(.02)
        plan = lambda: tools["sdk_plan_joint_target"]({"J3": 12.5}, True, speed_percent=17)
        if scenario == "missing":
            must_fail(plan, "fresh feedback")
            return
        prepared = plan()
        assert prepared["target_deg"] == {"J1": 2.5, "J2": 10, "J3": -19, "J4": 0, "J5": 4, "J6": 9}
        assert prepared["limits_queried"]
        token = prepared["plan_id"]
        if scenario == "partial":
            must_fail(lambda: tools["sdk_apply_joint_target"](token), "after 1 CAN frame")
            outcome = tools["sdk_target_feedback"](token)
            assert outcome["dispatch_state"] == "outcome_unknown" and not outcome["arrival_verified"]
            must_fail(lambda: tools["sdk_apply_joint_target"](token), "consumed")
            return
        if scenario == "no_mode_ack":
            must_fail(lambda: tools["sdk_apply_joint_target"](token), "No target was sent")
            assert tools["sdk_target_feedback"](token)["dispatch_state"] == "target_not_submitted"
            must_fail(lambda: tools["sdk_apply_joint_target"](token), "consumed")
            assert not any(0x155 <= x[0] <= 0x157 for x in map(json.loads, log.read_text().splitlines()))
            return
        receipt = tools["sdk_apply_joint_target"](token)
        assert receipt["target_frames"] == 3 and receipt["mode_feedback_verified"] and not receipt["arrival_verified"]
        must_fail(lambda: tools["sdk_apply_joint_target"](token), "consumed")
        until = time.monotonic() + 2
        while time.monotonic() < until:
            observed = tools["sdk_target_feedback"](token)
            if observed["arrival_verified"]:
                break
            time.sleep(.02)
        assert observed["arrival_verified"] and observed["at_target"], observed
        wire = [x for x in map(json.loads, log.read_text().splitlines()) if x[0] != 0x472]
        assert [x[0] for x in wire] == [0x151, 0x155, 0x156, 0x157], wire
        assert wire[0][1][:4] == [1, 1, 17, 0]
        assert list(struct.unpack(">ii", bytes(wire[2][1]))) == [-19000, 0]
    finally:
        session.close()


if __name__ == "__main__" and sys.argv[1:] == ["--sdk-worker"]:
    from sdk_worker import WorkerPipe
    virtual_worker(WorkerPipe())
elif __name__ == "__main__":
    with TemporaryDirectory() as directory:
        for protocol in ("legacy", "v2", "v3"):
            for scenario in ("success", "no_mode_ack", "missing", "partial"):
                exercise(scenario, protocol, Path(directory) / (scenario+protocol+".log"))
                print(protocol, scenario, "passed")
