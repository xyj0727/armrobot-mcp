"""Run against the official Windows plugin with its native DLL/reader replaced by its test doubles."""
import argparse
import json
import os
from pathlib import Path
import runpy
import sys
import tempfile
import time
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sdk_backend import Session, settings
from sdk_worker import run


def mock_worker(pipe):
    import agx_cando.bus as plugin
    fixture = runpy.run_path(os.environ["QA_CANDO_FIXTURE"])
    dll = fixture["FakeDll"](device_count=2)
    indexes = []
    malloc = dll.cando_malloc.func

    def capture_index(handle, index, result):
        indexes.append(index)
        return malloc(handle, index, result)

    dll.cando_malloc.func = capture_index

    class Receiver(fixture["FakeReceiver"]):
        def recv(self, timeout):
            time.sleep(.015)
            return 0x2A1, 8, bytes([1, 0, 1, 0, 0, 0, 0, 0]), time.time()

    # The package's entry point and PiPER SDK are real. The test never loads a vendor native DLL.
    with patch.object(plugin, "load_cando_dll", return_value=dll), patch.object(plugin, "NativeReceiver", Receiver):
        run(pipe)
    data = {"indexes": indexes, "mode": dll.started_mode, "timing": dll.last_timing,
            "frames": [[f["can_id"], f["data"].hex()] for f in dll.sent_frames],
            "closed": dll.closed, "freed": dll.freed, "events": dll.events}
    Path(os.environ["QA_CANDO_LOG"]).write_text(json.dumps(data), encoding="utf8")


def main(upstream_checkout):
    fixture = upstream_checkout / "tests" / "test_smoke.py"
    assert fixture.is_file(), "Pass the checked-out python-can-agx-cando repository as the argument."
    assert sys.platform == "win32", "The package only supports Windows."
    with tempfile.TemporaryDirectory() as directory:
        output = Path(directory) / "wire.json"
        os.environ.update(ARMROBOT_SDK_PROTOCOL="v2", ARMROBOT_SDK_CHANNEL="01", ARMROBOT_SDK_WRITES="0",
                          ARMROBOT_CONTROL_BACKEND="sdk", QA_CANDO_FIXTURE=str(fixture.resolve()), QA_CANDO_LOG=str(output))
        os.environ.pop("ARMROBOT_SDK_BUS", None)
        assert settings() == ("v2", "1", "agx_cando")
        for bad in ("-1", "can0", "255", "1.0"):
            with patch.dict(os.environ, ARMROBOT_SDK_CHANNEL=bad):
                try:
                    settings()
                except ValueError:
                    pass
                else:
                    raise AssertionError(f"Unexpected channel {bad}")
        sdk = Session(worker_script=__file__)
        try:
            info = sdk.open()
            assert info["bus"] == "agx_cando" and info["channel"] == "1"
            until = time.monotonic() + 2
            while time.monotonic() < until:
                status = sdk.call("GetArmStatus", {})
                if status["age_seconds"] is not None:
                    break
                time.sleep(.01)
            assert status["result"]["arm_status"]["ctrl_mode"]["value"] == 1
            assert sdk.call("SearchPiperFirmwareVersion", {})["frames_sent"] == 1
        finally:
            sdk.close()
        wire = json.loads(output.read_text(encoding="utf8"))
        assert wire["indexes"] == [1] and wire["timing"] == [1, 12, 2, 1, 3], wire
        assert wire["mode"] == (1 << 3 | 1 << 8), wire
        assert wire["frames"] == [[0x4AF, "0100000000000000"]] and wire["closed"] and wire["freed"], wire
        print("agx_cando mock passed: passive open, channel 1, 1 Mbit/s, normal/no echo, status, query, close")


if __name__ == "__main__" and sys.argv[1:] == ["--sdk-worker"]:
    from sdk_worker import WorkerPipe
    mock_worker(WorkerPipe())
elif __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("upstream_checkout", type=Path)
    main(parser.parse_args().upstream_checkout)
