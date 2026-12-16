"""One-host ROS 2 round trip. No LAN peer, motor commands or production database."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid

HERE = Path(__file__).resolve().parent
CLI = [sys.executable, "-B", str(HERE / "parcel_link.py")]


@contextmanager
def receiver(work, name, *args):
    log = work / (name + ".log")
    with log.open("w") as stream:
        proc = subprocess.Popen([*CLI, "receive", *args], cwd=HERE, stdout=stream,
                                stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 12
            while "READY " not in log.read_text():
                if proc.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f"{name} startup failed\n{log.read_text()}")
                time.sleep(0.1)
            yield
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()


def invoke(*args):
    out = subprocess.run([*CLI, *args], cwd=HERE, check=True, timeout=55,
                         stdout=subprocess.PIPE, text=True)
    return [json.loads(line) for line in out.stdout.splitlines()]


def run():
    if os.environ.get("ROS_DISTRO") != "humble":
        sys.exit("Run source /opt/ros/humble/setup.bash first.")
    with tempfile.TemporaryDirectory(prefix="parcel-humble-") as name:
        work = Path(name)
        os.environ.update(HOME=name, ROS_LOG_DIR=str(work / "logs"))
        # Test on loopback, outside the workcell domain. Each process uses its default DB.
        domain = ["--domain", "98"]
        batch = ["--batch", "demo-" + uuid.uuid4().hex[:12]]
        with receiver(work, "inspection", *domain), receiver(work, "panda", "--panda", *domain):
            sent, = invoke("send", *domain, *batch, "--replay", "supply_four.json")
            assert sent["status"] == "stored" and sent["count"] == 4
            print("OK  NERO -> inspection (4)", flush=True)
            receipts = invoke("forward", *domain, *batch, "--decision", "inspection_results.json")
            assert len(receipts) == 4 and all(r["status"] == "stored" for r in receipts)
            duplicate, = invoke("forward", *domain, *batch, "--id", "OBJ_004",
                                "--label", "F", "--plate", "1")
            assert duplicate["status"] == "duplicate"
        # Read both databases after the receivers have exited.
        supply, = invoke("show", *batch)
        items = {o["id"]: o for o in supply["objects"]}
        labels = {o["id"]: o["label"] for o in json.loads((HERE/"inspection_results.json").read_text())}
        rows = [r["objects"][0] for r in invoke("show", "--panda", *batch)]
        assert len(rows) == 4 and {o["id"] for o in rows} == items.keys()
        for obj in rows:
            src = items[obj["id"]]
            assert (obj["type"], obj["size_mm"]) == (src["type"], src["observation"]["dims_mm"])
            assert obj["label_code"] == labels[obj["id"]] and obj["source"]["sha256"] == sent["sha256"]
            print(obj["id"], obj["type"], obj["size_mm"], "mm", obj["label"])
        print("PASS  inspection -> Panda (4), duplicate, readback after shutdown")


if __name__ == "__main__":
    run()
