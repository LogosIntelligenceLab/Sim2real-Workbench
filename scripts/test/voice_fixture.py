"""Isolate prompt integration tests from the machine's speaker and Workbench."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time


HARDWARE = Path(__file__).resolve().parents[2] / "src/hardware"


@contextmanager
def voice_fixture(directory, robot="g1", provider="fixture/speaker", driver=None, settings=None):
    base = Path(directory)
    package, name = provider.split("/")
    prefix = base / "provider"
    marker = prefix / "share/ament_index/resource_index/packages" / package
    marker.parent.mkdir(parents=True, exist_ok=True)
    marker.touch()
    program = prefix / "lib" / package / name
    program.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(driver or HARDWARE / "examples/demo_bot/demo_voice", program)
    program.chmod(0o755)
    log = base / "spoken.txt"
    config = base / "voice.yaml"
    config.write_text(json.dumps(dict(driver="profile", **(settings or {}))))
    path = str(base / "voice.sock")
    env = dict(os.environ, SIM2REAL_VOICE_SOCKET=path,
               AMENT_PREFIX_PATH=str(base) + os.pathsep + os.environ.get("AMENT_PREFIX_PATH", ""))
    service_env = dict(env, AMENT_PREFIX_PATH=str(prefix) + os.pathsep + env["AMENT_PREFIX_PATH"])
    with log.open("a") as out:
        service = subprocess.Popen([sys.executable, HARDWARE / "voice/voice_node", "--robot", robot,
                                    "--config", config, "--provider", provider,
                                    "--language-file", base / "language.json"], env=service_env, stderr=out)
        try:
            status = Path(path + ".json")
            end = time.monotonic() + 6
            while not status.exists() or not json.loads(status.read_text())["ready"]:
                if service.poll() is not None or time.monotonic() > end:
                    raise RuntimeError(log.read_text())
                time.sleep(.02)
            yield env, log
        finally:
            service.terminate()
            service.wait(timeout=5)
