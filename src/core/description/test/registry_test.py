"""Test loading independent ament profiles without invoking an SDK."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def run(*args, ok=True):
    p = subprocess.run([sys.argv[1], *args], text=True, capture_output=True, timeout=5)
    if ok:
        assert not p.returncode, p.stderr
        return json.loads(p.stdout)
    assert p.returncode == 2 and p.stderr, (p.returncode, p.stdout)


with tempfile.TemporaryDirectory() as directory:
    prefix = Path(directory)
    os.environ["AMENT_PREFIX_PATH"] = directory
    assert set(run("list")) == {"g1"}
    assert run("describe", "g1")["motor_ids"] == list(range(29))
    marker = prefix / "share/ament_index/resource_index/robot_bodies/lab_kit"
    marker.parent.mkdir(parents=True)
    marker.write_text("lab_package\n")
    path = prefix / "share/lab_package/robot.json"
    path.parent.mkdir()
    (path.parent / "robot.xml").touch()
    info = dict(schema_version=1, robot="lab_kit", vendor="lab", asset="lab_kit_v1",
                simulation_model="robot.xml", root_body="base", joints=[f"axis_{i}" for i in range(256)],
                temperature_provider="lab_temperature")
    path.write_text(json.dumps(info))
    assert "lab_kit" in run("list")
    assert run("describe", "g1")["hand_id"] == "revo2"
    default = run("describe", "g1")
    assert default["startup_driver"] == "unitree"
    assert default["require_velocity"]
    assert default["temperature_provider"] == "unitree_hg"
    assert not run("describe", "lab_kit")["require_velocity"]
    assert default["raw_recording"] and default["require_wbc"] and default["pico_guide"]
    assert not run("describe", "lab_kit")["raw_recording"]
    path.write_text(json.dumps({**info, "require_wbc": True, "pico_guide": True}))
    assert run("describe", "lab_kit")["require_wbc"] and run("describe", "lab_kit")["pico_guide"]
    path.write_text(json.dumps(info))
    assert default == run("describe", "g1", "--hand", "revo2")
    assert all(len(side["joints"]) == 6 for side in default["hand_sides"].values())
    assert set(default["hand_sides"]) == {"left", "right"}
    assert "g1_revo2" not in run("list")
    run("describe", "g1_revo2", ok=False)
    for key in ("planner_config", "vla_config"):
        path.write_text(json.dumps({**info, key: "robot.xml"}))
        assert run("describe", "lab_kit")[key] == str(path.parent/"robot.xml")
    path.write_text(json.dumps(info))
    result = run("describe", "lab_kit")
    assert result["simulation_model"] == str(path.parent/"robot.xml")
    assert result["temperature_provider"] == "lab_temperature" and not result["driver"]
    assert result["joints"] == info["joints"]
    run("describe", "lab_kit_v1", ok=False)
    # A standalone overlay adds a hand to both a built-in and an external robot.
    hand_index = marker.parent.parent / "robot_hand_assemblies"
    hand_index.mkdir()
    (path.parent / "hands").mkdir()
    for robot, asset in [("g1", "g1_29dof"), ("lab_kit", info["asset"])]:
        name = robot + "_pinch"
        (hand_index / name).write_text("lab_package")
        file = path.parent / "hands" / (name + ".json")
        side = dict(joints=["grip"], lower=[-1], upper=[1], rest=[0])
        hand = dict(schema_version=1, id="pinch", robot=robot, body_asset=asset, asset=name + "_v1",
                    label="Pinch", driver="gripper", simulation_model="robot.xml", left=side)
        file.write_text(json.dumps(hand))
        selected = run("describe", robot, "--hand", "pinch")
        bare = run("describe", robot, "--hand", "none")
        assert selected["startup_driver"] == ("unitree" if robot == "g1" else "")
        assert selected["joints"] == bare["joints"] and selected["asset"] == bare["asset"]
        assert selected["hand_asset"] == name + "_v1" and selected["hand_driver"] == "gripper"
        assert list(selected["hand_sides"]) == ["left"] and not bare["hand_sides"]
        assert not bare["hand_id"] and selected["hand_options"]["pinch"] == "Pinch"
        assert selected["dataset_export"] == bare["dataset_export"]
        assert not selected["vla"] and not selected["scene_model"]
        assert run("describe", robot)["hand_id"] == ("revo2" if robot == "g1" else "")
        run("describe", robot, "--hand", "unknown", ok=False)
        for change in (dict(body_asset="wrong"), dict(legacy_default=True), dict(id="wrong"), dict(asset=asset),
                       dict(asset="g1_revo2"), dict(driver="../x"), dict(left={}),
                       dict(hand_mapping="../mapping.json"), dict(left={**side,"rest":[2]}),
                       dict(left={**side,"joints":[bare["joints"][0]]}), dict(left={**side,"upper":[]}),
                       dict(left={**side,"tolerance":-1}), dict(left={**side,"rest":[float("nan")]})):
            file.write_text(json.dumps({**hand, **change}))
            run("describe", robot, "--hand", "pinch", ok=False)
            assert run("describe", robot)["asset"] == asset
        file.write_text('{"id":"spoof",' + json.dumps(hand)[1:])
        run("describe", robot, "--hand", "pinch", ok=False)
        file.unlink()
        (hand_index / name).unlink()
    for change in [dict(robot="other"), dict(joints=[]), dict(joints=["same", "same"]),
                   dict(asset="g1_29dof"),
                   dict(motor_ids=[1, 2]), dict(driver="unitree"), dict(driver="../bad"), dict(asset="g1_revo2"),
                   dict(temperature_provider="pkg/exe"), dict(voice_provider="/bin/sh"), dict(simulation_model="../other.xml"),
                   dict(simulation_model="/etc/hosts"), dict(wbc_config="missing.yaml"),
                   dict(unknown=True), dict(schema_version=2)]:
        path.write_text(json.dumps({**info, **change}))
        run("describe", "lab_kit", ok=False)
    path.write_text('{"asset":"ambiguous",' + json.dumps(info)[1:])
    run("describe", "lab_kit", ok=False)
    # A bad extension may not redirect a previously trusted physical motor map.
    assert run("describe", "g1")["driver"] == "unitree"

    # A broken package cannot hide unrelated layouts. Conflicting assets are
    # never selected by which package happens to be enumerated first.
    marker.with_name("arm").write_text("arm_description")
    arm = prefix / "share/arm_description/robot.json"
    arm.parent.mkdir()
    arm.write_text(json.dumps(dict(schema_version=1, robot="arm", vendor="lab", asset="arm_v1",
                                   root_body="base", joints=["axis"])))
    assert "arm" in run("list") and "lab_kit" not in run("list")
    assert run("describe", "arm")["joints"] == ["axis"]
    for name in ("arm_v1", "arm"):
        path.write_text(json.dumps({**info, "asset": name}))
        assert not {"lab_kit", "arm"}.intersection(run("list"))
        run("describe", "lab_kit", ok=False)
        run("describe", "arm", ok=False)
