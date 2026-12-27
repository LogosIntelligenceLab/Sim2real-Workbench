#!/usr/bin/python3 -I
"""Optional Linux sudo entry point for the three Sim2Real scheduling roles."""
import os
from pathlib import Path
import sys

PRIORITY = {"ros": 1, "control": 2, "io": 3}
CPU = Path("/sys/fs/cgroup/cpu")


def status(tid):
    fields = {}
    for line in Path(f"/proc/{tid}/status").read_text().splitlines():
        key, _, value = line.partition(":")
        if key in ("Tgid", "PPid", "Uid"):
            fields[key] = tuple(map(int, value.split()))
    return fields


def caller_pid():
    # sudo may exec directly, fork, or also run a separate terminal monitor.
    pid = os.getppid()
    for _ in range(2):
        if not os.path.samefile(f"/proc/{pid}/exe", "/usr/bin/sudo"):
            break
        pid = status(pid)["PPid"][0]
    return pid


def authorize(uid, caller, tid, role):
    if uid <= 0 or min(caller, tid) <= 1 or role not in PRIORITY:
        raise PermissionError("invalid caller, target or role")
    owner, target = status(caller), status(tid)
    if owner["Uid"] != (uid,) * 4 or target["Uid"] != (uid,) * 4:
        raise PermissionError("target and caller must belong to the invoking user")
    leader = target["Tgid"][0]
    if role == "io":
        valid = leader == tid and target["PPid"] == (caller,)
    elif role == "control":
        valid = leader == tid == caller
    else:
        valid = leader == caller and tid != caller
    if not valid:
        raise PermissionError("target does not match the requested scheduling role")


def needs_cpu_budget(tid):
    # Only the v1 CPU controller has per-group RT budgets.
    for line in Path(f"/proc/{tid}/cgroup").read_text().splitlines():
        _, controllers, name = line.split(":", 2)
        if "cpu" not in controllers.split(","):
            continue
        if ".." in Path(name).parts:
            raise ValueError("invalid CPU group")
        budget = CPU / name.lstrip("/") / "cpu.rt_runtime_us"
        if budget.is_file() and int(budget.read_text()) == 0:
            if int((CPU / "cpu.rt_runtime_us").read_text()) == 0:
                raise PermissionError("no root CPU realtime bandwidth")
            return True
    return False


def promote(uid, caller, tid, role):
    authorize(uid, caller, tid, role)
    policy = os.sched_getscheduler(tid)
    if policy not in (os.SCHED_OTHER, os.SCHED_FIFO, os.SCHED_RR):
        raise PermissionError("unsupported scheduling policy")
    priority = max(PRIORITY[role], os.sched_getparam(tid).sched_priority)
    if needs_cpu_budget(tid):
        authorize(uid, caller, tid, role)
        (CPU / "tasks").write_text(f"{tid}\n")
    authorize(uid, caller, tid, role)
    os.sched_setscheduler(tid, os.SCHED_RR if policy == os.SCHED_RR else os.SCHED_FIFO,
                          os.sched_param(priority))


if __name__ == "__main__":
    try:
        if os.geteuid() != 0 or len(sys.argv) != 4 or sys.argv[1] != "promote":
            raise PermissionError("expected sudo helper promote TID {ros,control,io}")
        promote(int(os.environ["SUDO_UID"]), caller_pid(), int(sys.argv[2]), sys.argv[3])
    except (KeyError, ValueError, OSError, OverflowError) as error:
        sys.exit(f"Sim2Real scheduling: {error}")
