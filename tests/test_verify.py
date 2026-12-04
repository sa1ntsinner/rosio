"""rosio verify: the parts that need no colcon."""

from __future__ import annotations

import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

from rosio import verify
from rosio.errors import UsageError

BUILD = """Starting >>> rover_perception
--- stderr: rover_perception
src/rover_perception/src/scan_filter.cpp: In member function 'void ScanFilter::on_scan()':
src/rover_perception/src/scan_filter.cpp:35:5: error: 'retrun' was not declared in this scope
gmake[2]: *** [CMakeFiles/scan_filter.dir/build.make:76: scan_filter.o] Error 1
---
Failed   <<< rover_perception [3.1s, exited with code 2]
Finished <<< rover_control [0.9s]
"""

RESULT = """build/rover_control/pytest.xml: 2 tests, 0 errors, 1 failure, 0 skipped
- rover_control.test.test_speed test_speed
  <<< failure message
    AssertionError: speed limit wrong
    assert (1 + 1) == 3
  >>>

Summary: 2 tests, 0 errors, 1 failure, 0 skipped
"""


def test_a_changed_file_maps_to_the_package_holding_it(tmp_path: Path):
    package = tmp_path / "src" / "rover_perception"
    (package / "src").mkdir(parents=True)
    (package / "package.xml").write_text("<package><name>rover_perception</name></package>")
    (tmp_path / "build" / "x").mkdir(parents=True)
    (tmp_path / "build" / "x" / "package.xml").write_text("<package><name>x</name></package>")
    files = [package / "src" / "scan_filter.cpp", tmp_path / "build" / "x" / "a.cpp"]
    files.append(tmp_path / "README.md")
    assert verify.workspace_root(package / "src") == tmp_path.resolve()
    touched = verify.touched_packages(tmp_path, files)
    assert touched == {"rover_perception": "src/rover_perception"}


def test_build_and_test_output_reduce_to_the_decisive_lines():
    paths = {"rover_perception": "src/rover_perception", "rover_control": "src/rover_control"}
    built = verify.parse_build(BUILD, paths)
    assert built["rover_control"] == {"build": "built", "errors": []}
    assert built["rover_perception"]["build"] == "build failed"
    assert built["rover_perception"]["errors"] == [
        "src/rover_perception/src/scan_filter.cpp:35: 'retrun' was not declared in this scope"
    ]
    tests = verify.parse_tests(RESULT)
    assert (tests["total"], tests["failed"]) == (2, 1)
    assert tests["failures"] == [
        {
            "name": "rover_control.test.test_speed test_speed",
            "line": "AssertionError: speed limit wrong",
        }
    ]
    rows = [{"name": name, **built[name]} for name in sorted(built)]
    rows[0]["tests"] = tests
    assert verify.lines({"ok": False, "packages": rows}, cap=3) == [
        "rover_control: built, 1 test failed",
        "  rover_control.test.test_speed test_speed: AssertionError: speed limit wrong",
        "... 2 lines cut, --json has them all",
    ]


def test_a_since_or_package_that_reads_as_an_option_is_refused(tmp_path: Path, monkeypatch):
    """The MCP tool hands both to git and colcon: --output= truncated any file the user can
    write, and --install-base installed wherever it named."""
    subprocess.run(["git", "init", "-q", str(tmp_path)], check=True)
    target = tmp_path / "written"
    with pytest.raises(UsageError):
        verify.verify(tmp_path, since=f"--output={target}", test=False)
    assert not target.exists()
    ran: list[list[str]] = []
    monkeypatch.setattr(verify, "_ready", lambda: ("colcon", None))
    monkeypatch.setattr(verify, "_run", lambda argv, *_: ran.append(argv) or (0, ""))
    with pytest.raises(UsageError):
        verify.verify(tmp_path, packages=["p", "--install-base", "/tmp/x"], test=False)
    assert ran == []


def test_a_collection_failure_is_named_from_its_own_package_output(tmp_path: Path, monkeypatch):
    """colcon prints packages in the order they finish, so the first pytest E line of the run
    can belong to another package's failed assertion."""
    tested = """--- output: aaa
E   AssertionError: aaa own assertion
---------- generated xml file: build/aaa/pytest.xml ----------
---
Finished <<< aaa [1.1s]
--- output: bbb
E   ModuleNotFoundError: No module named 'gone'
---
Failed   <<< bbb [1.0s, exited with code 2]
"""
    results = {
        "aaa": """- aaa.test.test_a test_a
  <<< failure message
    AssertionError: aaa own assertion
  >>>

Summary: 1 test, 0 errors, 1 failure, 0 skipped
""",
        "bbb": """- bbb
  <<< error message
    collection failure
  >>>

Summary: 1 test, 1 error, 0 failures, 0 skipped
""",
    }

    def run(argv: list[str], *_):
        if argv[1] == "build":
            return 0, "Finished <<< aaa [1s]" + chr(10) + "Finished <<< bbb [1s]" + chr(10)
        if argv[1] == "test":
            return 0, tested
        return 0, results[argv[-2].split("/")[-1]]

    _packages(tmp_path, "aaa", "bbb")
    monkeypatch.setattr(verify, "_ready", lambda: ("colcon", None))
    monkeypatch.setattr(verify, "_run", run)
    rows = verify.verify(tmp_path, packages=["aaa", "bbb"])["packages"]
    assert rows[1]["tests"]["failures"] == [
        {"name": "bbb", "line": "collection failure: ModuleNotFoundError: No module named 'gone'"}
    ]


def test_a_workspace_built_with_merge_install_is_built_and_tested_that_way(
    tmp_path: Path, monkeypatch
):
    """colcon refuses a build without --merge-install over a merged install directory, and
    its message tells the reader to remove that directory."""
    (tmp_path / "install").mkdir()
    (tmp_path / "install" / ".colcon_install_layout").write_text("merged\n", encoding="utf-8")
    ran: list[list[str]] = []

    def run(argv: list[str], *_):
        ran.append(argv)
        return 0, "Finished <<< aaa [1s]\n" if argv[1] == "build" else "Summary: 0 tests\n"

    _packages(tmp_path, "aaa")
    monkeypatch.setattr(verify, "_ready", lambda: ("colcon", None))
    monkeypatch.setattr(verify, "_run", run)
    verify.verify(tmp_path, packages=["aaa"])
    assert [argv[1] for argv in ran if "--merge-install" in argv] == ["build", "test"]


def _packages(root: Path, *names: str) -> None:
    for name in names:
        (root / "src" / name).mkdir(parents=True)
        (root / "src" / name / "package.xml").write_text(f"<package><name>{name}</name></package>")


def _built(argv: list[str], *_) -> tuple[int, str]:
    named = argv[argv.index("--packages-select") + 1 :] if "--packages-select" in argv else []
    return 0, "".join(f"Finished <<< {name} [1s]\n" for name in named if not name.startswith("-"))


def test_a_package_the_workspace_does_not_hold_gets_a_reason(tmp_path: Path, monkeypatch):
    _packages(tmp_path, "aaa")
    ran: list[list[str]] = []
    monkeypatch.setattr(verify, "_ready", lambda: ("colcon", None))
    monkeypatch.setattr(verify, "_run", lambda argv, *rest: ran.append(argv) or _built(argv))
    rows = verify.verify(tmp_path, packages=["aaa", "nope"], test=False)["packages"]
    assert "nope" not in ran[0]
    assert rows[1]["errors"] == ["no package named nope in this workspace"]
    assert verify.lines({"ok": False, "packages": rows})[1:] == [
        "nope: not built",
        "  no package named nope in this workspace",
    ]


@pytest.mark.skipif(
    len(list(Path("/opt/ros").glob("*/setup.bash"))) != 1, reason="needs one ROS release"
)
def test_the_sourced_release_reaches_the_build_and_not_the_caller(tmp_path: Path, monkeypatch):
    """An MCP server that ran verify once kept ROS in its own environment, and every later
    check extracted with a launch layer the session did not start with."""
    monkeypatch.delenv("AMENT_PREFIX_PATH", raising=False)
    monkeypatch.delenv("ROS_DISTRO", raising=False)
    _packages(tmp_path, "aaa")
    seen: list = []
    monkeypatch.setattr(
        verify, "_run", lambda argv, root, timeout, env=None: seen.append(env) or _built(argv)
    )
    verify.verify(tmp_path, packages=["aaa"], test=False)
    assert "ROS_DISTRO" not in os.environ
    assert seen and seen[0] and seen[0].get("ROS_DISTRO")


@pytest.mark.skipif(not hasattr(os, "killpg"), reason="process groups are posix")
def test_a_timeout_ends_the_whole_process_tree(tmp_path: Path):
    """colcon died and make kept compiling into build/."""
    pid_file = tmp_path / "pid"
    script = (
        "import subprocess, time\n"
        "child = subprocess.Popen(['sleep', '60'])\n"
        f"open({str(pid_file)!r}, 'w').write(str(child.pid))\n"
        "time.sleep(60)\n"
    )
    with pytest.raises(UsageError):
        verify._run([sys.executable, "-c", script], tmp_path, 2)
    pid = int(pid_file.read_text())
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        stat = Path(f"/proc/{pid}/stat")
        if not stat.exists() or stat.read_text().split(")")[-1].split()[0] == "Z":
            break
        time.sleep(0.1)
    else:
        os.kill(pid, 9)
        pytest.fail("the grandchild outlived the timeout")


def test_two_verifies_do_not_build_one_tree_at_once(tmp_path: Path, monkeypatch):
    _packages(tmp_path, "aaa")
    running, most = [0], [0]

    def run(argv: list[str], *_):
        running[0] += 1
        most[0] = max(most[0], running[0])
        time.sleep(0.2)
        running[0] -= 1
        return _built(argv)

    monkeypatch.setattr(verify, "_ready", lambda: ("colcon", None))
    monkeypatch.setattr(verify, "_run", run)
    calls = [
        threading.Thread(target=verify.verify, args=(tmp_path,), kwargs={"packages": ["aaa"]})
        for _ in range(2)
    ]
    for call in calls:
        call.start()
    for call in calls:
        call.join()
    assert most[0] == 1
