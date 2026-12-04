"""rosio verify: the parts that need no colcon."""

from __future__ import annotations

import subprocess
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
        "rover_control: built, 1 tests failed",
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
    monkeypatch.setattr(verify, "_ready", lambda: "colcon")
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

    monkeypatch.setattr(verify, "_ready", lambda: "colcon")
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

    monkeypatch.setattr(verify, "_ready", lambda: "colcon")
    monkeypatch.setattr(verify, "_run", run)
    verify.verify(tmp_path, packages=["aaa"])
    assert [argv[1] for argv in ran if "--merge-install" in argv] == ["build", "test"]
