<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/sa1ntsinner/rosio/main/docs/media/logo-dark.svg">
    <img alt="rosio" src="https://raw.githubusercontent.com/sa1ntsinner/rosio/main/docs/media/logo-light.svg" width="260">
  </picture>
</p>

<p align="center">
  <b>What your ROS 2 system is, where its parts disagree, and which line to edit.</b><br>
  <a href="https://sa1ntsinner.github.io/rosio/">Site</a> ·
  <a href="https://github.com/sa1ntsinner/rosio/blob/main/docs/commands.md">Commands</a> ·
  <a href="https://github.com/sa1ntsinner/rosio/blob/main/docs/configuration.md">Configuration</a> ·
  <a href="https://github.com/sa1ntsinner/rosio/blob/main/docs/examples.md">Examples</a> ·
  <a href="https://github.com/sa1ntsinner/rosio/blob/main/docs/assistants.md">Coding agents</a>
</p>

![A QoS mismatch reported on the line that creates the publisher](https://raw.githubusercontent.com/sa1ntsinner/rosio/main/docs/media/vscode-qos.jpg)

A ROS 2 system is described four times: in launch files and yaml, in the C++ and Python
sources, in the running graph, and in the recordings. rosio reads all four into one atlas and
tells you where they disagree, with the file and line to change. It runs no language model and
sends nothing over the network, and two runs over the same inputs write the same bytes.

```mermaid
flowchart LR
  D["config<br/>launch, yaml, urdf, plugins"] --> A
  C["code<br/>C++ and Python sources"] --> A
  O["live<br/>a probe of the running system"] --> A
  R["bag<br/>rosbag2 recordings"] --> A
  A[("atlas.json")] --> F["drift findings<br/>file and line to edit"]
  F --> CLI[command line and CI]
  F --> ED[VS Code and Zed]
  F --> AG[coding agents over MCP]
```

## Quickstart

```bash
pip install "rosio[cpp,stamps,mcp]"      # in an environment made with --system-site-packages
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
rosio init        # writes rosio.yaml, one profile per launch file
rosio extract     # reads the workspace into rosio-out/atlas.json
rosio drift       # what is wrong, worst first
rosio drift --fix # writes the fixes that are one exact replacement
```

On `examples/rover_ws`, a small rover with five faults planted on purpose:

```
$ rosio drift
5 findings: 1 error, 4 warn

  error  rover_control/rover_control/safety_stop.py:18
         /safety_stop never receives /scan_filtered in rover  (qos.incompatible)
  warn   rover_perception/src/scan_filter.cpp:34
         /scan_filter looks up laser_frame, which no robot model has  (frame.not_in_urdf)
  warn   rover_bringup/config/rover.yaml:12
         block odometry owns nothing in rover  (param.orphan_block)
  warn   rover_bringup/config/rover.yaml:9
         stop_distnce is set for /safety_stop and never declared  (param.set_undeclared)
  warn   rover_bringup/config/rover.yaml:4
         max_range at rover_bringup/config/rover.yaml:4 is overridden  (param.shadowed)

  rosio drift --fix applies 2 exact fixes
```

The output above is cut to one line per finding. Each finding also carries why it is true, the
line to edit, a fix and a sentence a coding agent can quote. `rosio param`, `rosio path` and `rosio explain` answer one question each, and
`rosio render` writes a report and a single file graph. Profiles, roots and every other key
are in [docs/configuration.md](https://github.com/sa1ntsinner/rosio/blob/main/docs/configuration.md); installing from a checkout and the
full command list are in [docs/commands.md](https://github.com/sa1ntsinner/rosio/blob/main/docs/commands.md).

## What it finds

| | |
| --- | --- |
| **Effective parameters** | The chain behind one value, winner first, every shadowed value with its file and line, through `SetParameter`, rewritten yaml and launcher scripts. |
| **Real names** | A code literal plus a remap plus a namespace is the topic that exists. |
| **Drift** | Rules for parameters, QoS, frames, launch arguments, plugins, controllers and builds, each with a stable id that a waiver can name. |
| **Middleware and clocks** | Mixed RMW implementations, a missing Zenoh router, and header stamps that go backwards, freeze or carry a TAI offset. |
| **Blind spots** | What it could not work out is listed with the raw expression, never guessed. |

## In your editor

![Parameters view and a misspelled key](https://raw.githubusercontent.com/sa1ntsinner/rosio/main/docs/media/vscode-typo.jpg)

The VS Code extension in `editors/vscode` puts findings on the line they cite, hovers show
every layer that states a topic, parameter or frame, and code lenses name the other end of each
publisher and subscription. A finding whose fix is one exact replacement carries Apply fix, and
`Ctrl+Alt+.` applies all of them, saves and extracts again. The editor side is `rosio-lsp`, a
Rust language server any LSP editor can use; `editors/zed` wires it into Zed, and
[docs/editors.md](https://github.com/sa1ntsinner/rosio/blob/main/docs/editors.md) has the setup
for Neovim, Helix, Vim, Emacs, Sublime Text and Kate. More screenshots are in
[docs/examples.md](https://github.com/sa1ntsinner/rosio/blob/main/docs/examples.md).

## With your coding agent

```bash
rosio install claude-code     # or codex, cursor, gemini-cli, copilot, aider, ...
rosio serve                   # the MCP server, over stdio
```

`install` writes the skill, rules and MCP registration your coding agent reads. Details, the tool
list and the privacy model are in [docs/assistants.md](https://github.com/sa1ntsinner/rosio/blob/main/docs/assistants.md).

## More

- [Moving to another ROS 2 release](https://github.com/sa1ntsinner/rosio/blob/main/docs/migrate.md): `rosio migrate plan --to lyrical` lists
  what the move asks of your packages, and `verify` builds them in the target.
- [Handing a problem over](https://github.com/sa1ntsinner/rosio/blob/main/docs/bundle.md): `rosio bundle create` packs the atlas and the cited
  files so someone else sees the same findings.
- [rosio in CI](https://github.com/sa1ntsinner/rosio/blob/main/docs/ci.md): a GitHub Action and
  `rosio drift --format github` or `sarif` put each finding on the line of the pull request,
  `--format markdown` writes the job summary, and a pre-commit hook runs the same gate locally.
- [Timestamp faults](https://github.com/sa1ntsinner/rosio/blob/main/docs/stamps-failure-zoo.md): what `rosio stamps` detects in a recording.
- `AGENTS.md` is the contract, `ARCHITECTURE.md` the map, `CONTEXT.md` the vocabulary.

Developed on ROS 2 jazzy with Fast DDS and `rmw_zenoh_cpp`. CI runs humble, jazzy, kilted and
lyrical, and Python 3.10 to 3.14. The most useful report is a workspace or a recording rosio reads wrongly.

rosio is free and open source under Apache-2.0. Companies who want support or custom terms can
get in touch through [GitHub](https://github.com/sa1ntsinner).
