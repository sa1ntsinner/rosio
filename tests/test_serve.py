"""The agent surface: what a model with a small context window gets back, and what it is
refused. Every assertion here is about one of three things: the answer is correct, the
answer is small, or the answer says honestly that it cannot be given."""

from __future__ import annotations

import asyncio
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from rosio import extra_command, ids, model, query
from rosio.errors import ContractError, UsageError
from rosio.model import Candidate, Finding, Source, Unresolved
from rosio.serve import server, tools

REAL = "profile:nx_navigation"
SIM = "profile:nx_sim"

PARAMS_FILE = ids.build_file("nx_bringup", "config/nav2_params.yaml")
OVERLAY_FILE = ids.build_file("nx_bringup", "config/nav2_overrides.yaml")
LAUNCHER_FILE = ids.build_file(ids.REPO_PKG, "dx_app/dx_launcher/profiles.py")
CONTROLLER = ids.build_node("/controller_server")
MONITOR = ids.build_node("/collision_monitor")
CMD_VEL = ids.build_topic("/cmd_vel")
PLUGIN = ids.build_param(CONTROLLER, "FollowPath.plugin")
UNNAMED = ids.build_node_synthetic("nav2_controller", "controller_server", "/", "75ed3551")

WINNER = "nx_controller/DelayAwareController"
LOSER = "nx_planner/DockingController"


def build() -> model.Atlas:
    """A small atlas carrying every shape the tools have to render: two profiles, a
    candidate chain with a shadowed line, an endpoint pair, a blind spot and a finding."""
    builder = model.AtlasBuilder(capabilities=[tools.DRIFT_CAPABILITY])
    builder.declare_layer("declared", present=True)
    builder.declare_layer("coded", present=True)
    builder.add_profile("nx_navigation")
    builder.add_profile("nx_sim")
    for file_id in (PARAMS_FILE, OVERLAY_FILE, LAUNCHER_FILE):
        builder.node(file_id)
    symbol = ids.build_sym(ids.REPO_PKG, "dx_app/dx_launcher/profiles.py", "nav2_command")
    builder.node(symbol)

    builder.fact(
        CONTROLLER,
        "declared",
        profile=REAL,
        values={"pkg": "nav2_controller", "executable": "controller_server"},
        evidence=[Source(file=PARAMS_FILE, locator="controller_server", line_hint=140)],
    )
    builder.node(CONTROLLER, name_source="literal")
    builder.node(CMD_VEL)
    builder.edge(
        "publishes",
        CONTROLLER,
        CMD_VEL,
        key=ids.edge_key(symbol=symbol),
        layer="coded",
        profile=REAL,
        values={"qos_depth": 10},
    )
    builder.fact(MONITOR, "declared", profile=REAL, values={"pkg": "nav2_collision_monitor"})
    builder.node(MONITOR, name_source="literal")
    builder.edge(
        "subscribes",
        MONITOR,
        CMD_VEL,
        key=ids.edge_key(symbol=symbol),
        layer="coded",
        profile=REAL,
    )
    builder.node(UNNAMED, name_source="runtime_randomised")
    builder.edge(
        "publishes",
        UNNAMED,
        CMD_VEL,
        key=ids.edge_key(symbol=symbol, profile=SIM),
        layer="coded",
        profile=SIM,
    )
    builder.set_param(
        PLUGIN,
        state="effective",
        candidates=[
            Candidate(
                value=WINNER,
                value_type="str",
                mechanism="yaml_overlay_merge",
                source=Source(
                    file=OVERLAY_FILE,
                    locator="controller_server.ros__parameters.FollowPath.plugin",
                    line_hint=12,
                ),
                rank=0,
                wins=True,
                profile=REAL,
                applied_by=symbol,
            ),
            Candidate(
                value=LOSER,
                value_type="str",
                mechanism="yaml_base",
                source=Source(
                    file=PARAMS_FILE,
                    locator="controller_server.ros__parameters.FollowPath.plugin",
                    line_hint=149,
                ),
                rank=1,
                wins=False,
                profile=REAL,
                shadow_kind="value_changed",
                shadowed_by=0,
            ),
        ],
    )
    builder.edge("has_param", CONTROLLER, PLUGIN)
    builder.unresolved(
        Unresolved(
            want="topic_name",
            owner=symbol,
            expr="self.get_parameter('speed_limit_topic')",
            reason="parameter with no default",
            resolvable_by=["observed"],
            evidence=[Source(file=LAUNCHER_FILE, line_hint=430)],
        )
    )
    builder.finding(
        Finding(
            rule="param.shadowed",
            severity="warn",
            subject=PLUGIN,
            title="FollowPath.plugin is set twice and one line does nothing",
            detail=f"the overlay states {WINNER} and the base file states {LOSER}",
            fix="delete the base line",
            say=(
                f"FollowPath.plugin on /controller_server is {WINNER} from "
                "nx_bringup/config/nav2_overrides.yaml:12"
            ),
            profiles=[REAL],
            where=[Source(file=PARAMS_FILE, locator="controller_server", line_hint=149)],
        )
    )
    return builder.build()


@pytest.fixture
def atlas() -> model.Atlas:
    return build()


@pytest.fixture
def atlas_file(tmp_path: Path, atlas: model.Atlas) -> Path:
    target = tmp_path / "atlas.json"
    target.write_bytes(atlas.to_bytes())
    return target


def every_answer(atlas: model.Atlas) -> list[str]:
    return [
        tools.overview(atlas),
        tools.param_chain(atlas, "/controller_server", "FollowPath.plugin"),
        tools.drift(atlas),
        tools.explain(atlas, "/controller_server"),
        tools.query(atlas, "which nodes publish cmd_vel"),
        tools.path(atlas, "/controller_server", "/cmd_vel"),
        tools.neighbours(atlas, "/cmd_vel"),
        tools.graph(atlas),
        tools.graph(atlas, focus="/cmd_vel", depth=2),
        tools.unresolved(atlas),
    ]


# ---------------------------------------------------------------------------
# loading


def test_a_missing_atlas_names_the_command_that_writes_one(tmp_path: Path):
    with pytest.raises(UsageError) as caught:
        tools.load(tmp_path / "nothing.json")

    assert "rosio extract" in str(caught.value)


def test_a_directory_is_accepted_and_unchanged_content_reuses_the_atlas(atlas_file: Path):
    source = tools.AtlasSource(atlas_file.parent)

    assert not source.loaded
    first = source.atlas()
    assert source.atlas() is first


def test_a_long_lived_source_reads_replacement_without_mutating_old_answers(atlas_file: Path):
    source = tools.AtlasSource(atlas_file)
    first = source.atlas()
    replacement = build()
    replacement.x["revision"] = "second"
    staged = atlas_file.with_suffix(".new")
    staged.write_bytes(replacement.to_bytes())
    staged.replace(atlas_file)

    second = source.atlas()
    assert second.x["revision"] == "second"
    assert "revision" not in first.x
    assert source.atlas() is second


@pytest.mark.parametrize("content", [None, b"{broken"])
def test_a_source_never_falls_back_to_cached_answers_on_invalid_input(atlas_file: Path, content):
    source = tools.AtlasSource(atlas_file)
    source.atlas()
    if content is None:
        atlas_file.unlink()
    else:
        atlas_file.write_bytes(content)
    with pytest.raises(UsageError):
        source.atlas()
    atlas_file.write_bytes(build().to_bytes())
    assert source.atlas().entities


def test_equal_file_metadata_does_not_hide_a_changed_snapshot(atlas_file: Path):
    first = build()
    first.x["revision"] = "first"
    atlas_file.write_bytes(first.to_bytes())
    source = tools.AtlasSource(atlas_file)
    before = source.atlas()
    metadata = atlas_file.stat()
    atlas_file.write_bytes(atlas_file.read_bytes().replace(b'"first"', b'"other"'))
    os.utime(atlas_file, ns=(metadata.st_atime_ns, metadata.st_mtime_ns))
    assert atlas_file.stat().st_size == metadata.st_size
    assert source.atlas().x["revision"] == "other"
    assert before.x["revision"] == "first"


def test_existing_tool_bindings_follow_validated_replacements(atlas_file: Path):
    functions = {item.__name__: item for item in server.bindings(tools.AtlasSource(atlas_file))}
    assert "param.shadowed" in functions["drift"]()
    replacement = build()
    replacement.findings.clear()
    builder = model.AtlasBuilder()
    builder.atlas = replacement
    builder.recompute()
    atlas_file.write_bytes(replacement.to_bytes())
    assert "param.shadowed" not in functions["drift"]()


def test_a_newer_schema_major_is_refused_with_a_way_out(tmp_path: Path, atlas: model.Atlas):
    payload = atlas.to_json()
    payload["schema_version"] = "9.0"
    target = tmp_path / "atlas.json"
    target.write_text(json.dumps(payload), encoding="utf-8")

    with pytest.raises(ContractError) as caught:
        tools.load(target)

    assert "9.0" in str(caught.value)
    assert "extract this workspace again" in str(caught.value)


def test_a_file_that_is_not_json_is_a_usage_error(tmp_path: Path):
    target = tmp_path / "atlas.json"
    target.write_text("not json at all", encoding="utf-8")

    with pytest.raises(UsageError):
        tools.load(target)


# ---------------------------------------------------------------------------
# what every answer has to satisfy


def test_every_answer_fits_a_small_context_window(atlas: model.Atlas):
    for answer in every_answer(atlas):
        assert 0 < len(answer.encode("utf-8")) <= tools.MAX_BYTES


def test_no_answer_puts_a_synthetic_id_in_prose(atlas: model.Atlas):
    for answer in [*every_answer(atlas), tools.explain(atlas, UNNAMED)]:
        assert ":~" not in answer
        assert "%7C" not in answer


def test_every_answer_is_the_same_twice(atlas: model.Atlas):
    assert every_answer(atlas) == every_answer(atlas)


def test_a_capped_answer_says_it_was_capped_and_how_to_narrow():
    lines = [f"line {index} " + "x" * 200 for index in range(200)]

    text = tools._fit(lines, "narrow with rule=<rule>")

    assert len(text.encode("utf-8")) <= tools.MAX_BYTES
    assert "truncated after" in text
    assert "narrow with rule=<rule>" in text


# ---------------------------------------------------------------------------
# overview


def test_overview_states_profiles_layers_counts_coverage_and_the_worst_finding(atlas):
    text = tools.overview(atlas)

    assert "nx_navigation" in text and "nx_sim" in text
    assert "declared" in text and "coded" in text
    assert "entities" in text and "param" in text
    assert "unresolved" in text
    assert "param.shadowed" in text
    assert "param_chain" in text


def test_overview_says_when_the_rules_never_ran():
    plain = model.AtlasBuilder().build()

    text = tools.overview(plain)

    assert "never ran" in text


# ---------------------------------------------------------------------------
# param_chain, the highest value question


def test_param_chain_answers_value_type_winner_and_shadow_in_one_call(atlas):
    text = tools.param_chain(atlas, "/controller_server", "FollowPath.plugin")

    assert WINNER in text
    assert "(str)" in text
    assert "nav2_overrides.yaml:12" in text
    assert LOSER in text
    assert "nav2_params.yaml:149" in text
    assert "shadowed by rank 0, value_changed" in text
    assert "yaml_overlay_merge" in text


def test_param_chain_narrows_to_one_profile(atlas):
    text = tools.param_chain(atlas, "/controller_server", "FollowPath.plugin", profile="nx_sim")

    assert "not set in nx_sim" in text
    assert WINNER not in text


def test_param_chain_refuses_a_profile_that_does_not_exist(atlas):
    with pytest.raises(UsageError) as caught:
        tools.param_chain(atlas, "/controller_server", "FollowPath.plugin", profile="mapping")

    assert "nx_navigation" in str(caught.value)


def test_param_chain_says_so_when_the_parameter_is_not_there(atlas):
    text = tools.param_chain(atlas, "/controller_server", "no_such_parameter")

    assert "/controller_server carries no parameter no_such_parameter" in text
    assert WINNER not in text


def test_param_chain_needs_a_node(atlas):
    with pytest.raises(UsageError):
        tools.param_chain(atlas, "  ")


# ---------------------------------------------------------------------------
# drift


def test_drift_gives_the_sentence_to_quote_and_the_line_to_edit(atlas):
    text = tools.drift(atlas)

    assert "param.shadowed" in text
    assert f"say: FollowPath.plugin on /controller_server is {WINNER}" in text
    assert "at: nx_bringup/config/nav2_params.yaml:149" in text
    # the line to edit is the fix's to name: the first evidence row of a shadowed value is
    # the line that loses
    assert "edit:" not in text
    assert "fix: delete the base line" in text


def test_drift_filters_by_severity_rule_and_profile(atlas):
    assert "param.shadowed" not in tools.drift(atlas, min_severity="error")
    assert "param.shadowed" in tools.drift(atlas, min_severity="warn")
    assert "param.shadowed" in tools.drift(atlas, profile="nx_navigation")
    assert "param.shadowed" not in tools.drift(atlas, profile="nx_sim")


def test_drift_refuses_a_severity_that_is_not_one(atlas):
    with pytest.raises(UsageError) as caught:
        tools.drift(atlas, min_severity="critical")

    assert "error, warn, info" in str(caught.value)


def test_drift_says_which_rules_fired_when_the_rule_asked_for_did_not(atlas):
    text = tools.drift(atlas, rule="qos.differ")

    assert "no finding of rule qos.differ" in text
    assert "param.shadowed 1" in text


def test_drift_says_when_the_rules_never_ran_instead_of_reporting_a_clean_stack():
    plain = model.AtlasBuilder().build()

    text = tools.drift(plain)

    assert "never ran" in text
    assert "extract" in text


# ---------------------------------------------------------------------------
# explain


def test_explain_states_layers_facts_provenance_and_the_next_call(atlas):
    text = tools.explain(atlas, "/controller_server")

    assert "node /controller_server" in text
    assert "layers declared" in text
    assert "nav2_params.yaml:140" in text
    assert "publishes /cmd_vel" in text
    assert "neighbours" in text


def test_explain_of_a_parameter_points_at_the_chain(atlas):
    text = tools.explain(atlas, "FollowPath.plugin")

    assert "state effective" in text
    assert "param_chain" in text


def test_explain_renders_a_finding_when_the_selector_is_one(atlas):
    handle = atlas.findings[0].id

    text = tools.explain(atlas, handle)

    assert "param.shadowed" in text
    assert "say:" in text


def test_explain_lists_the_candidates_when_a_name_is_ambiguous(atlas):
    with pytest.raises(UsageError) as caught:
        tools.explain(atlas, "controller")
    text = str(caught.value)

    assert "names 3 entities, pick one and pass its id" in text
    assert "param:/controller_server|FollowPath.plugin" in text
    assert ":~" not in text


def test_explain_says_so_when_nothing_carries_the_name(atlas):
    """`rosio explain nope_x` exits 2, and the tool answered the same with is_error false."""
    with pytest.raises(UsageError) as caught:
        tools.explain(atlas, "/nothing_like_this")
    assert "nothing in this atlas" in str(caught.value)
    with pytest.raises(UsageError):
        tools.explain(atlas, "sha256:0000000000000000")


# ---------------------------------------------------------------------------
# query


def test_query_answers_a_plain_question_with_a_scoped_subgraph(atlas):
    text = tools.query(atlas, "which nodes publish cmd_vel")

    assert "/cmd_vel" in text
    assert "publishes" in text


def test_query_says_when_it_did_not_understand(atlas):
    text = tools.query(atlas, "is it good")

    assert "not understood" in text or "nothing matched" in text


def test_query_admits_a_bare_name_match(atlas):
    text = tools.query(atlas, "controller_server")

    assert "matched the words by name only" in text


def test_query_needs_a_question(atlas):
    with pytest.raises(UsageError):
        tools.query(atlas, "")


# ---------------------------------------------------------------------------
# path


def test_path_states_every_hop_and_its_kind(atlas):
    text = tools.path(atlas, "/controller_server", "/collision_monitor")

    assert "hops" in text
    assert "publishes" in text
    assert "subscribes" in text


def test_path_says_when_there_is_none(atlas):
    text = tools.path(atlas, "/controller_server", "nx_bringup/config/nav2_params.yaml")

    assert "no path" in text


# ---------------------------------------------------------------------------
# neighbours


def test_neighbours_counts_both_directions_without_scanning(atlas):
    text = tools.neighbours(atlas, "/cmd_vel")

    assert "publishes 2" in text
    assert "subscribes 1" in text
    assert "/controller_server" in text


def test_neighbours_narrows_by_kind_and_direction(atlas):
    text = tools.neighbours(atlas, "/cmd_vel", kind="subscribes", direction="in")

    assert "/collision_monitor" in text
    assert "publishes" not in text


def test_neighbours_says_which_kinds_exist_when_the_kind_asked_for_does_not(atlas):
    text = tools.neighbours(atlas, "/cmd_vel", kind="calls")

    assert "no calls edge touches it" in text
    assert "publishes" in text


def test_neighbours_refuses_a_direction_that_is_not_one(atlas):
    with pytest.raises(UsageError):
        tools.neighbours(atlas, "/cmd_vel", direction="sideways")


# ---------------------------------------------------------------------------
# unresolved


def test_unresolved_states_the_blind_spots_with_their_site(atlas):
    text = tools.unresolved(atlas)

    assert "topic_name" in text
    assert "speed_limit_topic" in text
    assert "profiles.py:430" in text
    assert "resolvable by observed" in text


def test_unresolved_narrows_by_want_and_by_owner(atlas):
    owner = ids.build_sym(ids.REPO_PKG, "dx_app/dx_launcher/profiles.py", "nav2_command")

    assert "speed_limit_topic" in tools.unresolved(atlas, want="topic_name")
    assert "speed_limit_topic" in tools.unresolved(atlas, owner=owner)
    assert "nothing unresolved of want frame_id" in tools.unresolved(atlas, want="frame_id")


def test_unresolved_counts_against_what_was_wanted_as_the_overview_does():
    builder = model.AtlasBuilder()
    builder.count_resolved("topic_name", 44)
    atlas = builder.build()

    assert tools.unresolved(atlas).splitlines()[0] == "0 values unresolved of 44 wanted"
    assert "0 values unresolved of 44 wanted" in tools.overview(atlas)


# ---------------------------------------------------------------------------
# the tool set as an interface


def test_the_tool_set_is_fourteen_named_tools_with_a_description_each(atlas_file: Path):
    functions = server.bindings(tools.AtlasSource(atlas_file))

    names = [function.__name__ for function in functions]
    assert names == [
        "overview",
        "param_chain",
        "drift",
        "explain",
        "query",
        "path",
        "neighbours",
        "graph",
        "unresolved",
        "stamps",
        "transform",
        "migrate",
        "check",
        "verify",
    ]
    for function in functions:
        assert function.__doc__ and len(function.__doc__.split()) >= 8


def test_every_hint_names_an_argument_its_tool_takes(atlas_file: Path):
    """Two hints sent a model to `drift rule=...` after the argument became `only`, and the
    tool refuses an argument it does not take."""
    import inspect
    import re

    functions = {item.__name__: item for item in server.bindings(tools.AtlasSource(atlas_file))}
    pattern = re.compile(rf"\b({'|'.join(functions)}) (?:with )?([a-z_]+)=")
    hints = [
        (tool, argument)
        for module in (tools, server)
        for tool, argument in pattern.findall(Path(module.__file__).read_text(encoding="utf-8"))
    ]
    assert hints, "the pattern no longer finds the hints it was written for"
    wrong = [
        f"{tool} {argument}="
        for tool, argument in hints
        if argument not in inspect.signature(functions[tool]).parameters
        and argument not in server.SPELLINGS.get(tool, {})
    ]
    assert wrong == []


def test_every_tool_answers_from_the_bound_atlas(atlas_file: Path):
    functions = {item.__name__: item for item in server.bindings(tools.AtlasSource(atlas_file))}

    assert "nx_navigation" in functions["overview"]()
    assert WINNER in functions["param_chain"]("/controller_server", "FollowPath.plugin")
    assert "param.shadowed" in functions["drift"]()
    assert "node /controller_server" in functions["explain"]("/controller_server")
    assert "/cmd_vel" in functions["query"]("which topic does controller_server publish")
    assert "hops" in functions["path"]("/controller_server", "/collision_monitor")
    assert "publishes" in functions["neighbours"]("/cmd_vel")
    assert "published by /controller_server" in functions["graph"]()
    assert "topic_name" in functions["unresolved"]()


def test_each_tool_checks_that_its_snapshot_is_still_available(atlas_file: Path):
    functions = {item.__name__: item for item in server.bindings(tools.AtlasSource(atlas_file))}
    functions["overview"]()
    atlas_file.unlink()

    with pytest.raises(UsageError, match="no atlas"):
        functions["drift"]()


# ---------------------------------------------------------------------------
# transports and the refusal


def test_stdio_is_the_default_and_needs_no_key():
    assert server.Options(atlas="atlas.json").check().http is False


def test_the_key_is_read_from_the_environment_where_ps_does_not_show_it(monkeypatch):
    monkeypatch.setenv("ROSIO_API_KEY", "from-env")
    chosen = server.Options(atlas="atlas.json", http=True, host="0.0.0.0").check()
    assert chosen.api_key == "from-env"
    stated = server.Options(atlas="a.json", http=True, host="0.0.0.0", api_key="flag").check()
    assert stated.api_key == "flag"


def test_an_open_bind_without_a_key_is_refused_and_not_warned_about(monkeypatch):
    monkeypatch.delenv("ROSIO_API_KEY", raising=False)
    with pytest.raises(UsageError) as caught:
        server.Options(atlas="atlas.json", http=True, host="0.0.0.0").check()

    message = str(caught.value)
    assert "--api-key" in message and "ROSIO_API_KEY" in message
    assert "127.0.0.1" in message


def test_an_open_bind_with_a_key_is_allowed():
    options = server.Options(
        atlas="atlas.json", http=True, host="10.0.0.4", api_key="secret"
    ).check()

    assert options.host == "10.0.0.4"


def test_loopback_needs_no_key_and_a_bad_path_and_port_are_refused():
    server.Options(atlas="atlas.json", http=True, host="127.0.0.1").check()
    with pytest.raises(UsageError):
        server.Options(atlas="atlas.json", http=True, path="mcp").check()
    with pytest.raises(UsageError):
        server.Options(atlas="atlas.json", http=True, port=0).check()


def test_an_atlas_is_required():
    with pytest.raises(UsageError):
        server.Options(atlas="").check()


def test_the_command_line_maps_to_the_options(atlas_file: Path):
    from rosio.serve.__main__ import options

    chosen = options(
        [
            "--atlas",
            str(atlas_file),
            "--http",
            "--host",
            "0.0.0.0",
            "--port",
            "9000",
            "--api-key",
            "secret",
            "--path",
            "/tools",
            "--stateless",
        ]
    )

    assert chosen.http and chosen.stateless
    assert (chosen.host, chosen.port, chosen.path, chosen.api_key) == (
        "0.0.0.0",
        9000,
        "/tools",
        "secret",
    )


def test_the_command_line_refuses_an_open_bind_with_no_key(capsys):
    from rosio.serve.__main__ import main

    code = main(["--atlas", "atlas.json", "--http", "--host", "0.0.0.0"])

    assert code == 2
    assert "--api-key" in capsys.readouterr().err


# ---------------------------------------------------------------------------
# the key check in front of the http app


def drive(app, headers: list[tuple[bytes, bytes]], kind: str = "http") -> list[dict]:
    sent: list[dict] = []

    async def send(message: dict) -> None:
        sent.append(message)

    async def receive() -> dict:
        return {"type": "http.request", "body": b"", "more_body": False}

    asyncio.run(app({"type": kind, "headers": headers}, receive, send))
    return sent


async def served(scope, receive, send) -> None:
    await send({"type": "http.response.start", "status": 200, "headers": []})
    await send({"type": "http.response.body", "body": b"served"})


def test_without_a_key_the_app_is_served_unguarded():
    assert server.guarded(served, "") is served


def test_a_request_with_no_key_is_refused():
    sent = drive(server.guarded(served, "secret"), [])

    assert sent[0]["status"] == 401
    assert b"x-api-key" in sent[1]["body"]


def test_a_bearer_token_and_an_api_key_header_both_pass():
    for headers in (
        [(b"authorization", b"Bearer secret")],
        [(b"x-api-key", b"secret")],
        [(b"Authorization", b"bearer secret")],
    ):
        assert drive(server.guarded(served, "secret"), headers)[0]["status"] == 200


def test_a_wrong_key_is_refused():
    sent = drive(server.guarded(served, "secret"), [(b"x-api-key", b"guess")])

    assert sent[0]["status"] == 401


def test_a_lifespan_message_is_passed_through_untouched():
    seen: list[str] = []

    async def app(scope, receive, send) -> None:
        seen.append(scope["type"])

    drive(server.guarded(app, "secret"), [], kind="lifespan")

    assert seen == ["lifespan"]


# ---------------------------------------------------------------------------
# the optional extra


def test_the_missing_mcp_package_names_the_install_command(monkeypatch):
    monkeypatch.setitem(sys.modules, "mcp.server.mcpserver", None)
    monkeypatch.setitem(sys.modules, "mcp.server.fastmcp", None)

    with pytest.raises(UsageError) as caught:
        server._server_class()

    assert extra_command("mcp") in str(caught.value)


def test_the_server_registers_every_tool_when_mcp_is_installed(atlas_file: Path):
    pytest.importorskip("mcp")

    built = server.build(tools.AtlasSource(atlas_file))
    listed = asyncio.run(built.list_tools())

    assert {tool.name for tool in listed} == {
        "overview",
        "param_chain",
        "drift",
        "explain",
        "query",
        "path",
        "neighbours",
        "graph",
        "unresolved",
        "stamps",
        "transform",
        "migrate",
        "check",
        "verify",
    }
    # An unattended assistant refuses every tool it would have to ask about.
    hints = {tool.name: tool.model_dump(by_alias=True)["annotations"] for tool in listed}
    writes = {name for name, hint in hints.items() if not hint["readOnlyHint"]}
    assert writes == {"check", "verify"}


def test_the_http_app_carries_the_path_the_stateless_mode_and_the_key(atlas_file: Path):
    pytest.importorskip("mcp")

    built = server.build(tools.AtlasSource(atlas_file))
    options = server.Options(
        atlas=str(atlas_file),
        http=True,
        host="127.0.0.1",
        api_key="secret",
        path="/tools",
        stateless=True,
    ).check()

    app = server.http_app(built, options)

    assert app is not served
    assert callable(app)


# ---------------------------------------------------------------------------
# a file the server is willing to answer from


def test_a_layer_present_written_as_the_string_false_is_refused(tmp_path: Path, atlas: model.Atlas):
    """The wrong answer this replaces: `bool("false")` is True, so a hand edited file saying
    a layer is absent produced an overview that confidently listed it as present."""
    payload = atlas.to_json()
    payload["layers"]["coded"]["present"] = "false"
    target = tmp_path / "atlas.json"
    target.write_text(json.dumps(payload), encoding="utf-8")

    with pytest.raises(ContractError) as caught:
        tools.load(target)

    assert "layers.coded.present" in str(caught.value)
    assert "not a boolean" in str(caught.value)


def test_a_truncated_atlas_is_refused_instead_of_answered(tmp_path: Path, atlas: model.Atlas):
    payload = atlas.to_json()
    del payload["entities"][CMD_VEL]
    target = tmp_path / "atlas.json"
    target.write_text(json.dumps(payload), encoding="utf-8")

    with pytest.raises(ContractError) as caught:
        tools.load(target)

    assert "does not satisfy the atlas schema" in str(caught.value)
    assert "rosio extract" in str(caught.value)


def test_the_refusal_of_a_broken_file_is_capped(tmp_path: Path, atlas: model.Atlas):
    payload = atlas.to_json()
    payload["entities"] = {}
    target = tmp_path / "atlas.json"
    target.write_text(json.dumps(payload), encoding="utf-8")

    with pytest.raises(ContractError) as caught:
        tools.load(target)

    assert len(str(caught.value).encode("utf-8")) <= tools.MAX_BYTES


def test_a_newer_minor_is_still_answered_from(tmp_path: Path, atlas: model.Atlas):
    """Section 9a: a reader tolerates the keys and the enum members a newer minor added, so
    the stricter check this build runs is not allowed to lock that reader out."""
    payload = atlas.to_json()
    payload["schema_version"] = f"{payload['schema_version'].split('.')[0]}.9"
    payload["entities"][CONTROLLER]["invented_by_a_later_build"] = True
    target = tmp_path / "atlas.json"
    target.write_text(json.dumps(payload), encoding="utf-8")

    loaded = tools.load(target)

    assert loaded.entities[CONTROLLER].extra["invented_by_a_later_build"] is True


# ---------------------------------------------------------------------------
# a refusal is an answer, and every answer is capped


def crowded(count: int = 1000) -> model.Atlas:
    builder = model.AtlasBuilder(capabilities=[tools.DRIFT_CAPABILITY])
    builder.declare_layer("declared", present=True)
    for index in range(count):
        builder.add_profile(f"nx_profile_{index:04d}")
    return builder.build()


def test_an_unknown_profile_is_refused_inside_the_answer_cap():
    """The wrong answer this replaces: the refusal listed every profile in the atlas, which
    was seventeen kilobytes in a surface that promises four."""
    with pytest.raises(UsageError) as caught:
        tools.param_chain(crowded(), "/controller_server", "rate", profile="nx_missing")

    message = str(caught.value)
    assert len(message.encode("utf-8")) <= tools.MAX_BYTES
    assert "nx_profile_0000" in message
    assert "more profiles" in message


def test_the_overview_of_a_crowded_atlas_still_says_something():
    answer = tools.overview(crowded())

    assert len(answer.encode("utf-8")) <= tools.MAX_BYTES
    assert "profiles (1000): nx_profile_0000" in answer
    assert "990 more profiles" in answer


# ---------------------------------------------------------------------------
# graph

ROVER = "profile:rover"
ROVER_SIM = "profile:rover_sim"
FILTER = ids.build_node("/scan_filter")
STOP = ids.build_node("/safety_stop")
SIM_NODE = ids.build_node_synthetic("sim_pkg", "sim_node", "/", "75ed3551")
FILTERED = ids.build_topic("/scan_filtered")
TWIST = ids.build_topic("/cmd_vel")
DIAGNOSTICS = ids.build_topic("/diagnostics")


def rover() -> model.Atlas:
    """The editor graph's own fixture: two profiles, a QoS mismatch with a finding, a
    library endpoint and an unnamed node in the second profile."""
    builder = model.AtlasBuilder(capabilities=[tools.DRIFT_CAPABILITY])
    builder.declare_layer("coded", present=True)
    builder.add_profile("rover")
    builder.add_profile("rover_sim")
    for node_id, profile in ((FILTER, ROVER), (STOP, ROVER), (SIM_NODE, ROVER_SIM)):
        builder.fact(node_id, "coded", profile=profile, values={"seen": True})
        builder.node(node_id, name_source="literal")
    for topic_id, profiles in (
        (FILTERED, (ROVER,)),
        (TWIST, (ROVER, ROVER_SIM)),
        (DIAGNOSTICS, (ROVER,)),
    ):
        for profile in profiles:
            builder.fact(topic_id, "coded", profile=profile, values={"seen": True})
    laser = ids.build_type("sensor_msgs", "msg", "LaserScan")
    builder.node(laser)
    builder.edge("uses_type", FILTERED, laser, layer="coded", profile=ROVER)

    def link(kind, src, dst, profile=ROVER, **values):
        builder.edge(
            kind,
            src,
            dst,
            key=ids.edge_key(profile=profile),
            layer="coded",
            profile=profile,
            values=values,
        )

    link("publishes", FILTER, FILTERED, qos={"preset": "sensor_data"})
    link("subscribes", STOP, FILTERED, qos={"reliability": "reliable", "depth": 10})
    link("publishes", STOP, TWIST)
    link("publishes", STOP, DIAGNOSTICS, via_known_wrapper=True)
    link("subscribes", SIM_NODE, TWIST, profile=ROVER_SIM)
    builder.finding(
        Finding(
            rule="qos.incompatible",
            severity="error",
            subject=FILTERED,
            title="a reliable subscription to a best effort publisher",
            say="/safety_stop asks /scan_filtered for reliable and /scan_filter offers best effort",
            profiles=[ROVER],
        )
    )
    return builder.build()


def test_graph_lists_each_channel_with_its_ends_and_the_stated_qos():
    answer = tools.graph(rover(), profile="rover")

    assert (
        answer.splitlines()[0]
        == "2 nodes, 2 topics, 0 services, 0 actions, 3 endpoints in profile rover"
    )
    assert answer.splitlines()[1] == (
        "/scan_filtered (sensor_msgs/msg/LaserScan) [qos.incompatible]: "
        "published by /scan_filter [sensor_data preset]; "
        "subscribed by /safety_stop [reliable, depth 10]"
    )
    assert "/cmd_vel: published by /safety_stop; no subscriber" in answer


def test_graph_names_each_qos_of_one_node_whole():
    builder = model.AtlasBuilder()
    builder.add_profile("rover")
    builder.fact(FILTER, "coded", profile=ROVER, values={"seen": True})
    builder.node(FILTER, name_source="literal")
    builder.fact(TWIST, "coded", profile=ROVER, values={"seen": True})
    for site, qos in (
        ("a", {"reliability": "reliable", "durability": "transient_local", "depth": 1}),
        ("b", {"durability": "transient_local", "history": "keep_last", "depth": 1}),
    ):
        builder.edge(
            "publishes",
            FILTER,
            TWIST,
            key=ids.edge_key(symbol=site),
            layer="coded",
            profile=ROVER,
            values={"qos": {**qos, "history": "keep_last"}},
        )

    answer = tools.graph(builder.build(), profile="rover")

    assert "..." not in answer
    assert (
        "published by /scan_filter [reliable, transient_local, keep_last, depth 1], "
        "/scan_filter [transient_local, keep_last, depth 1]; no subscriber"
    ) in answer


def test_graph_names_a_lifecycle_node_as_the_server_of_its_lifecycle_services(tmp_path, capsys):
    talker, client = ids.build_node("/lc_talker"), ids.build_node("/lc_client")
    change, event = (
        ids.build_service("/lc_talker/change_state"),
        ids.build_topic("/lc_talker/transition_event"),
    )
    builder = model.AtlasBuilder()
    builder.add_profile("rover")
    builder.fact(talker, "declared", profile=ROVER, values={"form": "lifecycle_node"})
    builder.fact(client, "declared", profile=ROVER, values={"form": "node"})
    for entity_id in (talker, client):
        builder.node(entity_id, name_source="literal")
    for entity_id in (change, event):
        builder.fact(entity_id, "coded", profile=ROVER, values={"seen": True})
    for kind, channel in (("calls", change), ("subscribes", event)):
        builder.edge(
            kind, client, channel, key=ids.edge_key(profile=ROVER), layer="coded", profile=ROVER
        )
    atlas = builder.build()

    answer = tools.graph(atlas, profile="rover")

    assert (
        "/lc_talker/change_state: served by /lc_talker (lifecycle node); called by /lc_client"
        in (answer)
    )
    assert "/lc_talker/transition_event: published by /lc_talker (lifecycle node)" in answer
    assert "no server" not in answer and "no publisher" not in answer
    assert tools.diagram(atlas, "mermaid", profile="rover").count("-->") == 4


def test_graph_keeps_to_one_profile_and_never_names_a_synthetic_id():
    atlas = rover()
    sim = tools.graph(atlas, profile="rover_sim")
    merged = tools.graph(atlas)

    assert "/scan_filtered" not in sim
    assert "/cmd_vel: no publisher; subscribed by sim_pkg/sim_node (unnamed by launch)" in sim
    assert "subscribed by sim_pkg/sim_node (unnamed by launch)" in merged
    assert "narrow with profile=<name>" in merged
    for answer in (sim, merged, tools.graph(atlas, focus="/cmd_vel", depth=3)):
        assert ":~" not in answer
        assert "%7C" not in answer


def test_graph_hides_library_endpoints_unless_asked():
    atlas = rover()
    hidden = tools.graph(atlas, profile="rover")
    shown = tools.graph(atlas, profile="rover", wrappers=True)

    assert "/diagnostics" not in hidden
    assert "1 library endpoint left out" in hidden
    assert "/diagnostics: published by /safety_stop; no subscriber" in shown
    assert "left out" not in shown


def test_graph_follows_a_focus_for_depth_hops():
    atlas = rover()
    one = tools.graph(atlas, profile="rover", focus="/scan_filter", depth=1)
    two = tools.graph(atlas, profile="rover", focus="/scan_filter")

    assert one.splitlines()[0].startswith("around node /scan_filter within 1 hop: 1 node, 1 topic")
    assert "published by /scan_filter [sensor_data preset]; no subscriber" in one
    assert "1 endpoint beyond 1 hop" in one
    assert "subscribed by /safety_stop [reliable, depth 10]" in two
    assert "/cmd_vel" not in two


def test_graph_stops_walking_when_nothing_is_left_to_reach():
    atlas = rover()
    whole = tools.graph(atlas, profile="rover", focus="/scan_filter", depth=50)

    assert (
        tools.graph(atlas, profile="rover", focus="/scan_filter", depth=10**9).splitlines()[1:]
        == whole.splitlines()[1:]
    )


def test_graph_answers_an_unknown_or_wrong_focus_like_the_other_tools():
    atlas = rover()

    assert "nothing in this atlas is named '/nobody'" in tools.graph(atlas, focus="/nobody")
    assert "is not a node, topic, service or action" in tools.graph(
        atlas, focus="type:sensor_msgs|msg|LaserScan"
    )
    assert "has no endpoint in profile rover_sim" in tools.graph(
        atlas, profile="rover_sim", focus="/scan_filter"
    )


def test_graph_is_capped_and_the_same_twice():
    atlas = rover()

    assert tools.graph(atlas) == tools.graph(atlas)
    capped = tools.graph(atlas, profile="rover", limit=1, wrappers=True)
    assert capped.splitlines()[1].startswith("/scan_filtered")
    assert "and 2 more channels, raise limit or pass focus" in capped
    assert len(capped.encode("utf-8")) <= tools.MAX_BYTES


# ---------------------------------------------------------------------------
# rosio graph, the same selection on the command line and drawn

ROVER_DOT = """\
digraph rosio {
  // 2 nodes, 3 topics, 0 services, 0 actions, 4 endpoints in profile rover
  rankdir=LR;
  t_31404efdc152 [label="/cmd_vel", shape=box, style=rounded];
  t_824d774fc200 [label="/diagnostics", shape=box, style=rounded];
  n_05f9e9f9291a [label="/safety_stop", shape=box];
  n_e882b3be290c [label="/scan_filter", shape=box];
  t_62abc172c749 [label="/scan_filtered\\nsensor_msgs/msg/LaserScan\\n[qos.incompatible]", \
shape=box, style=rounded, color="#d00000", fontcolor="#d00000", penwidth=2];
  n_05f9e9f9291a -> t_31404efdc152;
  n_05f9e9f9291a -> t_824d774fc200;
  n_e882b3be290c -> t_62abc172c749 [label="sensor_data preset"];
  t_62abc172c749 -> n_05f9e9f9291a [label="reliable, depth 10"];
}
"""

ROVER_MERMAID = """\
flowchart LR
  %% 2 nodes, 3 topics, 0 services, 0 actions, 4 endpoints in profile rover
  t_31404efdc152(["/cmd_vel"])
  t_824d774fc200(["/diagnostics"])
  n_05f9e9f9291a["/safety_stop"]
  n_e882b3be290c["/scan_filter"]
  t_62abc172c749(["/scan_filtered<br/>sensor_msgs/msg/LaserScan<br/>[qos.incompatible]"])
  n_05f9e9f9291a --> t_31404efdc152
  n_05f9e9f9291a --> t_824d774fc200
  n_e882b3be290c -->|"sensor_data preset"| t_62abc172c749
  t_62abc172c749 -->|"reliable, depth 10"| n_05f9e9f9291a
  classDef finding stroke:#d00000,stroke-width:2px,color:#d00000
  class t_62abc172c749 finding
"""


def rover_file(tmp_path: Path) -> Path:
    target = tmp_path / "atlas.json"
    target.write_text(model.dumps(rover().to_json()), encoding="utf-8", newline="\n")
    return target


def test_graph_on_the_command_line_prints_the_tool_answer(tmp_path, capsys):
    from rosio.cli import main

    path = rover_file(tmp_path)
    atlas = model.Atlas.loads(path.read_text(encoding="utf-8"))
    for flags, options in (
        ([], {}),
        (["--profile", "rover", "--wrappers"], {"profile": "rover", "wrappers": True}),
        (["--focus", "/scan_filter", "--depth", "1"], {"focus": "/scan_filter", "depth": 1}),
        (["--limit", "1"], {"limit": 1}),
    ):
        assert main(["graph", "--atlas", str(path), *flags]) == 0
        assert capsys.readouterr().out == tools.graph(atlas, **options, cli=True) + "\n"


def test_graph_on_the_command_line_exits_with_the_usage_code_when_it_cannot_answer(
    tmp_path, capsys
):
    from rosio.cli import main

    path = str(rover_file(tmp_path))
    assert main(["graph", "--atlas", path, "--focus", "/nobody"]) == 2
    assert "nothing in this atlas is named '/nobody'" in capsys.readouterr().out
    assert main(["graph", "--atlas", path, "--focus", "/nobody", "--format", "dot"]) == 2
    assert capsys.readouterr().out == ""
    assert main(["graph", "--atlas", path, "--profile", "mars"]) == 2
    assert main(["graph", "--atlas", path, "--json"]) == 2


def test_graph_draws_dot_and_mermaid_with_data_flowing_left_to_right(tmp_path, capsys):
    from rosio.cli import main

    atlas = rover()
    assert tools.diagram(atlas, "dot", profile="rover", wrappers=True) == ROVER_DOT
    assert tools.diagram(atlas, "mermaid", profile="rover", wrappers=True) == ROVER_MERMAID
    path = str(rover_file(tmp_path))
    flags = ["--profile", "rover", "--wrappers", "--format", "mermaid"]
    assert main(["graph", "--atlas", path, *flags]) == 0
    first = capsys.readouterr().out
    assert main(["graph", "--atlas", path, *flags]) == 0
    assert capsys.readouterr().out == first == ROVER_MERMAID


def test_a_diagram_hides_library_endpoints_and_follows_a_focus():
    atlas = rover()
    hidden = tools.diagram(atlas, "dot", profile="rover")
    assert "/diagnostics" not in hidden
    assert "// 1 library endpoint left out" in hidden

    one = tools.diagram(atlas, "mermaid", profile="rover", focus="/scan_filter", depth=1)
    two = tools.diagram(atlas, "mermaid", profile="rover", focus="/scan_filter", depth=2)
    assert "/scan_filtered" in one and "/safety_stop" not in one
    assert "/safety_stop" in two and "/cmd_vel" not in two

    capped = tools.diagram(atlas, "dot", profile="rover", limit=1)
    assert "/scan_filtered" in capped and "/cmd_vel" not in capped
    assert "// 1 more channel not drawn" in capped


def test_a_diagram_never_names_a_synthetic_id_and_refuses_what_it_cannot_draw():
    atlas = rover()
    for fmt in tools.DIAGRAM_FORMATS:
        drawn = tools.diagram(atlas, fmt)
        assert "sim_pkg/sim_node (unnamed by launch)" in drawn
        assert ":~" not in drawn and "%7C" not in drawn
        with pytest.raises(UsageError, match="nothing in this atlas is named"):
            tools.diagram(atlas, fmt, focus="/nobody")
    with pytest.raises(UsageError, match="no diagram format"):
        tools.diagram(atlas, "svg")


def test_a_diagram_escapes_labels_for_each_format():
    assert tools._dot_text('a "b" \\N <c>|d\ne') == 'a \\"b\\" \\\\N <c>|d\\ne'
    assert tools._mermaid_text('a "b" #1 <c>|d&`e`\nf') == (
        "a #quot;b#quot; #35;1 #lt;c#gt;#124;d#amp;#96;e#96;<br/>f"
    )

    builder = model.AtlasBuilder()
    builder.declare_layer("coded", present=True)
    builder.add_profile("odd")
    node, topic = ids.build_node("/odd"), ids.build_topic("/odd_out")
    for entity_id in (node, topic):
        builder.fact(entity_id, "coded", profile="profile:odd", values={"seen": True})
    builder.node(node, name_source="literal")
    builder.edge(
        "publishes",
        node,
        topic,
        key=ids.edge_key(profile="profile:odd"),
        layer="coded",
        profile="profile:odd",
        values={"qos": {"preset": 'say "hi" <now>|x'}},
    )
    atlas = builder.build()
    assert '[label="say \\"hi\\" <now>|x preset"]' in tools.diagram(atlas, "dot")
    assert '-->|"say #quot;hi#quot; #lt;now#gt;#124;x preset"|' in tools.diagram(atlas, "mermaid")


def test_graphviz_reads_the_dot_it_is_given():
    dot = shutil.which("dot")
    if dot is None:
        pytest.skip("graphviz is not installed, so there is no dot to parse the output")
    atlas = rover()
    for options in ({}, {"profile": "rover", "wrappers": True}, {"focus": "/cmd_vel"}):
        done = subprocess.run(
            [dot, "-Tsvg"],
            input=tools.diagram(atlas, "dot", **options),
            capture_output=True,
            text=True,
            check=False,
        )
        assert done.returncode == 0, done.stderr
        assert "<svg" in done.stdout


# ---------------------------------------------------------------------------
# the tool arguments: the command line's names, described, refused in one sentence


def test_the_tools_take_the_argument_names_the_command_line_uses(atlas_file: Path):
    import inspect

    functions = {item.__name__: item for item in server.bindings(tools.AtlasSource(atlas_file))}
    takes = {name: list(inspect.signature(item).parameters) for name, item in functions.items()}

    assert takes["explain"] == ["selector", "limit"]
    assert takes["neighbours"] == ["selector", "kind", "direction"]
    assert takes["path"] == ["source", "target"]
    assert takes["query"] == ["question", "limit"]
    assert takes["drift"] == ["min_severity", "only", "profile", "limit"]
    for names in takes.values():
        assert set(names) <= set(server.ARGUMENTS)


def _listed(atlas_file: Path) -> dict:
    built = server.build(tools.AtlasSource(atlas_file))
    return {tool.name: tool for tool in asyncio.run(built.list_tools())}


def _schema(tool) -> dict:
    return getattr(tool, "input_schema", None) or tool.inputSchema


def test_every_tool_argument_carries_a_description_in_its_schema(atlas_file: Path):
    pytest.importorskip("mcp")

    for name, tool in _listed(atlas_file).items():
        for argument, schema in _schema(tool).get("properties", {}).items():
            assert schema.get("description"), f"{name} {argument}"
    path_schema = _schema(_listed(atlas_file)["path"])
    assert sorted(path_schema["properties"]) == ["source", "target"]
    assert sorted(path_schema["required"]) == ["source", "target"]


def _refusal(built, name: str, arguments: dict) -> str:
    try:
        result = asyncio.run(built.call_tool(name, arguments))
    except Exception as exc:  # the package raises its own error class
        return str(exc)
    content = getattr(result, "content", result)
    return "".join(getattr(item, "text", "") for item in content)


def test_arguments_the_schema_refuses_come_back_as_one_plain_sentence(atlas_file: Path):
    pytest.importorskip("mcp")
    built = server.build(tools.AtlasSource(atlas_file))

    text = _refusal(built, "explain", {"entity": "/controller_server"})

    assert text == (
        "explain was not run: selector is missing, and it takes no entity. "
        "explain takes selector, limit"
    )
    typed = _refusal(built, "drift", {"limit": "many"})
    assert typed.startswith("drift was not run: limit ")
    assert "pydantic" not in typed and "\n" not in typed


def test_an_argument_a_tool_does_not_take_is_refused_even_when_nothing_else_is_wrong(
    atlas_file: Path,
):
    """A filter dropped by the schema returned every finding as though it had applied."""
    pytest.importorskip("mcp")
    built = server.build(tools.AtlasSource(atlas_file))

    text = _refusal(built, "drift", {"rule": "param.shadowed"})

    assert text == (
        "drift was not run: it takes no rule. drift takes min_severity, only, profile, limit"
    )
    assert "was not run" not in _refusal(built, "drift", {"only": "param.shadowed"})


def test_migrate_takes_the_command_line_word_for_the_current_release(atlas_file: Path):
    pytest.importorskip("mcp")
    built = server.build(tools.AtlasSource(atlas_file))

    text = _refusal(built, "migrate", {"to": "jazzy", "from": "humble", "into": "x"})

    assert text.endswith("migrate takes to, start (or from), package, workspace")
    assert "takes no into" in text


def test_an_argument_given_under_both_its_spellings_is_refused(atlas_file: Path):
    """`from` and `start` both reached `start`, and the later key in the JSON won."""
    pytest.importorskip("mcp")
    built = server.build(tools.AtlasSource(atlas_file))

    text = _refusal(built, "migrate", {"to": "kilted", "from": "humble", "start": "jazzy"})

    assert text.startswith("migrate was not run: start was given twice, as start and as from")


def test_migrate_over_a_directory_it_cannot_read_names_the_directory(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    from rosio import migrate as release

    def refused(*args, **kwargs):
        raise PermissionError(13, "Permission denied", str(tmp_path / "secret"))

    monkeypatch.setattr(release, "plan_workspace", refused)
    with pytest.raises(UsageError) as caught:
        tools.migrate(str(tmp_path), "kilted", start="jazzy")
    assert str(tmp_path / "secret") in str(caught.value)
    assert "Permission denied" in str(caught.value)


def test_migrate_lists_each_rewrite_apply_would_make(tmp_path: Path, monkeypatch):
    from rosio import migrate as release
    from rosio.migrate.scan import Change

    def change(line, found, replacement):
        return Change(
            rule="tf2_ros_hpp",
            package="rover_perception",
            file="src/rover_perception/src/scan_filter.cpp",
            line=line,
            column=10,
            found=found,
            title="header renamed",
            effect="deprecated",
            release="lyrical",
            say=f"include <{replacement}>",
            source="https://index.ros.org/p/tf2_ros/",
            replacement=replacement,
        )

    planned = [
        change(9, "tf2_ros/buffer.h", "tf2_ros/buffer.hpp"),
        change(10, "tf2_ros/transform_listener.h", "tf2_ros/transform_listener.hpp"),
    ]
    monkeypatch.setattr(release, "plan_workspace", lambda *args: (planned, tmp_path))

    text = tools.migrate(str(tmp_path), "lyrical", start="humble")

    assert (
        "src/rover_perception/src/scan_filter.cpp:9 apply rewrites tf2_ros/buffer.h to "
        "tf2_ros/buffer.hpp"
    ) in text
    assert "scan_filter.cpp:10 apply rewrites tf2_ros/transform_listener.h" in text


def test_migrate_over_http_reads_only_the_served_workspace(tmp_path: Path, monkeypatch):
    from rosio import migrate as release

    workspace = tmp_path / "ws"
    (workspace / "src").mkdir(parents=True)
    (tmp_path / "elsewhere").mkdir()
    read = []
    monkeypatch.setattr(
        release, "plan_workspace", lambda directory, *args: (read.append(directory), ([], ""))[1]
    )
    source = tools.AtlasSource(workspace / "rosio-out" / "atlas.json", confined=True)
    (migrate,) = [item for item in server.bindings(source) if item.__name__ == "migrate"]

    for outside in (str(tmp_path / "elsewhere"), "..", "/"):
        with pytest.raises(UsageError, match="over http migrate reads only the workspace"):
            migrate("jazzy", start="humble", workspace=outside)
    assert read == []

    migrate("jazzy", start="humble")
    migrate("jazzy", start="humble", workspace="src")
    assert [Path(item) for item in read] == [workspace.resolve(), (workspace / "src").resolve()]


def test_the_served_workspace_is_never_wider_than_the_atlas_says(tmp_path: Path, monkeypatch):
    """An atlas copied to ~/atlas.json confined migrate to /home, every user's workspaces."""
    from rosio import migrate as release

    home = tmp_path / "home" / "u"
    (home / "secret_ws" / "src").mkdir(parents=True)
    (home / "ws" / "rosio-out").mkdir(parents=True)
    assert tools.AtlasSource(home / "atlas.json").workspace() == home.resolve()
    assert (
        tools.AtlasSource(home / "ws" / "rosio-out" / "atlas.json").workspace()
        == (home / "ws").resolve()
    )
    stated = tools.AtlasSource(home / "atlas.json", workspace=home / "ws")
    assert stated.workspace() == (home / "ws").resolve()

    monkeypatch.setattr(release, "plan_workspace", lambda directory, *args: ([], ""))
    source = tools.AtlasSource(home / "ws" / "atlas.json", confined=True)
    (migrate,) = [item for item in server.bindings(source) if item.__name__ == "migrate"]
    with pytest.raises(UsageError, match=r"--workspace"):
        migrate("jazzy", start="humble", workspace="../secret_ws")


def test_migrate_over_stdio_reads_the_directory_it_is_given(tmp_path: Path, monkeypatch):
    from rosio import migrate as release

    read = []
    monkeypatch.setattr(
        release, "plan_workspace", lambda directory, *args: (read.append(directory), ([], ""))[1]
    )
    source = tools.AtlasSource(tmp_path / "ws" / "rosio-out" / "atlas.json")
    (migrate,) = [item for item in server.bindings(source) if item.__name__ == "migrate"]

    migrate("jazzy", start="humble", workspace=str(tmp_path))
    assert read == [str(tmp_path)]


def test_the_http_transport_confines_migrate(monkeypatch):
    from types import SimpleNamespace

    built = []
    monkeypatch.setattr(
        server, "build", lambda source: built.append(source) or SimpleNamespace(run_stdio_async=0)
    )
    monkeypatch.setattr(server, "_run_async", lambda entry: None)

    server.run(server.Options(atlas="a.json"))
    assert built[-1].confined is False

    fake = SimpleNamespace(
        Config=lambda *args, **named: None,
        Server=lambda config: SimpleNamespace(run=lambda: None),
    )
    monkeypatch.setitem(sys.modules, "uvicorn", fake)
    monkeypatch.setattr(server, "http_app", lambda built_server, options: None)
    server.run(server.Options(atlas="a.json", http=True))
    assert built[-1].confined is True
    server.run(server.Options(atlas="a.json", http=True, workspace="served"))
    assert built[-1].workspace() == Path("served").resolve()


def test_the_current_release_comes_from_the_one_under_opt_ros_when_the_environment_has_none(
    tmp_path: Path, monkeypatch
):
    monkeypatch.delenv("ROS_DISTRO", raising=False)
    monkeypatch.setattr(tools, "ROS_PREFIX", tmp_path)
    assert tools.current_release("")[0] == ""
    assert "holds no release" in tools.current_release("")[1]
    (tmp_path / "jazzy").mkdir()
    (tmp_path / "jazzy" / "setup.bash").write_text("", encoding="utf-8")
    release, how = tools.current_release("")
    assert release == "jazzy"
    assert "ROS_DISTRO is not set" in how
    assert tools.current_release("humble") == ("humble", "")
    (tmp_path / "rolling").mkdir()
    (tmp_path / "rolling" / "setup.bash").write_text("", encoding="utf-8")
    assert tools.current_release("")[0] == ""
    assert "holds jazzy, rolling" in tools.current_release("")[1]


def test_a_refusal_a_tool_raises_reaches_the_caller_as_its_own_sentence(atlas_file: Path):
    pytest.importorskip("mcp")
    built = server.build(tools.AtlasSource(atlas_file))

    text = _refusal(built, "drift", {"min_severity": "critical"})

    assert text.startswith("no severity named 'critical'")


def test_the_server_starts_without_an_atlas_and_each_tool_says_how_to_build_one(
    tmp_path: Path, atlas: model.Atlas
):
    pytest.importorskip("mcp")
    target = tmp_path / "rosio-out" / "atlas.json"
    built = server.build(tools.AtlasSource(target))

    text = _refusal(built, "overview", {})

    assert f"no atlas at {target.absolute()}" in text
    assert f"rosio extract <workspace> --out {target.parent.absolute()}" in text
    target.parent.mkdir()
    target.write_bytes(atlas.to_bytes())
    assert "nx_navigation" in _refusal(built, "overview", {})


def test_a_broken_atlas_still_fails_before_the_server_starts(tmp_path: Path):
    target = tmp_path / "atlas.json"
    target.write_text("not json", encoding="utf-8")

    with pytest.raises(UsageError):
        server.build(tools.AtlasSource(target))


# ---------------------------------------------------------------------------
# graph: hints in the caller's spelling, and an empty graph says why


def test_graph_spells_its_hints_for_the_caller():
    atlas = rover()
    for answer, cli in ((tools.graph(atlas), False), (tools.graph(atlas, cli=True), True)):
        assert ("--wrappers" in answer) is cli
        assert ("wrappers=true" in answer) is not cli
        assert ("--profile NAME" in answer) is cli
        assert ("profile=<name>" in answer) is not cli


def _no_endpoints(*, raised: bool = False) -> model.Atlas:
    builder = model.AtlasBuilder(capabilities=[tools.DRIFT_CAPABILITY])
    builder.add_profile("robot")
    builder.add_profile("bringup")
    builder.fact(CONTROLLER, "declared", profile="profile:bringup", values={"pkg": "nav2"})
    builder.node(CONTROLLER, name_source="literal")
    if raised:
        launch = ids.build_launchfile("tb_bringup", "launch/robot.launch.py")
        builder.node(launch)
        builder.finding(
            Finding(
                rule="launch.raised",
                severity="error",
                subject=launch,
                title="robot.launch.py raised",
                say="robot.launch.py raised while building its description",
                profiles=["profile:robot"],
            )
        )
    return builder.build()


def test_a_graph_with_no_endpoint_says_why_in_one_line():
    whole = tools.graph(_no_endpoints()).splitlines()
    assert whole[1] == (
        "no node publishes, subscribes, serves or calls anything here: endpoints come from "
        "the C++ and Python sources and from a probe, and this atlas read no source"
    )
    robot = tools.graph(_no_endpoints(raised=True), profile="robot", cli=True)
    assert robot.splitlines()[1] == (
        "no node in profile robot: a launch file raised there, "
        "rosio drift --only launch.raised names it"
    )
    assert "drift with only=launch.raised" in tools.graph(
        _no_endpoints(raised=True), profile="robot"
    )


def test_migrate_over_http_says_nothing_about_a_file_a_link_takes_outside(
    tmp_path: Path, monkeypatch
):
    from types import SimpleNamespace

    from rosio import migrate as release

    workspace = tmp_path / "ws"
    (workspace / "src" / "pkg").mkdir(parents=True)
    secret = tmp_path / "secret.cpp"
    secret.write_text("#include <tf2_ros/buffer.h>\n")
    (workspace / "src" / "pkg" / "inside.cpp").write_text("#include <tf2_ros/buffer.h>\n")
    (workspace / "src" / "pkg" / "linked.cpp").symlink_to(secret)

    def change(name: str) -> SimpleNamespace:
        return SimpleNamespace(
            package="pkg",
            file=f"src/pkg/{name}",
            line=1,
            automatic=True,
            found="tf2_ros/buffer.h",
            replacement="tf2_ros/buffer.hpp",
        )

    monkeypatch.setattr(
        release,
        "plan_workspace",
        lambda directory, *args: ([change("inside.cpp"), change("linked.cpp")], directory),
    )
    source = tools.AtlasSource(workspace / "rosio-out" / "atlas.json", confined=True)
    (migrate,) = [item for item in server.bindings(source) if item.__name__ == "migrate"]
    answer = migrate("jazzy", start="humble")
    assert "inside.cpp" in answer
    assert "linked.cpp" not in answer


def test_a_long_endpoint_name_is_clipped_before_its_qos_bracket():
    """image_pipeline: `... (unnamed by launch) [keep_last...; no subscriber`."""
    name = "stereo_image_proc/stereo_image_proc::DisparityNode (unnamed by launch) " * 2
    shown = tools._named([f"{name.strip()} [keep_last, depth 1]", "/short [reliable]"])
    assert shown.endswith("[keep_last, depth 1], /short [reliable]")
    assert "...[" not in shown and "... [keep_last, depth 1]" in shown


def test_the_http_server_keeps_session_chatter_out_of_its_log(atlas_file, monkeypatch):
    """Every session create and terminate came out as a wrapped INFO block on stderr."""
    import logging
    import types

    pytest.importorskip("mcp")
    ran = []
    fake = types.SimpleNamespace(
        Config=lambda *args, **kwargs: kwargs,
        Server=lambda config: types.SimpleNamespace(run=lambda: ran.append(config)),
    )
    monkeypatch.setitem(sys.modules, "uvicorn", fake)
    logging.getLogger("mcp").setLevel(logging.NOTSET)
    server.run(server.Options(atlas=str(atlas_file), http=True))
    assert ran and ran[0]["log_level"] == "warning"
    assert logging.getLogger("mcp").level == logging.WARNING


def test_the_stdio_server_keeps_refused_calls_out_of_its_log(atlas_file, monkeypatch):
    """A refused call came out as a wrapped INFO block in the assistant's log."""
    import logging

    pytest.importorskip("mcp")
    monkeypatch.setattr(server, "_run_async", lambda entry: None)
    logging.getLogger("mcp").setLevel(logging.NOTSET)
    server.run(server.Options(atlas=str(atlas_file)))
    assert logging.getLogger("mcp").level == logging.WARNING


def test_a_graph_leaves_out_a_channel_nothing_touches():
    """An atlas with no node listed /tf and /tf_static, each with no publisher and no
    subscriber, which is no part of who talks to what."""
    atlas = _no_endpoints()
    for name in ("/tf", "/tf_static"):
        atlas.entities[ids.build_topic(name)] = model.Node(id=ids.build_topic(name), kind="topic")
    lines = tools.graph(atlas).splitlines()
    assert not any(line.startswith("/tf") for line in lines)
    assert "0 topic" in lines[0] or "0 topics" in lines[0]


def test_severity_counts_read_worst_first_everywhere():
    """2 error, 1 warn, 1 info, as extract prints it, and not in the alphabet's order."""
    builder = model.AtlasBuilder(capabilities=[tools.DRIFT_CAPABILITY])
    builder.add_profile("nx_navigation")
    builder.node(PARAMS_FILE)
    for index, severity in enumerate(("info", "warn", "error", "error")):
        builder.finding(
            Finding(
                rule="param.shadowed",
                severity=severity,
                subject=PARAMS_FILE,
                title=f"finding {index}",
                say=f"finding {index}",
                discriminator=ids.digest("order", str(index)),
                profiles=[REAL],
            )
        )
    atlas = builder.build()
    worst_first = "2 error, 1 warn, 1 info"
    assert worst_first in query.drift(atlas).lines[0]
    assert worst_first in tools.drift(atlas)
    assert worst_first in tools.overview(atlas)


def test_an_atlas_that_is_a_json_list_is_refused_and_not_a_crash(tmp_path: Path):
    target = tmp_path / "atlas.json"
    target.write_text("[]", encoding="utf-8")
    with pytest.raises(ContractError, match="not an object"):
        tools.load(target)


def test_verify_answers_within_the_cap_when_a_build_fails_everywhere(tmp_path, monkeypatch):
    """One broken header fails every file that includes it, and the whole JSON of that run
    filled a small model's window."""
    from rosio import verify

    errors = [f"src/rover/src/f{i}.cpp:{i}: 'Rover' does not name a type" for i in range(300)]
    row = {"name": "rover", "build": "build failed", "errors": errors}
    monkeypatch.setattr(verify, "verify", lambda *_, **__: {"ok": False, "packages": [row]})
    answer = tools.verify(tools.AtlasSource(tmp_path / "atlas.json", workspace=tmp_path))
    assert len(answer.encode("utf-8")) <= tools.MAX_BYTES
    assert answer.startswith("rover: build failed")
