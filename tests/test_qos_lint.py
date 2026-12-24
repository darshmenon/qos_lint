import json
import math
from pathlib import Path

import pytest

import qos_lint

SAMPLE = Path(__file__).parent.parent / "examples" / "sample_graph.txt"


def endpoint(**overrides):
    qos = {
        "Reliability": "RELIABLE",
        "Durability": "VOLATILE",
        "Deadline": "Infinite",
        "Liveliness": "AUTOMATIC",
        "Liveliness lease duration": "Infinite",
    }
    qos.update({key.replace("_", " "): value for key, value in overrides.items()})
    return qos_lint.Endpoint(node="/n", qos=qos)


def policies(pub, sub):
    return [m.policy for m in qos_lint.check_pair("/t", pub, sub)[0]]


def test_sample_dump_finds_each_mismatch():
    topics = qos_lint.parse_dump(SAMPLE.read_text())
    mismatches, warnings, pairs = qos_lint.lint(topics)
    assert [(m.topic, m.policy) for m in mismatches] == [
        ("/scan", "Reliability"),
        ("/map", "Durability"),
        ("/cmd_vel", "Deadline"),
        ("/heartbeat", "Liveliness"),
        ("/heartbeat", "Liveliness lease duration"),
    ]
    assert not warnings
    assert pairs == 5
    assert mismatches[0].publisher == "/lidar_driver"
    assert mismatches[0].subscription == "/costmap"


@pytest.mark.parametrize(
    "policy, weak, strong",
    [
        ("Reliability", "BEST_EFFORT", "RELIABLE"),
        ("Durability", "VOLATILE", "TRANSIENT_LOCAL"),
        ("Liveliness", "AUTOMATIC", "MANUAL_BY_TOPIC"),
    ],
)
def test_only_a_weaker_offer_is_a_mismatch(policy, weak, strong):
    low, high = endpoint(**{policy: weak}), endpoint(**{policy: strong})
    assert policies(low, high) == [policy]
    assert policies(high, low) == []
    assert policies(high, high) == []


@pytest.mark.parametrize("policy", ["Deadline", "Liveliness_lease_duration"])
def test_durations(policy):
    fast = endpoint(**{policy: "100000000 nanoseconds"})
    slow = endpoint(**{policy: "200000000 nanoseconds"})
    unset = endpoint()
    assert policies(slow, fast) == [policy.replace("_", " ")]
    assert policies(unset, fast) == [policy.replace("_", " ")]
    assert policies(fast, slow) == []
    assert policies(fast, fast) == []
    assert policies(fast, unset) == []


@pytest.mark.parametrize(
    "value", ["Infinite", "0 nanoseconds", "9223372036854775807 nanoseconds"]
)
def test_unset_durations_are_infinite(value):
    assert qos_lint.duration_ns(value) == math.inf


def test_unknown_values_are_reported_not_guessed():
    found, skipped = qos_lint.check_pair(
        "/t", endpoint(Reliability="UNKNOWN"), endpoint()
    )
    assert found == []
    assert skipped == ["Reliability"]


def test_raw_single_topic_output_without_header():
    block = SAMPLE.read_text().split("Topic: /map")[0].replace("Topic: /scan\n", "")
    topics = qos_lint.parse_dump(block + block)
    assert [t.name for t in topics] == ["<unnamed topic>"] * 2
    assert len(qos_lint.lint(topics)[0]) == 2


def test_namespace_is_part_of_the_node_name():
    text = SAMPLE.read_text().replace("Node namespace: /", "Node namespace: /robot1")
    assert qos_lint.parse_dump(text)[0].publishers[0].node == "/robot1/lidar_driver"


@pytest.mark.parametrize(
    "text",
    [
        "",
        "hello",
        "Unknown topic '/x'",
        "Topic: /x\n",
        "Type: a/msg/B\nPublisher count: 1\nSubscription count: 0\n",  # no -v
    ],
)
def test_unusable_dumps_are_errors(text):
    with pytest.raises(qos_lint.LintError):
        qos_lint.parse_dump(text)


def test_exit_codes(tmp_path, capsys):
    assert qos_lint.main([str(SAMPLE)]) == 1
    assert "5 mismatch(es)" in capsys.readouterr().out

    clean = tmp_path / "clean.txt"
    clean.write_text("Topic: /chatter" + SAMPLE.read_text().split("Topic: /chatter")[1])
    assert qos_lint.main([str(clean)]) == 0

    assert qos_lint.main([str(tmp_path / "missing.txt")]) == 2


def test_live_scan(monkeypatch):
    sample = SAMPLE.read_text()
    chatter = sample.split("Topic: /chatter\n")[1]

    def fake_ros2(*args):
        return "/chatter\n" if args[0] == "list" else chatter

    monkeypatch.setattr(qos_lint, "ros2", fake_ros2)
    topics = qos_lint.parse_dump(qos_lint.scan(None))
    assert [t.name for t in topics] == ["/chatter"]


def fake_graph(monkeypatch, listed, existing):
    chatter = SAMPLE.read_text().split("Topic: /chatter\n")[1]

    def fake_ros2(*args):
        if args[0] == "list":
            return "".join(f"{name}\n" for name in listed)
        if args[2] in existing:
            return chatter
        raise qos_lint.LintError(f"failed: Unknown topic '{args[2]}'")

    monkeypatch.setattr(qos_lint, "ros2", fake_ros2)


def test_topic_that_vanishes_mid_scan_is_skipped(monkeypatch, capsys):
    fake_graph(monkeypatch, ["/gone", "/chatter"], ["/chatter"])
    topics = qos_lint.parse_dump(qos_lint.scan(None))
    assert [t.name for t in topics] == ["/chatter"]
    assert "/gone disappeared" in capsys.readouterr().err


def test_requested_topic_must_exist(monkeypatch):
    fake_graph(monkeypatch, [], [])
    with pytest.raises(qos_lint.LintError, match="Unknown topic"):
        qos_lint.scan(["/nope"])


def test_topic_without_leading_slash(monkeypatch):
    fake_graph(monkeypatch, [], ["/chatter"])
    assert qos_lint.scan(["chatter"]).startswith("Topic: /chatter\n")


def test_nothing_to_check_is_not_a_pass(tmp_path, capsys):
    idle = tmp_path / "idle.txt"
    idle.write_text(
        "Topic: /rosout\nType: a/msg/B\nPublisher count: 0\nSubscription count: 0\n"
    )
    assert qos_lint.main([str(idle)]) == 2
    assert "nothing to check" in capsys.readouterr().err


def test_json_output(tmp_path, capsys):
    assert qos_lint.main(["--json", str(SAMPLE)]) == 1
    result = json.loads(capsys.readouterr().out)
    assert (result["pairs"], result["topics"], result["warnings"]) == (5, 5, [])
    assert len(result["mismatches"]) == 5
    assert result["mismatches"][0]["topic"] == "/scan"
    assert result["mismatches"][0]["offered"] == "BEST_EFFORT"

    assert qos_lint.main(["--json", str(tmp_path / "missing.txt")]) == 2
    assert capsys.readouterr().out == ""


WARNING_ONLY = Path(__file__).parent.parent / "examples" / "warning_only_graph.txt"


def test_warning_only_dump_passes_unless_strict(capsys):
    assert qos_lint.main([str(WARNING_ONLY)]) == 0
    assert "warning:" in capsys.readouterr().out
    assert qos_lint.main(["--strict", str(WARNING_ONLY)]) == 1


def test_strict_does_not_change_a_clean_or_mismatching_result():
    assert qos_lint.main(["--strict", str(SAMPLE)]) == 1


def test_demo_dump_equals_the_example_file(capsys):
    assert qos_lint.DEMO_DUMP == SAMPLE.read_text()
    assert qos_lint.main(["--demo"]) == 1
    assert "Reliability mismatch" in capsys.readouterr().out


def test_demo_rejects_other_input():
    with pytest.raises(SystemExit):
        qos_lint.main(["--demo", "graph.txt"])


def test_errors_say_what_to_do_next(tmp_path, capsys, monkeypatch):
    assert qos_lint.main([str(tmp_path / "missing.txt")]) == 2
    err = capsys.readouterr().err
    assert "cannot read" in err and "--demo" in err and "Errno" not in err
    empty = tmp_path / "empty.txt"
    empty.write_text("")
    assert qos_lint.main([str(empty)]) == 2
    assert "--demo" in capsys.readouterr().err
    binary = tmp_path / "bin.dat"
    binary.write_bytes(b"\xff\xfe\x00\x81")
    assert qos_lint.main([str(binary)]) == 2
    assert "not a text dump" in capsys.readouterr().err
    monkeypatch.setenv("PATH", str(tmp_path))
    assert qos_lint.main([]) == 2
    assert "Source your ROS 2 setup" in capsys.readouterr().err


def test_warning_explains_why_and_how_to_fix(capsys):
    qos_lint.main([str(WARNING_ONLY)])
    out = capsys.readouterr().out
    assert "why:" in out and "fix:" in out
