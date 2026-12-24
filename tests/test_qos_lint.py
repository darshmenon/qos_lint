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


def demo_topics():
    return qos_lint.parse_dump(qos_lint.DEMO_DUMP)


def test_html_report_is_self_contained_and_marks_every_result():
    page = qos_lint.html_report(demo_topics())
    assert page.startswith("<!doctype html>")
    assert "http://" not in page and "https://" not in page and "<script" not in page and "src=" not in page
    assert "prefers-color-scheme:dark" in page and 'data-theme="dark"' in page
    assert "FAIL: 5 QoS mismatch(es)" in page
    assert page.count("✕ mismatch") >= 5 and "✓ compatible" in page
    for m in qos_lint.lint(demo_topics())[0]:
        assert m.why.replace("'", "&#x27;") in page and m.fix.replace("'", "&#x27;") in page
    assert page.count("<tr>") >= 25 + 5  # every check in the table, plus the matrices


def test_html_report_marks_the_conflicting_setting_in_the_endpoint_table():
    page = qos_lint.html_report(demo_topics())
    assert '<td class="bad cell fail"><b>✕</b> BEST_EFFORT</td>' in page
    assert '<td class="bad cell fail"><b>✕</b> RELIABLE</td>' in page


def test_html_report_warning_and_strict_banners():
    topics = qos_lint.parse_dump(WARNING_ONLY.read_text())
    assert "PASS with warnings" in qos_lint.html_report(topics)
    assert "FAIL (strict)" in qos_lint.html_report(topics, strict=True)
    assert "! unchecked" in qos_lint.html_report(topics)


def test_html_report_escapes_names():
    topics = qos_lint.parse_dump(qos_lint.DEMO_DUMP.replace("lidar_driver", "<img src=x onerror=alert(1)>"))
    page = qos_lint.html_report(topics)
    assert "<img src=x" not in page and "&lt;img src=x" in page


def test_html_flag_writes_the_file_and_keeps_the_exit_code(tmp_path, capsys):
    out = tmp_path / "r.html"
    assert qos_lint.main(["--demo", "--html", str(out)]) == 1
    assert "FAIL" in out.read_text(encoding="utf-8")
    assert "Reliability mismatch" in capsys.readouterr().out
    assert qos_lint.main(["--demo", "--html", str(tmp_path / "no_dir" / "r.html")]) == 2
    assert "cannot write" in capsys.readouterr().err


def start_server(root):
    import threading
    server, _ = qos_lint.make_server(root, 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server, f"http://127.0.0.1:{server.server_address[1]}"


def request(url, body=None, host=None, content_type="application/json"):
    import urllib.error
    import urllib.request
    req = urllib.request.Request(url, data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": content_type} if body is not None else {})
    if host:
        req.add_header("Host", host)
    try:
        with urllib.request.urlopen(req) as response:
            return response.status, response.read().decode()
    except urllib.error.HTTPError as error:
        return error.code, error.read().decode()


def test_serve_lists_dumps_checks_one_and_stays_inside_the_folder(tmp_path):
    (tmp_path / "graph.txt").write_text(qos_lint.DEMO_DUMP)
    (tmp_path / "notes.txt").write_text("not a dump")
    (tmp_path / "sub").mkdir()
    server, base = start_server(tmp_path)
    try:
        assert request(base + "/")[0] == 200
        listing = json.loads(request(base + "/api/ls?path=")[1])
        assert {(e["name"], e["dump"]) for e in listing["entries"]} == {("graph.txt", True), ("sub", False)}
        status, body = request(base + "/api/check", {"file": "graph.txt"})
        assert "FAIL: 5 QoS mismatch" in json.loads(body)["html"]
        assert "outside the folder" in json.loads(request(base + "/api/ls?path=..")[1])["error"]
        assert "outside the folder" in json.loads(request(base + "/api/check", {"file": "../../etc/passwd"})[1])["error"]
        assert "no topics found" in json.loads(request(base + "/api/check", {"file": "notes.txt"})[1])["error"]
        assert request(base + "/api/check", {"file": "graph.txt"}, host="evil.example")[0] == 403
        assert request(base + "/api/check", {"file": "graph.txt"}, content_type="text/plain")[0] == 403
        assert request(base + "/", host="evil.example:80")[0] == 403
        assert server.server_address[0] == "127.0.0.1"
    finally:
        server.shutdown()
        server.server_close()


def test_serve_rejects_other_input_and_a_missing_folder(tmp_path, capsys):
    with pytest.raises(SystemExit):
        qos_lint.main(["--serve", str(tmp_path), "--demo"])
    assert qos_lint.main(["--serve", str(tmp_path / "missing")]) == 2
    assert "not a folder" in capsys.readouterr().err


def ep(node, kind, rel):
    return qos_lint.Endpoint(node=node, kind=kind, qos={"Reliability": rel, "Durability": "VOLATILE"})


def test_html_nothing_to_check_is_neutral_not_pass():
    topic = qos_lint.Topic("/x", publishers=[ep("p", "PUBLISHER", "RELIABLE")])
    page = qos_lint.html_report([topic])
    assert "Nothing to check" in page and "PASS" not in page


def test_html_keeps_endpoints_with_the_same_node_name_apart():
    topic = qos_lint.Topic("/x", publishers=[ep("n", "PUBLISHER", "BEST_EFFORT"), ep("n", "PUBLISHER", "RELIABLE")],
                           subscriptions=[ep("s", "SUBSCRIPTION", "RELIABLE")])
    assert qos_lint.lint([topic])[2] == 2
    page = qos_lint.html_report([topic])
    assert "FAIL: 1 QoS mismatch(es) in 2 publisher/subscriber pair(s)" in page
    assert page.count('<td class="cell fail"') == 1  # only the BEST_EFFORT publisher's cell
    assert page.count('<td class="cell fail"><b>✕ mismatch</b>: Reliability') == 1
    assert page.count("✕ mismatch") >= 2


def test_dark_mode_warning_icon_has_a_dark_glyph():
    assert qos_lint.HTML_STYLE.count(".icon.warn{color:#1a1a19}") == 2


@pytest.fixture
def running(tmp_path):
    import threading
    (tmp_path / "g.txt").write_text(qos_lint.DEMO_DUMP)
    server, _ = qos_lint.make_server(tmp_path, 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield server.server_address[1]
    server.shutdown()
    server.server_close()


def raw(port, request):
    import socket
    with socket.create_connection(("127.0.0.1", port), timeout=3) as sock:
        sock.sendall(request.encode())
        data = b""
        try:
            while chunk := sock.recv(65536):
                data += chunk
        except socket.timeout:
            return None
    return data.decode(errors="replace")


def post(port, body, ctype="application/json", length=None):
    length = len(body) if length is None else length
    return raw(port, f"POST /api/check HTTP/1.0\r\nHost: localhost\r\nContent-Type: {ctype}\r\nContent-Length: {length}\r\n\r\n{body}")


def test_serve_ls_with_nul_byte_replies_with_an_error(running):
    reply = raw(running, "GET /api/ls?path=a%00b HTTP/1.0\r\nHost: localhost\r\n\r\n")
    assert reply and "error" in reply


@pytest.mark.parametrize("body", ['["x"]', "{}", '{"file":null}', '{"file":3}', "null"])
def test_serve_bad_post_bodies_get_an_error_reply(running, body):
    reply = post(running, body)
    assert reply and '"error"' in reply


def test_serve_negative_content_length_does_not_hang(running):
    reply = post(running, "", length=-1)
    assert reply is not None and '"error"' in reply


def test_serve_content_type_must_be_exactly_json(running):
    assert " 403 " in post(running, '{"file":"g.txt"}', ctype="text/plain;x=json").split("\r\n")[0] + " "
    assert " 200 " in post(running, '{"file":"g.txt"}', ctype="application/json; charset=utf-8").split("\r\n")[0] + " "
