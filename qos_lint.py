#!/usr/bin/env python3
"""Find ROS 2 publisher/subscriber pairs whose QoS settings cannot connect."""

import argparse
import html
import json
import math
import re
import subprocess
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path

# Higher rank means a stronger guarantee. A publisher must offer at least what
# the subscriber requests. Values not listed here (UNKNOWN, SYSTEM_DEFAULT)
# cannot be judged.
RANKS = {
    "Reliability": {"BEST_EFFORT": 0, "RELIABLE": 1},
    "Durability": {"VOLATILE": 0, "TRANSIENT_LOCAL": 1},
    "Liveliness": {"AUTOMATIC": 0, "MANUAL_BY_NODE": 1, "MANUAL_BY_TOPIC": 2},
}
DURATIONS = ("Deadline", "Liveliness lease duration")
INT64_MAX = 2**63 - 1


class LintError(Exception):
    pass


HINT_DUMP = (
    "Pass a dump made with `ros2 topic info -v` (or `qos_lint --save FILE` on a running system), "
    "or run `qos_lint --demo` to see an example without ROS."
)

# the same text as examples/sample_graph.txt (a test keeps them equal), so a pip install has something to try
DEMO_DUMP = """Topic: /scan
Type: sensor_msgs/msg/LaserScan

Publisher count: 1

Node name: lidar_driver
Node namespace: /
Topic type: sensor_msgs/msg/LaserScan
Endpoint type: PUBLISHER
GID: 01.0f.01.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: BEST_EFFORT
  History (Depth): KEEP_LAST (10)
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Subscription count: 1

Node name: costmap
Node namespace: /
Topic type: sensor_msgs/msg/LaserScan
Endpoint type: SUBSCRIPTION
GID: 01.0f.02.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (10)
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Topic: /map
Type: nav_msgs/msg/OccupancyGrid

Publisher count: 1

Node name: map_server
Node namespace: /
Topic type: nav_msgs/msg/OccupancyGrid
Endpoint type: PUBLISHER
GID: 01.0f.03.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (10)
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Subscription count: 1

Node name: planner
Node namespace: /
Topic type: nav_msgs/msg/OccupancyGrid
Endpoint type: SUBSCRIPTION
GID: 01.0f.04.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (10)
  Durability: TRANSIENT_LOCAL
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Topic: /cmd_vel
Type: geometry_msgs/msg/Twist

Publisher count: 1

Node name: teleop
Node namespace: /
Topic type: geometry_msgs/msg/Twist
Endpoint type: PUBLISHER
GID: 01.0f.05.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (10)
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: 200000000 nanoseconds
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Subscription count: 1

Node name: base_controller
Node namespace: /
Topic type: geometry_msgs/msg/Twist
Endpoint type: SUBSCRIPTION
GID: 01.0f.06.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (10)
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: 100000000 nanoseconds
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Topic: /heartbeat
Type: std_msgs/msg/Empty

Publisher count: 1

Node name: motor_driver
Node namespace: /
Topic type: std_msgs/msg/Empty
Endpoint type: PUBLISHER
GID: 01.0f.07.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (10)
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Subscription count: 1

Node name: safety_monitor
Node namespace: /
Topic type: std_msgs/msg/Empty
Endpoint type: SUBSCRIPTION
GID: 01.0f.08.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (10)
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: MANUAL_BY_TOPIC
  Liveliness lease duration: 500000000 nanoseconds

Topic: /chatter
Type: std_msgs/msg/String

Publisher count: 1

Node name: talker
Node namespace: /
Topic type: std_msgs/msg/String
Endpoint type: PUBLISHER
GID: 01.0f.09.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (10)
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

Subscription count: 1

Node name: listener
Node namespace: /
Topic type: std_msgs/msg/String
Endpoint type: SUBSCRIPTION
GID: 01.0f.0a.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00
QoS profile:
  Reliability: RELIABLE
  History (Depth): KEEP_LAST (10)
  Durability: VOLATILE
  Lifespan: Infinite
  Deadline: Infinite
  Liveliness: AUTOMATIC
  Liveliness lease duration: Infinite

"""


@dataclass
class Endpoint:
    node: str = "?"
    kind: str = ""  # PUBLISHER or SUBSCRIPTION
    qos: dict = field(default_factory=dict)


@dataclass
class Topic:
    name: str
    publishers: list = field(default_factory=list)
    subscriptions: list = field(default_factory=list)
    expected: int = 0  # endpoints announced by the "... count:" lines
    counts: int = 0  # number of those lines seen


@dataclass
class Mismatch:
    topic: str
    policy: str
    publisher: str
    subscription: str
    offered: str
    requested: str
    why: str
    fix: str


def parse_dump(text):
    """Parse `ros2 topic info -v` output, one or many topics.

    A line `Topic: /name` starts a topic. Without it, each `Type:` line starts
    an unnamed one, so the raw output for a single topic also works.
    """
    topics = []
    topic = endpoint = None
    namespace = ""
    in_qos = False

    for raw in text.splitlines():
        key, sep, value = raw.strip().partition(":")
        if not sep:
            continue
        value = value.strip()

        if key == "Topic":
            topic = Topic(value)
            topics.append(topic)
            endpoint = None
        elif key == "Type":
            if topic is None or topic.counts:
                topic = Topic("<unnamed topic>")
                topics.append(topic)
            endpoint = None
        elif topic is None:
            continue
        elif key in ("Publisher count", "Subscription count"):
            if not value.isdigit():
                raise LintError(f"bad line in dump: {raw.strip()!r}")
            topic.expected += int(value)
            topic.counts += 1
        elif key == "Node name":
            endpoint, namespace, in_qos = Endpoint(node=value), "", False
        elif endpoint is None:
            continue
        elif key == "Node namespace":
            namespace = value
            endpoint.node = f"{namespace.rstrip('/')}/{endpoint.node}"
        elif key == "Endpoint type":
            endpoint.kind = value
            if value == "PUBLISHER":
                topic.publishers.append(endpoint)
            elif value == "SUBSCRIPTION":
                topic.subscriptions.append(endpoint)
        elif key == "QoS profile":
            in_qos = True
        elif in_qos:
            endpoint.qos[key] = value

    if not topics:
        raise LintError(f"no topics found: expected `ros2 topic info -v` output. {HINT_DUMP}")
    for t in topics:
        if t.counts < 2:
            raise LintError(f"{t.name}: publisher or subscription count line is missing")
        found = len(t.publishers) + len(t.subscriptions)
        if found < t.expected:
            raise LintError(
                f"{t.name}: {t.expected} endpoints counted but {found} described. "
                "Was the dump made without -v, or cut off?"
            )
    return topics


def duration_ns(value):
    """Return nanoseconds, math.inf for unset/infinite, or None if unreadable."""
    if value is None:
        return None
    if value == "Infinite":
        return math.inf
    match = re.fullmatch(r"(\d+) nanoseconds", value)
    if not match:
        return None
    ns = int(match.group(1))
    # 0 means "not specified", which DDS treats as infinite.
    return math.inf if ns == 0 or ns >= INT64_MAX else ns


def show_duration(ns):
    return "infinite" if ns == math.inf else f"{ns / 1e6:g} ms"


def explain_rank(policy, offered, requested):
    if policy == "Reliability":
        return (
            "The subscriber demands that every message is delivered (RELIABLE), "
            "but the publisher only sends best effort and never retransmits.",
            "Set the subscriber to BEST_EFFORT (usual for sensor data, "
            "qos_profile_sensor_data), or set the publisher to RELIABLE.",
        )
    if policy == "Durability":
        return (
            "The subscriber wants old messages replayed when it joins late "
            "(TRANSIENT_LOCAL), but the publisher does not keep any (VOLATILE).",
            "Set the publisher to TRANSIENT_LOCAL, or set the subscriber to "
            "VOLATILE if it can live without the earlier messages.",
        )
    return (
        f"The subscriber requires {requested} liveliness, a stricter proof that "
        f"the publisher is alive than the {offered} it offers.",
        f"Set the publisher to {requested} (it must then assert liveliness "
        f"itself), or set the subscriber to {offered}.",
    )


def explain_duration(policy, offered, requested):
    pub, sub = show_duration(offered), show_duration(requested)
    if policy == "Deadline":
        promise = (
            "makes no timing promise"
            if offered == math.inf
            else f"only promises one every {pub}"
        )
        why = (
            f"The subscriber expects a message at least every {sub}, but the "
            f"publisher {promise}."
        )
    else:
        why = (
            f"The subscriber wants to know within {sub} that the publisher died, "
            f"but the publisher's lease is {pub}."
        )
    name = policy.lower()
    fix = f"Set the publisher's {name} to {sub} or shorter, "
    if offered == math.inf:
        fix += f"or remove the subscriber's {name}."
    else:
        fix += f"or raise the subscriber's {name} to {pub} or longer."
    return why, fix


def check_pair(topic, pub, sub):
    """Return (mismatches, names of policies that could not be checked)."""
    found, skipped = [], []

    def add(policy, offered, requested, texts):
        found.append(
            Mismatch(topic, policy, pub.node, sub.node, offered, requested, *texts)
        )

    for policy, ranks in RANKS.items():
        offered, requested = pub.qos.get(policy), sub.qos.get(policy)
        if offered not in ranks or requested not in ranks:
            skipped.append(policy)
        elif ranks[offered] < ranks[requested]:
            add(policy, offered, requested, explain_rank(policy, offered, requested))

    for policy in DURATIONS:
        offered = duration_ns(pub.qos.get(policy))
        requested = duration_ns(sub.qos.get(policy))
        if offered is None or requested is None:
            skipped.append(policy)
        elif offered > requested:
            add(
                policy,
                show_duration(offered),
                show_duration(requested),
                explain_duration(policy, offered, requested),
            )
    return found, skipped


def lint(topics):
    """Return (mismatches, warnings, number of pairs checked)."""
    mismatches, warnings, pairs = [], [], 0
    for topic in topics:
        for pub in topic.publishers:
            for sub in topic.subscriptions:
                pairs += 1
                found, skipped = check_pair(topic.name, pub, sub)
                mismatches += found
                if skipped:
                    warnings.append(
                        f"{topic.name}: {pub.node} -> {sub.node}: could not check "
                        f"{', '.join(skipped)}"
                    )
    return mismatches, warnings, pairs


def report(mismatches, warnings, pairs, topic_count):
    lines = []
    for m in mismatches:
        lines += [
            f"{m.topic}: {m.policy} mismatch",
            f"  publisher   {m.publisher} offers {m.offered}",
            f"  subscriber  {m.subscription} requests {m.requested}",
            f"  why: {m.why}",
            f"  fix: {m.fix}",
            "",
        ]
    lines += [f"warning: {w}" for w in warnings]
    if warnings:
        lines.append(
            "  why: UNKNOWN or SYSTEM_DEFAULT values cannot be compared, so those pairs may still fail to connect.\n"
            "  fix: set the policy explicitly on one side, or re-run on a live system where the middleware reports real values."
        )
    lines.append(
        f"{len(mismatches)} mismatch(es) in {pairs} publisher/subscriber pair(s) "
        f"on {topic_count} topic(s)."
    )
    return "\n".join(lines)


def ros2(*args):
    command = ["ros2", "topic", *args]
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=30)
    except FileNotFoundError:
        raise LintError(f"`ros2` not found. Source your ROS 2 setup (for example `source /opt/ros/<distro>/setup.bash`) to scan a live graph. {HINT_DUMP}")
    except subprocess.TimeoutExpired:
        raise LintError(f"`{' '.join(command)}` timed out")
    if result.returncode != 0:
        raise LintError(f"`{' '.join(command)}` failed: {result.stderr.strip()}")
    return result.stdout


def scan(names, no_daemon=False):
    """Collect a dump of the running graph.

    Topics named by the user must exist. In a full scan, a topic that vanishes
    between being listed and being read is left out with a warning.
    """
    extra = ["--no-daemon", "--spin-time", "3"] if no_daemon else []
    requested = bool(names)
    if requested:
        names = ["/" + name.lstrip("/") for name in names]
    else:
        names = ros2("list", *extra).split()
    blocks = []
    for name in names:
        try:
            blocks.append(f"Topic: {name}\n{ros2('info', '-v', name, *extra)}\n")
        except LintError as error:
            if requested or "Unknown topic" not in str(error):
                raise
            print(f"qos_lint: warning: {name} disappeared, skipped", file=sys.stderr)
    if not blocks:
        raise LintError("no topics on the running graph. Start your nodes first and give discovery a few seconds, or check ROS_DOMAIN_ID. " + HINT_DUMP)
    return "".join(blocks)


POLICY_ORDER = ("Reliability", "Durability", "Deadline", "Liveliness", "Liveliness lease duration")
WARNING_WHY = "UNKNOWN or SYSTEM_DEFAULT values cannot be compared, so this pair may still fail to connect."
WARNING_FIX = "Set the policy explicitly on one side, or re-run on a live system where the middleware reports real values."

# same design tokens and layout rules as the bag_diff report: one page, light and dark, marks plus words, never colour alone
HTML_STYLE = """
:root{color-scheme:light;--surface:#fcfcfb;--page:#f9f9f7;--ink:#0b0b0b;--ink2:#52514e;--muted:#898781;
--grid:#e1e0d9;--axis:#c3c2b7;--series:#2a78d6;--critical:#d03b3b;--warn:#8a5a00;--good-text:#006300;--band:rgba(11,11,11,.07)}
@media (prefers-color-scheme:dark){:root:where(:not([data-theme="light"])){color-scheme:dark;--surface:#1a1a19;--page:#0d0d0d;
--ink:#f0efec;--ink2:#c3c2b7;--grid:#2c2c2a;--axis:#383835;--series:#3987e5;--critical:#e66767;--warn:#e0b341;--good-text:#0ca30c;--band:rgba(255,255,255,.08)}}
:root[data-theme="dark"]{color-scheme:dark;--surface:#1a1a19;--page:#0d0d0d;--ink:#f0efec;--ink2:#c3c2b7;--grid:#2c2c2a;
--axis:#383835;--series:#3987e5;--critical:#e66767;--warn:#e0b341;--good-text:#0ca30c;--band:rgba(255,255,255,.08)}
@media (prefers-color-scheme:dark){:root:where(:not([data-theme="light"])) .icon.warn{color:#1a1a19}}
:root[data-theme="dark"] .icon.warn{color:#1a1a19}
*{box-sizing:border-box}body{margin:0;background:var(--page);color:var(--ink);font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif}
main{max-width:920px;margin:0 auto;padding:24px 16px 48px}
h1{font-size:20px;margin:0 0 4px}h2{font-size:15px;margin:0 0 2px}
.card{background:var(--surface);border:1px solid var(--grid);border-radius:10px;padding:16px;margin:16px 0}
.sub{color:var(--ink2);margin:0 0 12px;font-size:13px}
.banner{display:flex;gap:10px;align-items:center;font-size:18px;font-weight:600}
.icon{display:inline-flex;width:26px;height:26px;border-radius:50%;align-items:center;justify-content:center;font-size:15px;color:#fff;background:var(--critical)}
.icon.ok{background:#0ca30c}.icon.warn{background:var(--warn)}.icon.neutral{background:var(--muted)}
.tag{font-weight:600;color:var(--good-text);white-space:nowrap}.tag.fail{color:var(--critical)}.tag.warn{color:var(--warn)}
.scroll{overflow-x:auto}
table{border-collapse:collapse;width:100%;font-size:12px}th,td{text-align:left;padding:4px 8px;border-top:1px solid var(--grid);vertical-align:top}
th{font-weight:600;color:var(--ink2)}td.bad{background:var(--band)}
.cell b{font-weight:600}.cell.fail b{color:var(--critical)}.cell.warn b{color:var(--warn)}.cell.ok b{color:var(--good-text)}
.finding{border-top:1px solid var(--grid);padding:10px 0}.finding:first-of-type{border-top:0}
.finding code{font-size:12px;background:var(--band);padding:1px 5px;border-radius:4px}
.why,.fix{margin:2px 0 0;color:var(--ink2);font-size:13px}.fix b,.why b{color:var(--ink)}
summary{cursor:pointer;color:var(--ink2)}
"""


def endpoint_value(qos, policy):
    raw = qos.get(policy)
    if raw is None:
        return "?"
    if policy in DURATIONS:
        ns = duration_ns(raw)
        return raw if ns is None else show_duration(ns)
    return raw


def pair_results(topics):
    """One row per (publisher, subscriber, policy): status is ok, mismatch or unknown."""
    rows = []
    for topic in topics:
        for pi, pub in enumerate(topic.publishers):
            for si, sub in enumerate(topic.subscriptions):
                found, skipped = check_pair(topic.name, pub, sub)
                bad = {m.policy: m for m in found}
                for policy in POLICY_ORDER:
                    status = "mismatch" if policy in bad else "unknown" if policy in skipped else "ok"
                    rows.append({
                        "topic": topic.name, "pi": pi, "si": si, "publisher": pub.node, "subscription": sub.node, "policy": policy,
                        "offered": endpoint_value(pub.qos, policy), "requested": endpoint_value(sub.qos, policy),
                        "status": status, "mismatch": bad.get(policy),
                    })
    return rows


def html_report(topics, title="qos_lint report", strict=False):
    """The result as one self-contained HTML page: per topic a publisher/subscriber matrix and a QoS table with the
    conflicting settings marked, each finding with why and fix, and a table of every check."""
    esc = html.escape
    rows = pair_results(topics)
    mismatches = [r for r in rows if r["status"] == "mismatch"]
    warned = {(r["topic"], r["pi"], r["si"]) for r in rows if r["status"] == "unknown"}
    pairs = lint(topics)[2]
    if not pairs:
        mark, cls, word = "–", " neutral", "Nothing to check: no topic has both a publisher and a subscriber"
    elif mismatches:
        mark, cls, word = "✕", "", f"FAIL: {len(mismatches)} QoS mismatch(es) in {pairs} publisher/subscriber pair(s)"
    elif warned and strict:
        mark, cls, word = "✕", "", f"FAIL (strict): {len(warned)} pair(s) could not be fully checked"
    elif warned:
        mark, cls, word = "!", " warn", f"PASS with warnings: {len(warned)} pair(s) could not be fully checked"
    else:
        mark, cls, word = "✓", " ok", f"PASS: no mismatch in {pairs} publisher/subscriber pair(s)"
    parts = [f'<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">'
             f"<title>{esc(title)}</title><style>{HTML_STYLE}</style></head><body><main><h1>{esc(title)}</h1>"
             f'<div class="card"><div class="banner"><span class="icon{cls}" aria-hidden="true">{mark}</span><span>{esc(word)}</span></div>'
             f'<p class="sub">{len(topics)} topic(s), {pairs} pair(s), {len(rows)} check(s). A mark (✓ ✕ !) and a word go with every result; colour is only a second cue.</p></div>']

    for topic in topics:
        mine = [r for r in rows if r["topic"] == topic.name]
        bad_here = [r for r in mine if r["status"] == "mismatch"]
        warn_here = [r for r in mine if r["status"] == "unknown"]
        tag = ('<span class="tag fail">✕ mismatch</span>' if bad_here else '<span class="tag warn">! unchecked values</span>'
               if warn_here else '<span class="tag">✓ compatible</span>')
        parts.append(f'<section class="card"><h2>{esc(topic.name)} {tag}</h2>')
        if not (topic.publishers and topic.subscriptions):
            parts.append(f'<p class="sub">{len(topic.publishers)} publisher(s) and {len(topic.subscriptions)} subscriber(s): nothing to compare.</p></section>')
            continue
        parts.append('<p class="sub">Who can talk to whom. Each cell is one publisher and one subscriber.</p><div class="scroll"><table><tr><th>publisher \\ subscriber</th>'
                     + "".join(f"<th>{esc(s.node)}</th>" for s in topic.subscriptions) + "</tr>")
        for pi, pub in enumerate(topic.publishers):
            parts.append(f"<tr><th>{esc(pub.node)}</th>")
            for si, sub in enumerate(topic.subscriptions):
                cell = [r for r in mine if (r["pi"], r["si"]) == (pi, si)]
                bad = [r["policy"] for r in cell if r["status"] == "mismatch"]
                unk = [r["policy"] for r in cell if r["status"] == "unknown"]
                text = []
                if bad:
                    text.append(f'<b>✕ mismatch</b>: {esc(", ".join(bad))}')
                if unk:
                    text.append(f'<b>! could not check</b>: {esc(", ".join(unk))}')
                kind = "fail" if bad else "warn" if unk else "ok"
                parts.append(f'<td class="cell {kind}">{"<br>".join(text) if text else "<b>✓ compatible</b>"}</td>')
            parts.append("</tr>")
        parts.append("</table></div>")

        ends = [("publisher", i, p) for i, p in enumerate(topic.publishers)] + [("subscriber", i, s) for i, s in enumerate(topic.subscriptions)]
        parts.append('<p class="sub" style="margin-top:14px">The QoS each endpoint reports. A ✕ marks a setting that takes part in a mismatch, a ! a value that cannot be judged.</p>'
                     '<div class="scroll"><table><tr><th>setting</th>'
                     + "".join(f"<th>{role}<br>{esc(ep.node)}</th>" for role, _, ep in ends) + "</tr>")
        for policy in POLICY_ORDER:
            parts.append(f"<tr><th>{esc(policy)}</th>")
            for role, idx, ep in ends:
                value = esc(endpoint_value(ep.qos, policy))
                if role == "publisher":
                    mine_rows = [r for r in mine if r["pi"] == idx and r["policy"] == policy]
                else:
                    mine_rows = [r for r in mine if r["si"] == idx and r["policy"] == policy]
                if any(r["status"] == "mismatch" for r in mine_rows):
                    parts.append(f'<td class="bad cell fail"><b>✕</b> {value}</td>')
                elif any(r["status"] == "unknown" for r in mine_rows):
                    parts.append(f'<td class="cell warn"><b>!</b> {value}</td>')
                else:
                    parts.append(f"<td>{value}</td>")
            parts.append("</tr>")
        parts.append("</table></div></section>")

    if mismatches or warned:
        parts.append('<section class="card"><h2>What is wrong, why it matters, how to fix it</h2>')
        for r in mismatches:
            m = r["mismatch"]
            parts.append(f'<div class="finding"><div><code>{esc(m.policy)}</code> <b>{esc(m.topic)}</b>: publisher {esc(m.publisher)} offers '
                         f'<b>{esc(m.offered)}</b>, subscriber {esc(m.subscription)} requests <b>{esc(m.requested)}</b></div>'
                         f'<p class="why"><b>Why:</b> {esc(m.why)}</p><p class="fix"><b>Fix:</b> {esc(m.fix)}</p></div>')
        for topic_name, pi, si in sorted(warned):
            names = ", ".join(r["policy"] for r in rows if (r["topic"], r["pi"], r["si"]) == (topic_name, pi, si)
                              and r["status"] == "unknown")
            pub_node = next(r["publisher"] for r in rows if (r["topic"], r["pi"], r["si"]) == (topic_name, pi, si))
            sub_node = next(r["subscription"] for r in rows if (r["topic"], r["pi"], r["si"]) == (topic_name, pi, si))
            parts.append(f'<div class="finding"><div><code>! unchecked</code> <b>{esc(topic_name)}</b>: {esc(pub_node)} to {esc(sub_node)}, could not check {esc(names)}</div>'
                         f'<p class="why"><b>Why:</b> {esc(WARNING_WHY)}</p><p class="fix"><b>Fix:</b> {esc(WARNING_FIX)}</p></div>')
        parts.append("</section>")

    parts.append('<section class="card"><details><summary>Table of every check</summary><div class="scroll"><table>'
                 "<tr><th>Result</th><th>Topic</th><th>Publisher</th><th>Subscriber</th><th>Setting</th><th>Offered</th><th>Requested</th></tr>")
    for r in rows:
        label = {"ok": "✓ ok", "mismatch": "✕ mismatch", "unknown": "! unchecked"}[r["status"]]
        parts.append(f'<tr><td>{label}</td><td>{esc(r["topic"])}</td><td>{esc(r["publisher"])}</td><td>{esc(r["subscription"])}</td>'
                     f'<td>{esc(r["policy"])}</td><td>{esc(r["offered"])}</td><td>{esc(r["requested"])}</td></tr>')
    parts.append("</table></div></details></section></main></body></html>")
    return "".join(parts)


SERVE_PAGE = """<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>qos_lint</title><style>""" + HTML_STYLE + """
.grid{display:grid;grid-template-columns:minmax(260px,340px) 1fr;gap:16px;align-items:start}
@media (max-width:760px){.grid{grid-template-columns:1fr}}
.crumb{font-size:12px;color:var(--ink2);word-break:break-all;margin:0 0 8px}
.item{padding:5px 0;border-top:1px solid var(--grid);cursor:pointer;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
.item:first-child{border-top:0}.item.on{font-weight:600}
iframe{width:100%;height:78vh;border:1px solid var(--grid);border-radius:10px;background:var(--surface)}
.msg{color:var(--critical);font-size:13px}
</style></head><body><main><h1>qos_lint</h1><p class="sub">Click a folder to open it, then click a saved graph dump (the output of <code>ros2 topic info -v</code>) to check it. Runs only on this computer.</p>
<div class="grid"><div class="card"><div class="crumb" id="crumb"></div><div id="list"></div></div>
<div><p class="msg" id="msg"></p><iframe id="out" title="report" hidden></iframe></div></div></main>
<script>
const $=i=>document.getElementById(i);
function esc(t){return t.replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]))}
async function ls(p){const r=await fetch("/api/ls?path="+encodeURIComponent(p));const d=await r.json();if(d.error){$("msg").textContent=d.error;return}
$("crumb").textContent=d.root+(d.path?"/"+d.path:"");let h="";
if(d.path)h+='<div class="item" data-d="'+esc(d.parent)+'">⬑ up</div>';
d.entries.forEach(e=>{const rel=(d.path?d.path+"/":"")+e.name;
h+=e.dump?'<div class="item" data-f="'+esc(rel)+'" title="'+esc(rel)+'">▣ '+esc(e.name)+'</div>':'<div class="item" data-d="'+esc(rel)+'">▸ '+esc(e.name)+'</div>'});
if(!d.entries.length)h+='<p class="sub">Nothing here.</p>';$("list").innerHTML=h}
$("list").addEventListener("click",async e=>{const t=e.target;if(t.dataset.d!==undefined){ls(t.dataset.d);return}
if(t.dataset.f===undefined)return;document.querySelectorAll(".item").forEach(i=>i.classList.toggle("on",i===t));$("msg").textContent="Checking...";
const r=await fetch("/api/check",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({file:t.dataset.f})});
const d=await r.json();if(d.error){$("msg").textContent=d.error;return}$("msg").textContent="";$("out").hidden=false;$("out").srcdoc=d.html});
ls("");
</script></body></html>"""


def looks_like_dump(path):
    try:
        if not path.is_file() or path.stat().st_size > 5_000_000:
            return False
        with open(path, "rb") as handle:
            return b"Topic:" in handle.read(65536)
    except OSError:
        return False


def make_server(root, port):
    """The local page's server: browse folders under root, click a saved dump, see the report.
    It listens on 127.0.0.1 only, never leaves root, and rejects requests whose Host is not localhost."""
    import http.server
    import urllib.parse
    root = Path(root).resolve()

    def inside(rel):
        path = (root / rel).resolve()
        if path != root and root not in path.parents:
            raise LintError("that path is outside the folder qos_lint was started in")
        return path

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, code, body, kind):
            data = body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", kind + "; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def local(self):
            host = (self.headers.get("Host") or "").rsplit(":", 1)[0]
            if host not in ("127.0.0.1", "localhost"):
                self.reply(403, json.dumps({"error": "forbidden host"}), "application/json")
                return False
            return True

        def do_GET(self):
            if not self.local():
                return
            url = urllib.parse.urlparse(self.path)
            if url.path == "/":
                return self.reply(200, SERVE_PAGE, "text/html")
            if url.path != "/api/ls":
                return self.reply(404, json.dumps({"error": "not found"}), "application/json")
            try:
                folder = inside(urllib.parse.parse_qs(url.query).get("path", [""])[0])
                if not folder.is_dir():
                    raise LintError("not a folder")
                entries = []
                for item in sorted(folder.iterdir(), key=lambda p: (not p.is_dir(), p.name.lower())):
                    if item.name.startswith("."):
                        continue
                    if item.is_dir():
                        entries.append({"name": item.name, "dump": False})
                    elif looks_like_dump(item):
                        entries.append({"name": item.name, "dump": True})
                parent = str(folder.parent.relative_to(root)) if folder != root else ""
                self.reply(200, json.dumps({"root": root.name, "path": "" if folder == root else str(folder.relative_to(root)),
                                            "parent": "" if parent == "." else parent, "entries": entries}), "application/json")
            except (LintError, OSError, TypeError, ValueError) as exc:
                self.reply(200, json.dumps({"error": str(exc)}), "application/json")

        def do_POST(self):
            media = (self.headers.get("Content-Type") or "").split(";")[0].strip().lower()
            if not self.local() or self.path != "/api/check" or media != "application/json":
                return self.reply(403, json.dumps({"error": "forbidden"}), "application/json")
            try:
                size = int(self.headers.get("Content-Length") or 0)
                if not 0 <= size <= 10000:
                    raise LintError("request too large or malformed")
                body = json.loads(self.rfile.read(size) or b"{}")
                name = body.get("file") if isinstance(body, dict) else None
                if not isinstance(name, str):
                    raise LintError("the request needs a file name as a string")
                topics = parse_dump(inside(name).read_text(encoding="utf-8"))
                self.reply(200, json.dumps({"html": html_report(topics, "qos_lint: " + name)}), "application/json")
            except (LintError, OSError, KeyError, TypeError, ValueError) as exc:
                self.reply(200, json.dumps({"error": f"{exc}. {HINT_DUMP}" if isinstance(exc, LintError) else str(exc)}), "application/json")
            except Exception:
                self.reply(200, json.dumps({"error": "could not process the request"}), "application/json")

    return http.server.ThreadingHTTPServer(("127.0.0.1", port), Handler), root


def serve(root, port, open_browser=True):
    import threading
    server, root = make_server(root, port)
    url = f"http://127.0.0.1:{server.server_address[1]}/"
    print(f"qos_lint is serving {root} at {url}  (Ctrl+C to stop)")
    if open_browser:
        threading.Timer(0.5, lambda: __import__("webbrowser").open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="qos_lint",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""examples:
  qos_lint --demo                  try it without ROS, on a built-in example
  qos_lint                         scan the running ROS 2 graph
  qos_lint graph.txt               check a saved dump
  qos_lint graph.txt --html r.html also write a visual HTML report
  qos_lint --serve ~/dumps         click-pick a saved dump in a local web page
  ros2 topic info -v /scan | qos_lint -

exit codes: 0 no mismatch, 1 mismatch found (or a warning with --strict),
2 input could not be read or holds no publisher/subscriber pair""",
    )
    parser.add_argument(
        "dump", nargs="?", help="saved dump to check ('-' for stdin); default: live graph"
    )
    parser.add_argument(
        "-t", "--topic", action="append", help="live scan only this topic (repeatable)"
    )
    parser.add_argument("--save", metavar="FILE", help="also save the live scan to FILE")
    parser.add_argument(
        "--no-daemon", action="store_true", help="live scan without the ros2 daemon"
    )
    parser.add_argument("--html", metavar="FILE", help="also write a self-contained HTML report to FILE")
    parser.add_argument("--serve", nargs="?", const=".", metavar="FOLDER",
                        help="open a local web page to click-pick a saved dump under FOLDER (default: here) and see the report")
    parser.add_argument("--port", type=int, default=8765, help="port for --serve (default 8765, 0 picks a free one)")
    parser.add_argument("--demo", action="store_true", help="check a built-in example dump (no ROS needed)")
    parser.add_argument("--json", action="store_true", help="print the result as JSON")
    parser.add_argument(
        "--strict", action="store_true", help="exit 1 on warnings too (UNKNOWN or SYSTEM_DEFAULT values)"
    )
    args = parser.parse_args(argv)
    if args.serve is not None:
        if args.dump or args.topic or args.save or args.no_daemon or args.demo or args.html:
            parser.error("--serve takes a folder only, no other input")
        if not Path(args.serve).is_dir():
            print(f"qos_lint: {args.serve} is not a folder", file=sys.stderr)
            return 2
        return serve(args.serve, args.port)
    if args.dump and (args.topic or args.save or args.no_daemon):
        parser.error("--topic, --save and --no-daemon only apply to a live scan")
    if args.demo and (args.dump or args.topic or args.save or args.no_daemon):
        parser.error("--demo takes no other input")

    try:
        if args.demo:
            text = DEMO_DUMP
        elif args.dump == "-":
            text = sys.stdin.read()
        elif args.dump:
            with open(args.dump, encoding="utf-8") as handle:
                text = handle.read()
        else:
            text = scan(args.topic, args.no_daemon)
            if args.save:
                with open(args.save, "w", encoding="utf-8") as handle:
                    handle.write(text)
        topics = parse_dump(text)
    except (LintError, OSError, UnicodeDecodeError) as error:
        if isinstance(error, OSError):
            error = f"cannot read {error.filename or 'input'}: {error.strerror or error}. {HINT_DUMP}"
        elif isinstance(error, UnicodeDecodeError):
            error = f"the input is not a text dump ({error.reason}). {HINT_DUMP}"
        print(f"qos_lint: {error}", file=sys.stderr)
        return 2

    mismatches, warnings, pairs = lint(topics)
    if args.html:
        try:
            with open(args.html, "w", encoding="utf-8") as handle:
                handle.write(html_report(topics, strict=args.strict))
        except OSError as error:
            print(f"qos_lint: cannot write {args.html}: {error.strerror or error}", file=sys.stderr)
            return 2
    if args.json:
        result = {
            "mismatches": [asdict(m) for m in mismatches],
            "warnings": warnings,
            "pairs": pairs,
            "topics": len(topics),
        }
        print(json.dumps(result, indent=2))
    else:
        print(report(mismatches, warnings, pairs, len(topics)))
    if not pairs:
        print(
            "qos_lint: nothing to check: no topic has both a publisher and a "
            "subscriber. Are the nodes running and discovered?",
            file=sys.stderr,
        )
        return 2
    return 1 if mismatches or (args.strict and warnings) else 0


if __name__ == "__main__":
    sys.exit(main())
