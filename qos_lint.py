#!/usr/bin/env python3
"""Find ROS 2 publisher/subscriber pairs whose QoS settings cannot connect."""

import argparse
import json
import math
import re
import subprocess
import sys
from dataclasses import asdict, dataclass, field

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


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="qos_lint",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""examples:
  qos_lint --demo                  try it without ROS, on a built-in example
  qos_lint                         scan the running ROS 2 graph
  qos_lint graph.txt               check a saved dump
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
    parser.add_argument("--demo", action="store_true", help="check a built-in example dump (no ROS needed)")
    parser.add_argument("--json", action="store_true", help="print the result as JSON")
    parser.add_argument(
        "--strict", action="store_true", help="exit 1 on warnings too (UNKNOWN or SYSTEM_DEFAULT values)"
    )
    args = parser.parse_args(argv)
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
