# qos_lint

Finds ROS 2 publisher/subscriber pairs that will never exchange messages because
their QoS settings are incompatible, explains why in plain words and suggests a
fix.

It checks reliability, durability, deadline, liveliness and liveliness lease
duration. It needs Python 3.8 or newer and nothing else. A sourced ROS 2 setup
is only needed to scan a running graph.

## A real case

Two ordinary `ros2` commands on one machine: a best-effort publisher and a reliable subscriber on the same topic.

```bash
ros2 topic pub /scan std_msgs/msg/String "{data: hi}" --qos-reliability best_effort &
ros2 topic echo /scan std_msgs/msg/String --qos-reliability reliable
```

The subscriber receives nothing. The only hint is one line in its own log, which names neither node, the reason nor a fix:

```
[WARN] [_ros2cli_3443007]: New publisher discovered on topic '/scan', offering incompatible QoS. No messages will be received from it. Last incompatible policy: RELIABILITY
```

`ros2 topic info -v /scan` lists both settings (BEST_EFFORT and RELIABLE) but does not say they cannot connect. With a second terminal on the same graph:

```bash
qos_lint -t /scan
```

```
/scan: Reliability mismatch
  publisher   /_ros2cli_3443006 offers BEST_EFFORT
  subscriber  /_ros2cli_3443007 requests RELIABLE
  why: The subscriber demands that every message is delivered (RELIABLE), but the publisher only sends best effort and never retransmits.
  fix: Set the subscriber to BEST_EFFORT (usual for sensor data, qos_profile_sensor_data), or set the publisher to RELIABLE.

1 mismatch(es) in 1 publisher/subscriber pair(s) on 1 topic(s).
```

Exit code 1. (The node names are the throwaway ones `ros2 topic` creates; in your system they are your own nodes.)

## Install and first run

```bash
pip install git+https://github.com/darshmenon/qos_lint.git
qos_lint --demo
```

`--demo` checks a built-in example, so it needs no robot, no ROS and no files. It prints (exit code 1, because mismatches were found):

```
/scan: Reliability mismatch
  publisher   /lidar_driver offers BEST_EFFORT
  subscriber  /costmap requests RELIABLE
  why: The subscriber demands that every message is delivered (RELIABLE), but the publisher only sends best effort and never retransmits.
  fix: Set the subscriber to BEST_EFFORT (usual for sensor data, qos_profile_sensor_data), or set the publisher to RELIABLE.

/map: Durability mismatch
  publisher   /map_server offers VOLATILE
  subscriber  /planner requests TRANSIENT_LOCAL
  why: The subscriber wants old messages replayed when it joins late (TRANSIENT_LOCAL), but the publisher does not keep any (VOLATILE).
  fix: Set the publisher to TRANSIENT_LOCAL, or set the subscriber to VOLATILE if it can live without the earlier messages.

/cmd_vel: Deadline mismatch
  publisher   /teleop offers 200 ms
  subscriber  /base_controller requests 100 ms
  why: The subscriber expects a message at least every 100 ms, but the publisher only promises one every 200 ms.
  fix: Set the publisher's deadline to 100 ms or shorter, or raise the subscriber's deadline to 200 ms or longer.

/heartbeat: Liveliness mismatch
  publisher   /motor_driver offers AUTOMATIC
  subscriber  /safety_monitor requests MANUAL_BY_TOPIC
  why: The subscriber requires MANUAL_BY_TOPIC liveliness, a stricter proof that the publisher is alive than the AUTOMATIC it offers.
  fix: Set the publisher to MANUAL_BY_TOPIC (it must then assert liveliness itself), or set the subscriber to AUTOMATIC.

/heartbeat: Liveliness lease duration mismatch
  publisher   /motor_driver offers infinite
  subscriber  /safety_monitor requests 500 ms
  why: The subscriber wants to know within 500 ms that the publisher died, but the publisher's lease is infinite.
  fix: Set the publisher's liveliness lease duration to 500 ms or shorter, or remove the subscriber's liveliness lease duration.

5 mismatch(es) in 5 publisher/subscriber pair(s) on 5 topic(s).
```

You can also run `qos_lint.py` straight from a checkout, with no install.

## Use on your own system

```bash
qos_lint                         # scan every topic on the running graph
qos_lint -t /scan -t /map        # only these topics
qos_lint --save graph.txt        # scan and keep the dump
qos_lint graph.txt               # check a saved dump
qos_lint --json graph.txt        # machine-readable result
qos_lint --strict graph.txt      # warnings also fail the run
qos_lint graph.txt --html r.html # also write a visual HTML report
qos_lint --serve ~/dumps         # click-pick a saved dump in a local web page
ros2 topic info -v /scan | qos_lint -
```

`--html FILE` writes one self-contained page (no network, light and dark) with, per topic, a publisher/subscriber matrix and a table of each endpoint's QoS with the conflicting settings marked, then every finding with why and fix, and a table of every check. Every result carries a mark and a word (✓ ✕ !), never colour alone. `--serve [FOLDER]` opens the same report in a browser page where you click a saved dump; it listens on 127.0.0.1 only and cannot read outside the folder it was started in.

A live scan needs a sourced ROS 2 setup and running nodes. Without ROS, check a dump someone else saved with `--save`.

## Why this and not ros2 doctor or rqt

`ros2 doctor` checks the installation, the network and whether each topic has both publishers and subscribers, but it does not compare the QoS of each publisher/subscriber pair. At run time ROS 2 only logs a short "incompatible QoS" warning inside the node that is affected. rqt shows the graph and the data, not why two endpoints will never connect. `qos_lint` takes the QoS each endpoint reports, checks every pair against the documented compatibility rules and tells you which policy blocks it, why, and what to change. It also works on a saved dump, so you can check a system you cannot reach, or gate a CI job.

## Exit codes, JSON and CI

The exit code is 0 when no mismatch is found, 1 when there is at least one and
2 when the input cannot be read or holds no publisher/subscriber pair to check,
so it can gate a CI job without passing on an empty graph.

With `--strict` a warning (a value that could not be judged) also gives exit code 1, so a clean result then means every checked policy was readable.

### In CI

Save a dump from a launched system once, then gate on it:

```yaml
- run: pip install git+https://github.com/darshmenon/qos_lint.git
- run: qos_lint --strict graph.txt
```

With `--json` the result is one object with `mismatches`, `warnings`, `pairs`
and `topics`. Each mismatch has `topic`, `policy`, `publisher`, `subscription`,
`offered`, `requested`, `why` and `fix`. The exit codes are the same. When the
input cannot be read, the error goes to stderr and no JSON is printed.

## Dump format

A dump is the output of `ros2 topic info -v`, with a `Topic: /name` line before
each topic. `--save` writes this for you. The raw output for one topic also
works; it is reported as `<unnamed topic>`.

## Limits

- Values shown as `UNKNOWN` or `SYSTEM_DEFAULT` cannot be judged. They are
  listed as warnings, so a clean result with warnings is not a full pass.
- Only QoS is checked, not message types or network and domain ID problems.
- A live scan sees only the nodes that are running and discovered at that moment.

## Tests

```bash
python3 -m pytest
```

No ROS installation or running graph is needed.

## Credits

- The ROS 2 documentation,
  [Quality of Service settings](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html),
  whose compatibility tables are the rules applied here.
- The `ros2 topic info -v` command from
  [ros2cli](https://github.com/ros2/ros2cli), whose output this tool reads.
