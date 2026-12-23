# qos_lint

Finds ROS 2 publisher/subscriber pairs that will never exchange messages because
their QoS settings are incompatible, explains why in plain words and suggests a
fix.

It checks reliability, durability, deadline, liveliness and liveliness lease
duration. It needs Python 3.8 or newer and nothing else. A sourced ROS 2 setup
is only needed to scan a running graph.

## Use

```bash
./qos_lint.py                        # scan every topic on the running graph
./qos_lint.py -t /scan -t /map       # only these topics
./qos_lint.py --save graph.txt       # scan and keep the dump
./qos_lint.py graph.txt              # check a saved dump
./qos_lint.py --json graph.txt       # machine-readable result
ros2 topic info -v /scan | ./qos_lint.py -
```

Try it without ROS:

```bash
./qos_lint.py examples/sample_graph.txt
```

```
/scan: Reliability mismatch
  publisher   /lidar_driver offers BEST_EFFORT
  subscriber  /costmap requests RELIABLE
  why: The subscriber demands that every message is delivered (RELIABLE), but the publisher only sends best effort and never retransmits.
  fix: Set the subscriber to BEST_EFFORT (usual for sensor data, qos_profile_sensor_data), or set the publisher to RELIABLE.
```

The exit code is 0 when no mismatch is found, 1 when there is at least one and
2 when the input cannot be read or holds no publisher/subscriber pair to check,
so it can gate a CI job without passing on an empty graph.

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
