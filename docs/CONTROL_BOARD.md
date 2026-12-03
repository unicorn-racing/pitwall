# UR Control Board

The Control Board starts and stops the modules of a ROS 2 racing stack from a browser. It shows
which sensors are alive, how fast every topic runs, and what breaks downstream before you stop
something. It also plans the bandwidth of the topics you want to see remotely, and opens UR Pitwall.

![Control Board](img/control_board.png)

| Part | Where |
|---|---|
| Board library, page, demo binary | `ur-control-board/` (ROS-free) |
| ROS 2 node that measures the real topics | racestack `ros/src/bin/control_board.rs` |
| Launcher (stack container, board, `--status`, `--down`) | racestack `ros/control_board.sh` |
| Manifests | racestack `ros/config/control_board/*.yaml` |
| Module launch files | racestack `ros/launch/board/board_*.launch.xml` |
| `ur-pitwall://` link handler | `scripts/install-url-handler.sh` |

## Quick start

```bash
# racestack (folder unicorn-rs), after the README build steps (install.sh and slam_install.sh)
ros/control_board.sh                      # built-in sim, SLAM localization; open http://127.0.0.1:7600
ros/control_board.sh racestack_sim_truth  # built-in sim, ground-truth pose
ros/control_board.sh --status             # the stack container and its modules
ros/control_board.sh --down               # stop every module and remove the stack container
```

From a laptop, use an SSH tunnel (`ssh -L 7600:localhost:7600 <car>`), or `--bind 0.0.0.0:7600 --token <secret>`.
Without a token, a board that listens beyond loopback is read-only.

To try the page without ROS: `cargo run -p ur-control-board -- --manifest <manifest.yaml> --demo --autostart`.
The demo feed publishes a module's topics only while the module runs and its inputs are alive, so dependencies behave as on the stack.

## The rules (the manifest)

A stack appears on the board through one YAML manifest. A **module** is a group of nodes that is started and stopped
together (for example "SLAM localization" = `slam_node`, "Perception" = `detect` + `tracking` + `tracking_merger`).

```yaml
board: racestack · built-in sim · SLAM localization
mode: sim                       # sim | real: shown on the board in large letters
motion_topic: /vesc/ackermann_cmd   # the command that moves the car
vars: {map: f}                  # ${map} in launch commands; override with --var map=...
                                # ${slot.<id>} = a slot's active variant id (read-only), e.g. ${slot.lidar2d} -> hokuyo;
                                # choosing another variant restarts the running modules whose launch uses it
layers:                         # columns, left to right
  - {id: low_level, name: Low-level}
  - {id: state,   name: State estimation}
  - {id: tools,   name: Tools, aside: true}   # not a column: shown apart, no arrows
modules:
  - id: localization
    name: SLAM localization
    layer: state
    launch: [ros2, launch, unicorn_nodes, board_localization.launch.xml, "map:=${map}"]
    autostart: true
    grace_s: 12                 # seconds after start before missing output counts as a problem
    requires: [/scan, /vesc/odom]
    provides:
      - {topic: /car_state/odom, type: nav_msgs/msg/Odometry, hz: 30}
actions:                        # buttons that publish one message
  - {id: engage, name: Engage autodrive, publish: {topic: /joy, type: sensor_msgs/msg/Joy, msg: {...}, times: 20, hz: 10}}
links:                          # buttons that open another tool
  - {name: Pitwall, url: "ur-pitwall://${host}:7400", module: pitwall, command: "ur-pitwall --connect ${host}:7400"}
```

1. **A module declares only topics.** `provides` = what it publishes and at what rate (`hz: 0` = event topic,
   `latched: true` = published once and kept). `requires` = what it cannot work without. Every arrow, every
   warning and the start order are computed from these two lists. Nobody draws the graph by hand.
2. **One provider per topic.** Two modules may not provide the same topic; the board refuses such a manifest.
   (This catches real bugs: on racestack the simulator and SLAM both published `/car_state/odom` until the
   board's manifest forced the simulator's truth onto `/sim/truth/odom`.)
3. **A module is a unit of start/stop.** One launch command, one process group. No module starts another.
4. **`launch: []` means external**: a sensor driver or an Isaac simulator that runs elsewhere. The board watches
   its topics and never starts or stops it.
5. **`mode` is mandatory on a real car** (`mode: real`), so the page cannot be mistaken for a simulation.
6. **The board publishes nothing on its own.** It publishes only when someone presses an action button.

## What the board shows

| Module state | Meaning |
|---|---|
| running | started, every rated output at least half its rate, every input alive |
| starting | started less than `grace_s` ago |
| blocked | an input is missing. The module may still publish **from stale data** |
| degraded | inputs fine, an output slow or silent |
| failed | exited with an error |
| external | not started by this board, but its topics are alive |
| stopped / offline | not running / external and silent |

**Drive chain.** Every module upstream of `motion_topic` is marked `drive`. The header says **Drive chain OK** only
when all of them run with all their inputs. A topic that is still publishing does not count: on racestack, with
localization stopped, the controller kept publishing commands from its last pose and the drive gate passed them on.
The header then shows **Drive chain broken · commands still flowing** in red.

**Before stopping** a module, the board lists the running modules that would lose an input, and whether the drive
chain breaks. You can stop only that module or it and everything downstream. **Before starting** a module with a
missing input, it offers to start the providers first (in dependency order).

## Independence: the stack never depends on the board

| If … | then … |
|---|---|
| the page is closed or the network drops | nothing happens to the stack |
| the board exits (Ctrl-C) | the modules keep running |
| the board crashes or is killed | the modules keep running (no SIGHUP, no SIGPIPE) |
| the board starts again | it adopts the running modules (marked `adopted`) |
| you want the stack gone | `ros/control_board.sh --down` |

How: the modules run in a long-lived container (`ur-cb-stack-<domain>`), each in its own session and process group,
with its output in a log file (`/tmp/ur-control-board/<module>.log`) instead of a pipe. A state file per module
(`<module>.json`: process group, start time, command) lets a new board find them. The board is a guest in the
container (`docker exec`). Stopping a module sends SIGINT to its process group, then SIGTERM, then SIGKILL.

Tested on 2026-11-24 with racestack on the built-in simulator: board killed with SIGKILL, the drive command stayed
at 50 Hz and the pose at 80 Hz; a new board adopted all 8 modules; `--down` stopped everything.

## In UR Pitwall (the laptop app)

The viewer has a **CONTROL BOARD** tab next to **RACE**. It connects to the board on the same host as the telemetry
(`HOST:7600`; `--board HOST[:PORT]`, `--board-token T`, `--board-view` to open on it, `--no-board` to turn it off).

![Control Board in UR Pitwall](img/pitwall_control_board.png)

- **Separate link.** The tab is its own TCP connection to the board. The telemetry stream (`pitwall_bridge`, :7400)
  stays read-only and is not slowed by it. Start/stop and actions go only over this link, with the board's token.
- **Small.** The board's structure (`/api/static`, ~7 kB) is read once per connection. After that only live values
  arrive (`/api/lite`): an event when a module's health, a topic's rate (quantized, ±25 % hysteresis) or an input
  changes, checked once a second, and a 3-byte keepalive every 5 s. Measured on the demo: 7.7 kB per minute
  (~0.13 kB/s), against ~40 kB per update for the web page's full state. The topic table and logs stay in the web page.
- **Dies quietly.** 8 s without data means the board or the link is gone: the tab shows *board offline · stack
  unaffected* and reconnects with back-off (1-10 s). Closing the viewer, losing WiFi or killing the board changes nothing
  on the car (see "Independence" below). The RTT shown comes from the telemetry link: no extra probing traffic.

## Finding a car, power-on, and the network (tested on unicorn3, 2026-11-25)

**Finding a car.** The board sends a small UDP datagram every 2 s to the broadcast address of each interface
(port 7690: car name, board and telemetry ports, sim/real). `ur-pitwall discover` lists the cars on the network;
`ur-pitwall --connect auto` connects to the first one, `--connect unicorn3` to the one with that name. No address needed.

**Power-on.** `ros/control_board.sh --boot --autostart-only pitwall` sets the car up once: Docker starts the stack
container at every boot (`--restart unless-stopped`), its main process keeps a board running (restarted 3 s after it
dies, adopting the modules), and only the listed modules start. The driving stack waits for a command from Pitwall.
`--down` undoes it. Tested by restarting the container (board back in ~4 s) and by killing the board (back in ~4 s,
modules adopted); not yet by a real reboot.

**The car's network** (`scripts/netpilot/`, install once with sudo on the car). The car joins a known WiFi (the
preferred one has priority 100: `sudo ur-netpilot router SSID [PASSWORD]`). With no known WiFi in range after 10 s it
opens its own hotspot (named after the host, car at 10.42.0.1); a known WiFi in range gets 30 s first. While on the
hotspot with no laptop connected, it returns to the best known WiFi every 2 min; with a laptop connected it never
switches. `sudo ur-netpilot test 180` tries the hotspot for 3 min and comes back by itself; `sudo ur-netpilot password`.

**ROS stays on the car.** All ROS 2 nodes of the car use a loopback-only DDS configuration
([examples/cyclonedds-local.xml](examples/cyclonedds-local.xml)); the only things on the network are the Pitwall
telemetry (TCP 7400), the board (HTTP 7600) and the beacon (UDP 7690). Checked with an active unicast probe from another
computer: a control topic published over WiFi was seen, none of the car's topics were.

**A real car.** racestack `cars/unicorn3/` is unicorn3's profile: everything in the car image `unicorn-car:jazzy`
(racestack `docker/Dockerfile.car`: VESC, MicroStrain, Livox Mid-360 and its 2D `/scan`, no conda), racestack's drive
gate and Pitwall bridge, and test buttons (wheels 0.5 m/s for 2 s, steering) that always end with a stop message
(`stop_msg`). `cars/unicorn3/board.sh` passes the devices (`-v /dev:/dev`, USB serial allowed) and the loopback DDS file.
Devices are opened by stable names (`/dev/VESC`, `/dev/serial/by-id/...`), never `/dev/ttyACMn`.
When the gate itself is short of input the header says *gate holding the car stopped* (it publishes zeros); *commands
still flowing* is kept for the dangerous case, a break upstream of a gate that still passes commands.

## Bridge & link

The **Bridge & link** tab lists every topic in the ROS graph with its measured rate, message size and bandwidth.
Tick the topics you want to see remotely: the board adds them up (+15 % transport overhead) and compares the total with
the link between your browser and the board (round-trip time and a 1 MB download, measured every 30 s).
**comfortable** = under 50 % of the link and RTT < 60 ms; **tight** = under 80 % and RTT < 150 ms; **too much** otherwise.
The selection is kept in `bridge_file` (json) for a bridge to use.

## Pitwall

**Open Pitwall** starts the Pitwall bridge module (with its inputs) if it is not running, then opens
`ur-pitwall://<host>:7400`. Register that link once per laptop with `pitwall/scripts/install-url-handler.sh`
(Linux, no sudo). Without it, the dialog shows the command to run.

## HTTP API

| Route | |
|---|---|
| `GET /` | the page (`?poll=1`: polling instead of server-sent events; `#module=ID&tab=bridge&ask=stop` deep links) |
| `GET /api/state`, `GET /api/stream` | full state, once or as server-sent events every 0.5 s |
| `GET /api/impact?op=stop\|start&id=M` | what stopping M breaks / what starting M needs |
| `POST /api/module/M/start\|stop\|restart` | `{"token", "with_deps", "cascade"}` |
| `POST /api/action/A` | `{"token"}` |
| `GET /api/log/M?n=200` | last lines of a module's log |
| `POST /api/bridge` | `{"topics": [...]}` |
| `GET /api/ping`, `GET /api/probe?kb=N` | link measurement |

## Another stack

Write a manifest for it. If its nodes are already started by one big launch file, split it into one launch file per
module (racestack's `board_*.launch.xml` are an example), or set `launch: []` and use the board only to watch.
The ROS node needs only `manifest`; it measures any topic whose message type the r2r build knows.
