# teleop_epoch

Remote driving over cellular links. The vehicle sends the operator's front-camera video on the
teleop tier of [tierlink](https://github.com/nevlife/tierlink), and gates remote motion commands.

The name comes from its safety rule. Every pairing gets a session epoch that only grows; the
vehicle follows a motion command only for the epoch it armed, in increasing sequence, inside the
command's validity window, and a watchdog trip disarms it until a newer epoch arrives. A command
that a network queue releases late can therefore never move the vehicle again.

This package holds the vehicle's ROS 2 nodes only. The control messages on the wire
(`tierlink/teleop_messages.hpp`), the desktop operator (`operator/`) and the debugging operator
`tierlink_teleop` are in tierlink, so the server and the operator's host need no ROS 2.

| File                     | Role                                                                                               |
| ------------------------ | -------------------------------------------------------------------------------------------------- |
| `src/guard.hpp`          | The command gate: sessions, epochs, sequence, validity, watchdog, dead-man                         |
| `src/control_logic.hpp`  | Control messages through the guard, into velocity commands and arm states                          |
| `src/h265_encoder.hpp`   | GStreamer H.265 encoder: scales to a width, no periodic keyframe, bitrate and keyframes on request |
| `src/frame_gate.hpp`     | Thins the camera to the target rate                                                                |
| `src/teleop_video.hpp`   | Component `teleop_epoch::TeleopVideo`: camera over flux, encoder, tierlink teleop tier             |
| `src/teleop_control.hpp` | Component `teleop_epoch::TeleopControl`: operator commands, guard, velocity command                |

## Running

```bash
ros2 launch teleop_epoch teleop.launch.py input_images:=<topic>[,<topic>...] cmd_vel:=<teleop command> \
    [streams:=front_cam[,<name>...]]
```

`streams` names the cameras on the link, in the order of `input_images`. The default is one camera,
`front_cam`.

Both components run in one `capa_component_container` unless `container:=` names a running one,
because flux needs it. Parameters are in `config/teleop_video.param.yaml` and
`config/teleop_control.param.yaml`. Both connect to `tierlink_edge` on the vehicle
(tierlink), the vehicle's router and link manager, which holds the TCP and UDP links to the server.

### teleop_video

Takes `~/input/<stream>/image` (`sensor_msgs/Image` over flux) for every name in `streams`, lets 15
frames per second of each through, encodes them at 640 pixels wide and sends each access unit as
one item of that stream. All cameras go out through one Uplink, because the link manager keeps one
report per tier: separate processes would overwrite each other's reports and each take the whole
teleop budget. The cameras share the budget equally; it follows the teleop budget of the vehicle's
link manager (`tierlink_edge`) every `encoder.rate_update_ms`, and the own controller (`Aimd`)
while no budget arrives. A keyframe
is forced when the stream dropped a frame or the receiver asked for one; otherwise only the first
frame is a keyframe. A frame that waited longer than `encoder.max_delay_ms` is dropped.

Frames go out in pieces of `link.chunk_bytes` (1200, one UDP datagram with Zenoh's headers), with
one XOR parity piece after every `link.fec_group` pieces, so one lost piece per group is rebuilt
by the receiver instead of costing a keyframe. The encoder aims at the budget less the parity.

| `encoder.element` | Scaling           | Host                                                                                                                                      |
| ----------------- | ----------------- | ----------------------------------------------------------------------------------------------------------------------------------------- |
| `auto`            | -                 | The first of `nvv4l2h265enc` and `nvh265enc` that encodes a test frame, else `x265enc`. An installed element without its engine fails |
| `nvv4l2h265enc`   | VIC (`nvvidconv`) | Jetson AGX Orin, Orin NX. 3-byte `rgb8` and `bgr8` are padded to 4 bytes on the CPU first, since VIC does not convert them                |
| `nvh265enc`       | CUDA              | NVIDIA GPU. It changes the bitrate without a keyframe; `x265enc` starts a new GOP on every change. Written for GStreamer 1.28; older releases call it `nvcudah265enc`, with other option names |
| `x265enc`         | CPU               | Jetson Orin Nano (no hardware encoder) and tests                                                                                          |

On the AGX Orin, scaling a 960x600 BGRx frame to 640 wide took about 1.3 ms of CPU per frame with VIC
and 9.5 ms on the CPU (`videoconvert ! videoscale`), one `gst-launch-1.0` run each, not on a
dedicated core. `nvv4l2h265enc` ignores GStreamer's force-key-unit event, so a keyframe is forced
with its `force-IDR` signal.

A bitrate change under a tenth is not passed to the encoder, so `x265enc` keeps its GOP.

While something subscribes to `~/output/<stream>/encoded` (`sensor_msgs/CompressedImage`, format `h265`),
every access unit is also published there, for the blackbox; a new subscriber gets a keyframe.

### teleop_control

Listens on the teleop control keys `arm`, `motion`, `stop`, `estop` and `estop_reset`, and answers
on `state`. An arm
request needs a session epoch above every one armed before; the operator takes one from
`teleop_control`, which answers on `<prefix>/teleop/session`. While the armed session is inside
its watchdog, an arm from another session is refused
(`another session is armed`), so a second operator cannot take over by mistake. Nothing
authenticates an operator. Accepted motion commands go out on `~/output/cmd_vel` (`geometry_msgs/Twist`). A remote
stop, an empty message on `~/input/stop`, or the watchdog disarm and publish one zero command, so
the vehicle halts without waiting for the base's own timeout.

`estop` disarms the same way and publishes `~/output/estop`; `estop_reset` publishes
`~/output/estop_reset`. Both are `std_msgs/Empty` and honored from any session. The vehicle's mux
latches the e-stop and releases it only on the reset, so a cause that clears by itself does not
move the vehicle again.

Accepted commands are clamped to `vehicle.max_linear_mps` and `vehicle.max_angular_rps`. A car-like
vehicle sets `vehicle.min_turn_radius_m`: it cannot turn on the spot, so the yaw rate is capped at
`|linear| / radius` and is zero at standstill. The default is the Hunter 2.0; a vehicle that turns
on the spot sets 0.

Before the watchdog stops the vehicle, a late link slows it. While the teleop tier's link reports
from `teleop_video` show the video more than `degrade.video_delay_ms` above its usual delay, or a
command arrives more than `degrade.command_age_ms` after it was sent, accepted commands are capped
at `degrade.linear_mps` (the yaw rate in proportion). The cap is lifted once neither was late for
`degrade.hold_ms`. The arm state carries the reason (`speed limited: video 230 ms late`), and the
operator shows it in the top bar. Without video reports only the command age counts.

Arm, disarm, e-stop requests and rejected commands (once per reason) go to `~/output/events`
(`std_msgs/String`). Every `link.ping_ms` it times its round trip to the server
(`<prefix>/server/ping`) and sends it on the `hop` key with the teleop tier's last link report and
the link manager's budgets, so the operator can tell which hop is slow and sees the uplink as the
vehicle does. Every `link.applied_ms` it sends the velocity command it last published on the
`applied` key, so the operator can compare it with what it sent.

## Build and test

```bash
colcon build --symlink-install --packages-select teleop_epoch
colcon test --packages-select teleop_epoch
colcon test-result --test-result-base build/teleop_epoch
```

The NVENC encoder test is skipped on a host without `nvh265enc`.

## Experiments

`tmp/teleop_lab` holds the earlier transport experiments (TCP, UDP, RTP over netem and a phone
tether) and their results.
