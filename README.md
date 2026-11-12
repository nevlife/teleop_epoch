# teleop_epoch

Remote driving over cellular links. The vehicle sends the operator's front-camera video on the
teleop tier of [tierlink](https://github.com/nevlife/tierlink), and gates remote motion commands.

The name comes from its safety rule. Every pairing gets a session epoch that only grows; the
vehicle follows a motion command only for the epoch it armed, in increasing sequence, inside the
command's validity window, and a watchdog trip disarms it until a newer epoch arrives. A command
that a network queue releases late can therefore never move the vehicle again.

| File                           | Role                                                                                               |
| ------------------------------ | -------------------------------------------------------------------------------------------------- |
| `src/guard.hpp`                | The command gate: sessions, epochs, sequence, validity, watchdog, dead-man                         |
| `src/messages.hpp`             | Arm request, motion command, stop command and arm state on the wire                                |
| `src/control_logic.hpp`        | Control messages through the guard, into velocity commands and arm states                          |
| `src/h265_encoder.hpp`         | GStreamer H.265 encoder: scales to a width, no periodic keyframe, bitrate and keyframes on request |
| `src/frame_gate.hpp`           | Thins the camera to the target rate                                                                |
| `src/teleop_video.hpp`         | Component `teleop_epoch::TeleopVideo`: camera over flux, encoder, tierlink teleop tier             |
| `src/teleop_control.hpp`       | Component `teleop_epoch::TeleopControl`: operator commands, guard, velocity command                |
| `src/teleop_operator_main.cpp` | `teleop_operator`, a debugging operator without video                                              |

## Running

```bash
ros2 launch teleop_epoch teleop.launch.py input_image:=<camera topic> cmd_vel:=<teleop command>
```

Both components run in one `capa_component_container` unless `container:=` names a running one,
because flux needs it. Parameters are in `config/teleop_video.param.yaml` and
`config/teleop_control.param.yaml`. The server only routes: a Zenoh router that
both the vehicle and the operator connect to.

### teleop_video

Takes `~/input/image` (`sensor_msgs/Image` over flux), lets 15 frames per second through, encodes
them at 640 pixels wide and sends each access unit as one item of the `front_cam` stream. The
encoder bitrate follows the link controller (`Aimd`) every `encoder.rate_update_ms`. A keyframe
is forced when the stream dropped a frame or the receiver asked for one; otherwise only the first
frame is a keyframe. A frame that waited longer than `encoder.max_delay_ms` is dropped.

| `encoder.element` | Host                                                                                                                       |
| ----------------- | -------------------------------------------------------------------------------------------------------------------------- |
| `nvcudah265enc`   | NVIDIA GPU. It changes the bitrate without a keyframe; the older `nvh265enc` and `x265enc` start a new GOP on every change |
| `nvv4l2h265enc`   | Jetson AGX Orin, Orin NX. Not yet run on a Jetson                                                                          |
| `x265enc`         | CPU, for Jetson Orin Nano (no hardware encoder) and tests                                                                  |

A bitrate change under a tenth is not passed to the encoder, so `x265enc` keeps its GOP.

### teleop_control

Listens on the teleop control keys `arm`, `motion` and `stop`, and answers on `state`. An arm
request needs a session epoch above every one armed before; the operator takes one from
`teleop_control`, which answers on `<prefix>/teleop/session`. While the armed session is inside
its watchdog, an arm from another session is refused
(`another session is armed`), so a second operator cannot take over by mistake. Nothing
authenticates an operator. Accepted motion commands go out on `~/output/cmd_vel` (`geometry_msgs/Twist`). A remote
stop, an empty message on `~/input/stop`, or the watchdog disarm and publish one zero command, so
the vehicle halts without waiting for the base's own timeout.

```bash
teleop_operator tcp/<server>:7447 scv/r01 r01 0.3 3   # arm, drive at 0.3 m/s for 3 s, stop
```

## Build and test

```bash
colcon build --symlink-install --packages-select teleop_epoch
colcon test --packages-select teleop_epoch
colcon test-result --test-result-base build/teleop_epoch
```

The NVENC encoder test is skipped on a host without `nvcudah265enc`.

`tmp/teleop_lab` holds the earlier transport experiments (TCP, UDP, RTP over netem and a phone
tether) and their results.
