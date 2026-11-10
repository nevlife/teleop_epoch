# teleop_epoch

Remote driving over cellular links. The vehicle sends the operator's front-camera video on the
teleop tier of [tierlink](https://github.com/nevlife/tierlink), and gates remote motion commands.

The name comes from its safety rule. Every pairing gets a session epoch that only grows; the
vehicle follows a motion command only for the epoch it armed, in increasing sequence, inside the
command's validity window, and a watchdog trip disarms it until a newer epoch arrives. A command
that a network queue releases late can therefore never move the vehicle again.

| File | Role |
| --- | --- |
| `src/guard.hpp` | The command gate: sessions, epochs, sequence, validity, watchdog, dead-man |
| `src/h265_encoder.hpp` | GStreamer H.265 encoder: scales to a width, no periodic keyframe, bitrate and keyframes on request |
| `src/frame_gate.hpp` | Thins the camera to the target rate |
| `src/teleop_video.hpp` | Component `teleop_epoch::TeleopVideo`: camera over flux, encoder, tierlink teleop tier |

## teleop_video

Takes `~/input/image` (`sensor_msgs/Image` over flux), lets 15 frames per second through, encodes
them at 640 pixels wide and sends each access unit as one item of the `front_cam` stream. The
encoder bitrate follows the link controller (`Aimd`) every `encoder.rate_update_ms`. A keyframe
is forced when the stream dropped a frame or the receiver asked for one; otherwise only the first
frame is a keyframe.

| `encoder.element` | Host |
| --- | --- |
| `nvh265enc` | NVIDIA GPU |
| `nvv4l2h265enc` | Jetson AGX Orin, Orin NX. Not yet run on a Jetson |
| `x265enc` | CPU, for Jetson Orin Nano (no hardware encoder) and tests |

```bash
ros2 launch teleop_epoch teleop_video.launch.py input_image:=<camera topic>
```

Parameters are in `config/teleop_video.param.yaml`. The launch starts a `capa_component_container`
unless `container:=` names a running one, because flux needs it.

## Build and test

```bash
colcon build --symlink-install --packages-select teleop_epoch
colcon test --packages-select teleop_epoch
colcon test-result --test-result-base build/teleop_epoch
```

The NVENC encoder test is skipped on a host without `nvh265enc`.

`tmp/teleop_lab` holds the earlier transport experiments (TCP, UDP, RTP over netem and a phone
tether) and their results.
