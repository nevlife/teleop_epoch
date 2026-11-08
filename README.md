# teleop_epoch

Remote driving over cellular links: video and control between a vehicle and an operator over
WebRTC, paired by a small signaling server.

The name comes from its safety rule. Every pairing gets a session epoch that only grows; the
vehicle follows a motion command only for the epoch it armed, in increasing sequence, inside the
command's validity window, and a watchdog trip disarms it until a newer epoch arrives. A command
that a network queue releases late can therefore never move the vehicle again.

| Crate | Role |
| --- | --- |
| `crates/proto` | Wire messages (`proto/teleop_epoch/v1`) |
| `crates/guard` | The command gate: sessions, epochs, sequence, validity, watchdog, dead-man |
| `crates/signal` | Signaling server: pairing, session epochs, relaying offer, answer and ICE |

## Build and test

```bash
cargo test
cargo clippy --all-targets -- -D warnings
cargo fmt --check
```

## Signaling protocol (version 1)

The first frame on `/ws` is `{"type":"hello","protocol_version":1,"role":"vehicle"|"operator","robot_id":"..."}`.
The server answers `hello_ack`. Once both roles are present for a robot id, both receive
`peer_ready` with the same `session_id` and `session_epoch` (as text), and the vehicle gets
`create_offer: true`. `offer`, `answer` and `ice` messages are then relayed unchanged. When a peer
leaves, its counterpart receives `peer_left`, and the next pairing gets a larger epoch. Errors are
`{"type":"error","reason":...}`: `hello_expected`, `unsupported_protocol_version`,
`invalid_robot_id`, `role_taken`, `not_paired`, `unexpected_message`. `/healthz` lists who is
connected.
