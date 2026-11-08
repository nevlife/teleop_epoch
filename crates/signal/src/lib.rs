//! Signaling server: pairs one vehicle with one operator per robot id, hands both the session
//! (id and epoch) they run under, and relays their WebRTC offer, answer and ICE messages unchanged.
//! Media and control never pass through it.
//!
//! All state belongs to one hub task; connections talk to it through channels.

pub mod registry;

use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use axum::Router;
use axum::extract::State;
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::response::IntoResponse;
use axum::routing::get;
use futures_util::{SinkExt, StreamExt};
use registry::{JoinError, PeerId, Registry, Role};
use serde::{Deserialize, Serialize};
use tokio::net::TcpListener;
use tokio::sync::{mpsc, oneshot};

pub const PROTOCOL_VERSION: u32 = 1;
/// Message types relayed to the counterpart as they are.
const RELAYED: [&str; 3] = ["offer", "answer", "ice"];

#[derive(Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
enum Hello {
    Hello {
        protocol_version: u32,
        role: Role,
        robot_id: String,
    },
}

#[derive(Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
enum ToPeer {
    HelloAck,
    /// The epoch travels as text: JSON numbers cannot carry every u64 exactly.
    PeerReady {
        robot_id: String,
        session_id: String,
        session_epoch: String,
        create_offer: bool,
    },
    PeerLeft,
    Error {
        reason: String,
    },
}

enum Out {
    Text(String),
    Close,
}

enum Event {
    Hello {
        peer: PeerId,
        robot_id: String,
        role: Role,
        tx: mpsc::UnboundedSender<Out>,
    },
    Relay {
        peer: PeerId,
        text: String,
    },
    Gone {
        peer: PeerId,
    },
    Health {
        reply: oneshot::Sender<serde_json::Value>,
    },
}

fn text(msg: &ToPeer) -> Out {
    Out::Text(serde_json::to_string(msg).expect("signaling messages always serialize"))
}

fn valid_robot_id(id: &str) -> bool {
    (1..=64).contains(&id.len())
        && id
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
}

fn unix_ms() -> u64 {
    let since = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    u64::try_from(since.as_millis()).unwrap_or(u64::MAX)
}

async fn hub(mut events: mpsc::UnboundedReceiver<Event>) {
    let mut registry = Registry::default();
    let mut peers: std::collections::HashMap<PeerId, (String, mpsc::UnboundedSender<Out>)> =
        std::collections::HashMap::new();
    while let Some(event) = events.recv().await {
        match event {
            Event::Hello {
                peer,
                robot_id,
                role,
                tx,
            } => match registry.join(&robot_id, role, peer, unix_ms()) {
                Err(JoinError::RoleTaken) => {
                    let _ = tx.send(text(&ToPeer::Error {
                        reason: "role_taken".into(),
                    }));
                    let _ = tx.send(Out::Close);
                }
                Ok(pair) => {
                    let _ = tx.send(text(&ToPeer::HelloAck));
                    peers.insert(peer, (robot_id.clone(), tx));
                    if let Some(pair) = pair {
                        for (who, offers) in [(pair.vehicle, true), (pair.operator, false)] {
                            if let Some((_, tx)) = peers.get(&who) {
                                let _ = tx.send(text(&ToPeer::PeerReady {
                                    robot_id: robot_id.clone(),
                                    session_id: pair.session.id.clone(),
                                    session_epoch: pair.session.epoch.to_string(),
                                    create_offer: offers,
                                }));
                            }
                        }
                    }
                }
            },
            Event::Relay { peer, text: raw } => {
                let target = registry.counterpart(peer).and_then(|p| peers.get(&p));
                match (target, peers.get(&peer)) {
                    (Some((_, tx)), _) => {
                        let _ = tx.send(Out::Text(raw));
                    }
                    (None, Some((_, own))) => {
                        let _ = own.send(text(&ToPeer::Error {
                            reason: "not_paired".into(),
                        }));
                    }
                    (None, None) => {}
                }
            }
            Event::Gone { peer } => {
                peers.remove(&peer);
                if let Some(other) = registry.leave(peer).and_then(|p| peers.get(&p)) {
                    let _ = other.1.send(text(&ToPeer::PeerLeft));
                }
            }
            Event::Health { reply } => {
                let robots: Vec<_> = registry
                    .connected()
                    .into_iter()
                    .filter(|(_, v, o)| *v || *o)
                    .map(|(id, v, o)| serde_json::json!({"robot_id": id, "vehicle": v, "operator": o}))
                    .collect();
                let _ = reply.send(serde_json::json!({ "robots": robots }));
            }
        }
    }
}

async fn connection(socket: WebSocket, events: mpsc::UnboundedSender<Event>) {
    static NEXT_PEER: AtomicU64 = AtomicU64::new(1);
    let peer = NEXT_PEER.fetch_add(1, Ordering::Relaxed);
    let (mut sink, mut stream) = socket.split();
    let (tx, mut rx) = mpsc::unbounded_channel::<Out>();
    let writer = tokio::spawn(async move {
        while let Some(out) = rx.recv().await {
            let sent = match out {
                Out::Text(t) => sink.send(Message::Text(t.into())).await,
                Out::Close => {
                    let _ = sink.send(Message::Close(None)).await;
                    break;
                }
            };
            if sent.is_err() {
                break;
            }
        }
    });

    let reject = |reason: &str| {
        let _ = tx.send(text(&ToPeer::Error {
            reason: reason.into(),
        }));
        let _ = tx.send(Out::Close);
    };
    let first = match stream.next().await {
        Some(Ok(Message::Text(t))) => serde_json::from_str::<Hello>(&t).ok(),
        _ => None,
    };
    match first {
        Some(Hello::Hello {
            protocol_version,
            role,
            robot_id,
        }) => {
            if protocol_version != PROTOCOL_VERSION {
                reject("unsupported_protocol_version");
            } else if !valid_robot_id(&robot_id) {
                reject("invalid_robot_id");
            } else {
                let _ = events.send(Event::Hello {
                    peer,
                    robot_id,
                    role,
                    tx: tx.clone(),
                });
                while let Some(Ok(msg)) = stream.next().await {
                    let Message::Text(t) = msg else { continue };
                    let kind = serde_json::from_str::<serde_json::Value>(&t)
                        .ok()
                        .and_then(|v| v.get("type").and_then(|k| k.as_str()).map(str::to_owned));
                    if kind.as_deref().is_some_and(|k| RELAYED.contains(&k)) {
                        let _ = events.send(Event::Relay {
                            peer,
                            text: t.to_string(),
                        });
                    } else {
                        let _ = tx.send(text(&ToPeer::Error {
                            reason: "unexpected_message".into(),
                        }));
                    }
                }
                let _ = events.send(Event::Gone { peer });
            }
        }
        None => reject("hello_expected"),
    }
    drop(tx);
    let _ = writer.await;
}

async fn ws(
    upgrade: WebSocketUpgrade,
    State(events): State<mpsc::UnboundedSender<Event>>,
) -> impl IntoResponse {
    upgrade.on_upgrade(move |socket| connection(socket, events))
}

async fn healthz(State(events): State<mpsc::UnboundedSender<Event>>) -> impl IntoResponse {
    let (reply, rx) = oneshot::channel();
    let _ = events.send(Event::Health { reply });
    axum::Json(rx.await.unwrap_or_default())
}

/// Serves `/ws` (signaling) and `/healthz` until the listener fails.
pub async fn serve(listener: TcpListener) -> std::io::Result<()> {
    let (events, rx) = mpsc::unbounded_channel();
    tokio::spawn(hub(rx));
    let app = Router::new()
        .route("/ws", get(ws))
        .route("/healthz", get(healthz))
        .with_state(events);
    axum::serve(listener, app).await
}
