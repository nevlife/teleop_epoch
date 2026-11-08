#![expect(
    clippy::unwrap_used,
    reason = "test helpers fail the test on any error"
)]

use futures_util::{SinkExt, StreamExt};
use serde_json::{Value, json};
use tokio::net::TcpListener;
use tokio_tungstenite::tungstenite::Message;

type Ws =
    tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>>;

async fn server() -> String {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(teleop_epoch_signal::serve(listener));
    format!("ws://{addr}/ws")
}

async fn join(url: &str, role: &str) -> Ws {
    let (mut ws, _) = tokio_tungstenite::connect_async(url).await.unwrap();
    let hello =
        json!({"type": "hello", "protocol_version": 1, "role": role, "robot_id": "rover-01"});
    ws.send(Message::Text(hello.to_string().into()))
        .await
        .unwrap();
    ws
}

async fn next(ws: &mut Ws) -> Value {
    loop {
        match ws.next().await.unwrap().unwrap() {
            Message::Text(t) => return serde_json::from_str(&t).unwrap(),
            Message::Close(_) => return json!({"type": "closed"}),
            _ => {}
        }
    }
}

#[tokio::test]
async fn pairs_relays_and_renews_the_epoch() {
    let url = server().await;
    let mut vehicle = join(&url, "vehicle").await;
    assert_eq!(next(&mut vehicle).await["type"], "hello_ack");
    let mut operator = join(&url, "operator").await;
    assert_eq!(next(&mut operator).await["type"], "hello_ack");

    let v_ready = next(&mut vehicle).await;
    let o_ready = next(&mut operator).await;
    assert_eq!(v_ready["type"], "peer_ready");
    assert_eq!(v_ready["create_offer"], true);
    assert_eq!(o_ready["create_offer"], false);
    assert_eq!(v_ready["session_id"], o_ready["session_id"]);
    let epoch: u64 = v_ready["session_epoch"].as_str().unwrap().parse().unwrap();

    let offer = json!({"type": "offer", "sdp": "v=0"});
    vehicle
        .send(Message::Text(offer.to_string().into()))
        .await
        .unwrap();
    assert_eq!(next(&mut operator).await, offer);

    let mut intruder = join(&url, "operator").await;
    assert_eq!(next(&mut intruder).await["reason"], "role_taken");

    operator.close(None).await.unwrap();
    assert_eq!(next(&mut vehicle).await["type"], "peer_left");

    let mut again = join(&url, "operator").await;
    assert_eq!(next(&mut again).await["type"], "hello_ack");
    let renewed = next(&mut vehicle).await;
    let epoch2: u64 = renewed["session_epoch"].as_str().unwrap().parse().unwrap();
    assert!(epoch2 > epoch);
    assert_ne!(renewed["session_id"], v_ready["session_id"]);
}

#[tokio::test]
async fn refuses_a_bad_hello() {
    let url = server().await;
    let (mut ws, _) = tokio_tungstenite::connect_async(&url).await.unwrap();
    let hello =
        json!({"type": "hello", "protocol_version": 1, "role": "vehicle", "robot_id": "bad id"});
    ws.send(Message::Text(hello.to_string().into()))
        .await
        .unwrap();
    assert_eq!(next(&mut ws).await["reason"], "invalid_robot_id");
}
