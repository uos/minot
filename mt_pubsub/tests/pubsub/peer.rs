use mt_pubsub::{Node, NodeConfig, Qos};
use std::time::Duration;

/// A free endpoint below the range the system assigns on its own, so no node
/// gets it before the one meant to listen on it.
fn free_endpoint() -> String {
    use std::hash::{BuildHasher, Hasher};
    loop {
        let random = std::collections::hash_map::RandomState::new()
            .build_hasher()
            .finish();
        let port = 20_000 + (random % 12_000) as u16;
        if std::net::TcpListener::bind(("127.0.0.1", port)).is_ok() {
            return format!("tcp/127.0.0.1:{port}");
        }
    }
}
async fn receive<T: mt_sea::Sendable>(subscriber: &mut mt_pubsub::Subscriber<T>) -> T {
    tokio::time::timeout(Duration::from_secs(5), subscriber.next())
        .await
        .unwrap()
        .unwrap()
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn zenoh_peers_feed_the_transfer_report() {
    use mt_pubsub::PeerTransport;
    let zenoh = |name: &str| {
        NodeConfig::new(name)
            .peer_transport(PeerTransport::Zenoh)
            .mode(Qos::Reliable)
            .local_only(true)
    };
    let endpoint = free_endpoint();
    let _seed = Node::create(
        zenoh("seed")
            .listen_endpoint(endpoint.clone())
            .peer_endpoints(vec![]),
    )
    .await
    .unwrap();
    let writer = Node::create(zenoh("writer").peer_endpoints(vec![endpoint.clone()]))
        .await
        .unwrap();
    let reader = Node::create(zenoh("reader").peer_endpoints(vec![endpoint]))
        .await
        .unwrap();
    let mut sub = reader
        .create_subscriber::<String>("/zenoh/report".to_owned(), 16, Qos::Reliable)
        .await
        .unwrap();
    let publisher = writer
        .create_publisher::<String>("/zenoh/report".to_owned(), Qos::Reliable)
        .await
        .unwrap();
    publisher
        .wait_for_subscribers(Duration::from_secs(5))
        .await
        .unwrap();

    let before = mt_sea::client::shm_transfer_stats();
    let large = "x".repeat(2 << 20);
    publisher.publish(&large).await.unwrap();
    assert_eq!(receive(&mut sub).await.len(), large.len());
    publisher.publish(&"small".to_owned()).await.unwrap();
    assert_eq!(receive(&mut sub).await, "small");

    // The counters belong to the whole process, and the other tests of this
    // file run alongside, so they only bound the traffic from below.
    let delta = mt_sea::client::shm_transfer_stats().since(before);
    assert!(delta.network_sends >= 2, "{delta:?}");
    assert!(delta.network_send_bytes > large.len() as u64, "{delta:?}");
    assert!(delta.network_receives >= 2, "{delta:?}");
    assert!(
        delta.network_receive_bytes > large.len() as u64,
        "{delta:?}"
    );
}
