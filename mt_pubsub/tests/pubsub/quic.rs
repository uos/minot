//! The peer mode tests of `peer.rs`, on the QUIC transport.
use mt_pubsub::{CoordMode, Node, NodeConfig, PeerTransport, Qos};
use std::{net::UdpSocket, time::Duration};

fn free_endpoint() -> String {
    let listener = UdpSocket::bind("127.0.0.1:0").unwrap();
    format!("quic/{}", listener.local_addr().unwrap())
}
async fn seed() -> (Node, String) {
    let endpoint = free_endpoint();
    let node = Node::create(
        NodeConfig::new("seed")
            .peer_transport(PeerTransport::Quic)
            .mode(Qos::BestEffort)
            .local_only(true)
            .listen_endpoint(endpoint.clone())
            .peer_endpoints(vec![]),
    )
    .await
    .unwrap();
    (node, endpoint)
}
async fn peer(name: &str, endpoint: &str) -> Node {
    Node::create(
        NodeConfig::new(name)
            .peer_transport(PeerTransport::Quic)
            .mode(Qos::BestEffort)
            .local_only(true)
            .peer_endpoints(vec![endpoint.to_owned()]),
    )
    .await
    .unwrap()
}
async fn receive<T: mt_sea::Sendable>(subscriber: &mut mt_pubsub::Subscriber<T>) -> T {
    tokio::time::timeout(Duration::from_secs(5), subscriber.next())
        .await
        .unwrap()
        .unwrap()
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn peers_exchange_all_delivery_modes_without_a_coordinator() {
    assert!(matches!(
        NodeConfig::new("default")
            .peer_transport(PeerTransport::Quic)
            .coordinator_mode(),
        CoordMode::Peer
    ));
    let (_seed, endpoint) = seed().await;
    let writer = peer("writer", &endpoint).await;
    let reader = peer("reader", &endpoint).await;
    for (index, qos) in [Qos::BestEffort, Qos::TryReliable, Qos::Reliable]
        .into_iter()
        .enumerate()
    {
        let topic = format!("/peer/mode/{index}");
        let mut sub = reader
            .create_subscriber::<String>(topic.clone(), 16, qos)
            .await
            .unwrap();
        let publisher = writer.create_publisher::<String>(topic, qos).await.unwrap();
        publisher
            .wait_for_subscribers(Duration::from_secs(5))
            .await
            .unwrap();
        for index in 0..10 {
            publisher
                .publish(&format!("message-{index}"))
                .await
                .unwrap();
        }
        for index in 0..10 {
            assert_eq!(receive(&mut sub).await, format!("message-{index}"));
        }
        sub.unsubscribe().await.unwrap();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn bootstrap_peers_may_be_host_names_or_the_node_itself() {
    let (seed, endpoint) = seed().await;
    let port = endpoint.rsplit(':').next().unwrap();
    let own = free_endpoint();
    let node = Node::create(
        NodeConfig::new("named")
            .peer_transport(PeerTransport::Quic)
            .mode(Qos::BestEffort)
            .local_only(true)
            .listen_endpoint(own.clone())
            .peer_endpoints(vec![format!("quic/localhost:{port}"), own]),
    )
    .await
    .unwrap();
    let mut sub = seed
        .create_subscriber::<String>("/peer/named".to_owned(), 16, Qos::TryReliable)
        .await
        .unwrap();
    let publisher = node
        .create_publisher::<String>("/peer/named".to_owned(), Qos::TryReliable)
        .await
        .unwrap();
    publisher
        .wait_for_subscribers(Duration::from_secs(5))
        .await
        .unwrap();
    publisher.publish(&"named".to_owned()).await.unwrap();
    assert_eq!(receive(&mut sub).await, "named");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn retained_samples_and_new_images_reach_late_subscribers() {
    let (_seed, endpoint) = seed().await;
    let writer = peer("image_writer", &endpoint).await;
    let reader = peer("image_reader", &endpoint).await;
    let publisher = writer
        .create_publisher::<mt_net::Image>("/peer/image".into(), Qos::Reliable.transient_local())
        .await
        .unwrap();
    let image = mt_net::Image {
        width: 2,
        height: 1,
        encoding: "rgb8".into(),
        step: 6,
        data: vec![1, 2, 3, 4, 5, 6],
        ..Default::default()
    };
    publisher.publish(&image).await.unwrap();
    let mut sub = reader
        .create_subscriber::<mt_net::Image>("/peer/image".into(), 8, Qos::Reliable)
        .await
        .unwrap();
    assert_eq!(receive(&mut sub).await, image);
    publisher
        .wait_for_subscribers(Duration::from_secs(5))
        .await
        .unwrap();
    publisher.publish(&image).await.unwrap();
    assert_eq!(receive(&mut sub).await, image);
    assert!(
        sub.try_next().is_none(),
        "retained/live overlap must not duplicate a sample"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn reliable_acknowledges_enqueue_and_respects_backpressure() {
    let (_seed, endpoint) = seed().await;
    let writer = peer("blocked_writer", &endpoint).await;
    let reader = peer("blocked_reader", &endpoint).await;
    let mut sub = reader
        .create_subscriber::<String>("/peer/backpressure".into(), 1, Qos::Reliable)
        .await
        .unwrap();
    let publisher = writer
        .create_publisher::<String>("/peer/backpressure".into(), Qos::Reliable)
        .await
        .unwrap();
    publisher
        .wait_for_subscribers(Duration::from_secs(5))
        .await
        .unwrap();
    publisher.publish(&"first".to_owned()).await.unwrap();
    let second = publisher.clone();
    let sending = tokio::spawn(async move { second.publish(&"second".to_owned()).await });
    tokio::time::sleep(Duration::from_millis(100)).await;
    assert!(!sending.is_finished());
    assert_eq!(receive(&mut sub).await, "first");
    sending.await.unwrap().unwrap();
    assert_eq!(receive(&mut sub).await, "second");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn gossip_keeps_peers_connected_after_bootstrap_leaves() {
    let (bootstrap, endpoint) = seed().await;
    let writer = peer("mesh_writer", &endpoint).await;
    let reader = peer("mesh_reader", &endpoint).await;
    let mut sub = reader
        .create_subscriber::<String>("/peer/mesh".into(), 8, Qos::Reliable)
        .await
        .unwrap();
    let publisher = writer
        .create_publisher::<String>("/peer/mesh".into(), Qos::Reliable)
        .await
        .unwrap();
    publisher
        .wait_for_subscribers(Duration::from_secs(5))
        .await
        .unwrap();
    publisher.publish(&"before".into()).await.unwrap();
    assert_eq!(receive(&mut sub).await, "before");
    drop(bootstrap);
    tokio::time::sleep(Duration::from_millis(200)).await;
    publisher.publish(&"after".into()).await.unwrap();
    assert_eq!(receive(&mut sub).await, "after");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn qos_and_types_are_checked_without_coordinator_registration() {
    let (_seed, endpoint) = seed().await;
    let writer = peer("type_writer", &endpoint).await;
    let reader = peer("type_reader", &endpoint).await;
    let _sub = reader
        .create_subscriber::<u64>("/peer/type".into(), 8, Qos::Reliable)
        .await
        .unwrap();
    let publisher = writer
        .create_publisher::<String>("/peer/type".into(), Qos::Reliable)
        .await
        .unwrap();
    assert!(
        publisher
            .wait_for_subscribers(Duration::from_millis(150))
            .await
            .is_err()
    );
    let be = writer
        .create_publisher::<u64>("/peer/qos".into(), Qos::BestEffort)
        .await
        .unwrap();
    // Discovery is asynchronous: an already known incompatibility returns an
    // error immediately; a subsequently discovered one closes the subscription.
    if let Ok(mut incompatible) = reader
        .create_subscriber::<u64>("/peer/qos".into(), 8, Qos::Reliable)
        .await
    {
        assert!(
            tokio::time::timeout(Duration::from_secs(5), incompatible.next())
                .await
                .unwrap()
                .is_none()
        );
    }
    drop(be);
    assert!(
        reader
            .create_subscriber::<u64>("/peer/zero".into(), 0, Qos::BestEffort)
            .await
            .is_err()
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn reliable_waits_for_a_stalled_subscriber_past_the_send_budget() {
    let (_seed, endpoint) = seed().await;
    let budget = mt_sea::Timing {
        registration_timeout_ms: 200,
        ..Default::default()
    };
    let writer = Node::create(
        NodeConfig::new("patient_writer")
            .peer_transport(PeerTransport::Quic)
            .mode(Qos::BestEffort)
            .local_only(true)
            .timing(budget)
            .peer_endpoints(vec![endpoint.clone()]),
    )
    .await
    .unwrap();
    let reader = peer("stalled_reader", &endpoint).await;
    let mut sub = reader
        .create_subscriber::<String>("/peer/stalled".into(), 1, Qos::Reliable)
        .await
        .unwrap();
    let publisher = writer
        .create_publisher::<String>("/peer/stalled".into(), Qos::Reliable)
        .await
        .unwrap();
    publisher
        .wait_for_subscribers(Duration::from_secs(5))
        .await
        .unwrap();
    publisher.publish(&"first".to_owned()).await.unwrap();
    let second = publisher.clone();
    let sending = tokio::spawn(async move { second.publish(&"second".to_owned()).await });
    // The subscriber's queue is full for five send budgets.
    tokio::time::sleep(Duration::from_millis(1_000)).await;
    assert!(!sending.is_finished());
    assert_eq!(receive(&mut sub).await, "first");
    sending.await.unwrap().unwrap();
    assert_eq!(receive(&mut sub).await, "second");
    publisher.publish(&"third".to_owned()).await.unwrap();
    assert_eq!(receive(&mut sub).await, "third");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn losing_a_reliable_peer_is_still_fatal() {
    let (_seed, endpoint) = seed().await;
    let reader = peer("fatal_reader", &endpoint).await;
    let writer = Node::create(
        NodeConfig::new("fatal_writer")
            .peer_transport(PeerTransport::Quic)
            .local_only(true)
            .peer_endpoints(vec![endpoint]),
    )
    .await
    .unwrap();
    let mut sub = reader
        .create_subscriber::<String>("/peer/fatal".into(), 8, Qos::Reliable)
        .await
        .unwrap();
    let publisher = writer
        .create_publisher::<String>("/peer/fatal".into(), Qos::Reliable)
        .await
        .unwrap();
    publisher
        .wait_for_subscribers(Duration::from_secs(5))
        .await
        .unwrap();
    publisher.publish(&"ready".into()).await.unwrap();
    assert_eq!(receive(&mut sub).await, "ready");
    let shutdown = reader.shutdown_token();
    drop(publisher);
    drop(writer);
    tokio::time::timeout(Duration::from_secs(5), shutdown.cancelled())
        .await
        .unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn multicast_discovers_default_peers() {
    let writer = Node::create(
        NodeConfig::new("scout_writer")
            .peer_transport(PeerTransport::Quic)
            .mode(Qos::BestEffort)
            .local_only(true),
    )
    .await
    .unwrap();
    let reader = Node::create(
        NodeConfig::new("scout_reader")
            .peer_transport(PeerTransport::Quic)
            .mode(Qos::BestEffort)
            .local_only(true),
    )
    .await
    .unwrap();
    let mut sub = reader
        .create_subscriber::<String>("/peer/scouting".into(), 8, Qos::Reliable)
        .await
        .unwrap();
    let publisher = writer
        .create_publisher::<String>("/peer/scouting".into(), Qos::Reliable)
        .await
        .unwrap();
    publisher
        .wait_for_subscribers(Duration::from_secs(5))
        .await
        .unwrap();
    publisher.publish(&"discovered".into()).await.unwrap();
    assert_eq!(receive(&mut sub).await, "discovered");
}

/// Large samples between nodes on one host go through shared memory, in order
/// with the small ones that stay on QUIC.
#[cfg(all(feature = "shm", unix))]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn large_samples_use_shared_memory_and_keep_their_order() {
    let (_seed, endpoint) = seed().await;
    let writer = peer("writer", &endpoint).await;
    let reader = peer("reader", &endpoint).await;
    let large = |index: usize| format!("{index}:{}", "x".repeat(2 << 20));
    // The link comes up shortly after the peers connect; until then large
    // samples travel over QUIC.
    let mut warm = reader
        .create_subscriber::<String>("/peer/shm/warm".to_owned(), 16, Qos::BestEffort)
        .await
        .unwrap();
    let warmup = writer
        .create_publisher::<String>("/peer/shm/warm".to_owned(), Qos::BestEffort)
        .await
        .unwrap();
    warmup
        .wait_for_subscribers(Duration::from_secs(5))
        .await
        .unwrap();
    let (before, _) = mt_pubsub::peer_shm_samples();
    for _ in 0..100 {
        warmup.publish(&large(0)).await.unwrap();
        receive(&mut warm).await;
        if mt_pubsub::peer_shm_samples().0 > before {
            break;
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    assert!(
        mt_pubsub::peer_shm_samples().0 > before,
        "no shared memory link"
    );
    for (index, qos) in [Qos::BestEffort, Qos::TryReliable, Qos::Reliable]
        .into_iter()
        .enumerate()
    {
        let topic = format!("/peer/shm/{index}");
        let mut sub = reader
            .create_subscriber::<String>(topic.clone(), 32, qos)
            .await
            .unwrap();
        let publisher = writer.create_publisher::<String>(topic, qos).await.unwrap();
        publisher
            .wait_for_subscribers(Duration::from_secs(5))
            .await
            .unwrap();
        let (sent, received) = mt_pubsub::peer_shm_samples();
        if qos == Qos::BestEffort {
            for index in 0..5 {
                publisher.publish(&large(index)).await.unwrap();
                assert_eq!(receive(&mut sub).await, large(index));
            }
        } else {
            for index in 0..10 {
                let small = format!("small-{index}");
                publisher.publish(&small).await.unwrap();
                publisher.publish(&large(index)).await.unwrap();
            }
            for index in 0..10 {
                assert_eq!(receive(&mut sub).await, format!("small-{index}"));
                assert_eq!(receive(&mut sub).await, large(index));
            }
        }
        let (sent_now, received_now) = mt_pubsub::peer_shm_samples();
        assert!(sent_now >= sent + 5, "{qos:?} did not use shared memory");
        assert!(received_now >= received + 5);
        sub.unsubscribe().await.unwrap();
    }
}

#[test]
fn publishing_works_outside_of_tokio() {
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
        .unwrap();
    let (publisher, mut sub, _nodes) = runtime.block_on(async {
        let (seed, endpoint) = seed().await;
        let writer = peer("writer", &endpoint).await;
        let reader = peer("reader", &endpoint).await;
        let sub = reader
            .create_subscriber::<String>("/outside".to_owned(), 16, Qos::Reliable)
            .await
            .unwrap();
        let publisher = writer
            .create_publisher::<String>("/outside".to_owned(), Qos::Reliable)
            .await
            .unwrap();
        (publisher, sub, (seed, writer, reader))
    });
    // A plain thread with an executor that is not Tokio, as a caller without
    // a runtime of its own uses.
    std::thread::spawn(move || {
        futures_lite::future::block_on(async {
            publisher
                .wait_for_subscribers(Duration::from_secs(5))
                .await
                .unwrap();
            for index in 0..10 {
                publisher
                    .publish(&format!("message-{index}"))
                    .await
                    .unwrap();
            }
        })
    })
    .join()
    .unwrap();
    runtime.block_on(async {
        for index in 0..10 {
            assert_eq!(receive(&mut sub).await, format!("message-{index}"));
        }
    });
}

/// QUIC samples show up in the transfer report that Zenoh feeds as well.
#[cfg(feature = "shm")]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn quic_transfers_feed_the_shared_transfer_report() {
    let before = mt_sea::client::shm_transfer_stats();
    let (_seed, endpoint) = seed().await;
    let writer = peer("writer", &endpoint).await;
    let reader = peer("reader", &endpoint).await;
    let mut sub = reader
        .create_subscriber::<String>("/transfers".to_owned(), 16, Qos::Reliable)
        .await
        .unwrap();
    let publisher = writer
        .create_publisher::<String>("/transfers".to_owned(), Qos::Reliable)
        .await
        .unwrap();
    publisher
        .wait_for_subscribers(Duration::from_secs(5))
        .await
        .unwrap();
    for index in 0..10 {
        publisher
            .publish(&format!("message-{index}"))
            .await
            .unwrap();
    }
    for index in 0..10 {
        assert_eq!(receive(&mut sub).await, format!("message-{index}"));
    }
    let delta = mt_sea::client::shm_transfer_stats().since(before);
    assert!(delta.has_traffic());
    assert!(
        delta.send_successes + delta.network_sends >= 10,
        "{delta:?}"
    );
    assert!(delta.receives + delta.network_receives >= 10, "{delta:?}");
    assert!(delta.send_bytes + delta.network_send_bytes > 0, "{delta:?}");
}
