//! The peer mode tests of `peer.rs`, on the QUIC transport.
use mt_pubsub::{Node, NodeConfig, PeerTransport, Qos};
use std::{net::UdpSocket, time::Duration};

fn free_endpoint() -> String {
    let listener = UdpSocket::bind("127.0.0.1:0").unwrap();
    format!("quic/{}", listener.local_addr().unwrap())
}
/// A node from `config` that listens on a free port. Another test can take
/// the port between picking and binding it, and the node then takes another.
async fn listening(config: impl Fn(String) -> NodeConfig) -> (Node, String) {
    loop {
        let endpoint = free_endpoint();
        match Node::create(config(endpoint.clone())).await {
            Ok(node) => return (node, endpoint),
            Err(error) if in_use(&error) => continue,
            Err(error) => panic!("{error:#}"),
        }
    }
}
fn in_use(error: &anyhow::Error) -> bool {
    error.chain().any(|cause| {
        cause
            .downcast_ref::<std::io::Error>()
            .is_some_and(|cause| cause.kind() == std::io::ErrorKind::AddrInUse)
    })
}
async fn seed() -> (Node, String) {
    listening(|endpoint| {
        NodeConfig::new("seed")
            .peer_transport(PeerTransport::Quic)
            .mode(Qos::BestEffort)
            .local_only(true)
            .listen_endpoint(endpoint)
            .peer_endpoints(vec![])
    })
    .await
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
async fn bootstrap_peers_may_be_host_names_or_the_node_itself() {
    let (seed, endpoint) = seed().await;
    let port = endpoint.rsplit(':').next().unwrap();
    let (node, _) = listening(|own| {
        NodeConfig::new("named")
            .peer_transport(PeerTransport::Quic)
            .mode(Qos::BestEffort)
            .local_only(true)
            .listen_endpoint(own.clone())
            .peer_endpoints(vec![format!("quic/localhost:{port}"), own])
    })
    .await;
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
