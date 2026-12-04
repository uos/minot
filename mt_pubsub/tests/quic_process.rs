//! Reliable delivery to a subscriber in another process on this machine.
#![cfg(unix)]
use mt_pubsub::{Node, NodeConfig, PeerTransport, Qos};
use std::{
    process::{Child, Command, Stdio},
    time::Duration,
};

const TOPIC: &str = "/process/reliable";

/// The subscriber process, a reliable node. It reads until it is killed.
#[test]
fn reliable_reader_worker() {
    let Ok(endpoint) = std::env::var("MINOT_TEST_WRITER_ENDPOINT") else {
        return;
    };
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .unwrap();
    runtime.block_on(async {
        let node = Node::create(
            NodeConfig::new("process_reader")
                .peer_transport(PeerTransport::Quic)
                .mode(Qos::Reliable)
                .local_only(true)
                .peer_endpoints(vec![endpoint]),
        )
        .await
        .unwrap();
        let mut sub = node
            .create_subscriber::<String>(TOPIC.into(), 1, Qos::Reliable)
            .await
            .unwrap();
        while let Some(message) = sub.next().await {
            println!("received {message}");
        }
    });
}

fn in_use(error: &anyhow::Error) -> bool {
    error.chain().any(|cause| {
        cause
            .downcast_ref::<std::io::Error>()
            .is_some_and(|cause| cause.kind() == std::io::ErrorKind::AddrInUse)
    })
}

struct Worker(Child);
impl Drop for Worker {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn signal(child: &Child, name: &str) {
    let status = Command::new("kill")
        .args([&format!("-{name}"), &child.id().to_string()])
        .status()
        .unwrap();
    assert!(status.success());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_paused_reader_process_is_waited_for_and_a_killed_one_ends_the_writer() {
    // The writer listens. Another process can take the port between picking
    // and binding it, and the writer then takes another.
    let (writer, endpoint) = loop {
        let endpoint = {
            let socket = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
            format!("quic/{}", socket.local_addr().unwrap())
        };
        let created = Node::create(
            NodeConfig::new("process_writer")
                .peer_transport(PeerTransport::Quic)
                .mode(Qos::BestEffort)
                .local_only(true)
                .listen_endpoint(endpoint.clone())
                .peer_endpoints(vec![]),
        )
        .await;
        match created {
            Ok(writer) => break (writer, endpoint),
            Err(error) if in_use(&error) => continue,
            Err(error) => panic!("{error:#}"),
        }
    };
    let mut worker = Worker(
        Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "reliable_reader_worker", "--nocapture"])
            .env("MINOT_TEST_WRITER_ENDPOINT", &endpoint)
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .unwrap(),
    );
    let publisher = writer
        .create_publisher::<String>(TOPIC.into(), Qos::Reliable)
        .await
        .unwrap();
    publisher
        .wait_for_subscribers(Duration::from_secs(20))
        .await
        .unwrap();
    publisher.publish(&"before".into()).await.unwrap();

    // Paused for longer than the send budget and the QUIC idle timeout of a
    // remote peer together.
    signal(&worker.0, "STOP");
    let paused = publisher.clone();
    let sending = tokio::spawn(async move { paused.publish(&"paused".into()).await });
    tokio::time::sleep(Duration::from_secs(6)).await;
    signal(&worker.0, "CONT");
    tokio::time::timeout(Duration::from_secs(10), sending)
        .await
        .expect("the delivery completes once the reader runs again")
        .unwrap()
        .unwrap();
    publisher.publish(&"after".into()).await.unwrap();
    assert!(!writer.shutdown_token().is_cancelled());

    // Losing the process of a reliable node ends the writer.
    worker.0.kill().unwrap();
    worker.0.wait().unwrap();
    // Linux reports the exit of a process on this machine. Elsewhere the
    // writer hears nothing from the reader for a lease.
    let notice = if cfg!(target_os = "linux") {
        Duration::from_secs(5)
    } else {
        mt_sea::Timing::default().peer_lease() + Duration::from_secs(5)
    };
    tokio::time::timeout(notice, writer.shutdown_token().cancelled())
        .await
        .expect("the writer notices the killed reader process");
    assert!(publisher.publish(&"gone".into()).await.is_err());
}
