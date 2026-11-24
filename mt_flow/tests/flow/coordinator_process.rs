//! A coordinator in another process on this machine is there as long as its
//! process is: a paused one keeps its nodes, a killed one ends them.
#![cfg(unix)]

use std::process::{Child, Command};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use mt_pubsub::{CoordMode, Node, NodeConfig, Qos};

use crate::{COORDINATOR_PORT, Coordinator, wait_until};

fn signal(child: &Child, name: &str) {
    let status = Command::new("kill")
        .args([&format!("-{name}"), &child.id().to_string()])
        .status()
        .unwrap();
    assert!(status.success());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_paused_coordinator_process_keeps_its_nodes_and_a_killed_one_ends_them() {
    let _guard = COORDINATOR_PORT.lock().await;
    mt_sea::network::set_local_only(true);
    let Some(mut coordinator) = Coordinator::start().await else {
        eprintln!("skipping: the `minot` binary was not built or did not start");
        return;
    };
    let name = format!(
        "paused_coordinator_{}_{}",
        std::process::id(),
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    );
    // Reliable nodes do not reconnect, so losing the coordinator ends them.
    let node = Node::create(
        NodeConfig::new(name)
            .mode(Qos::Reliable)
            .coord_mode(CoordMode::External),
    )
    .await
    .expect("the node registers with the coordinator");
    let connection = node.connection();
    assert!(
        wait_until(Duration::from_secs(10), || connection.is_link_proven()).await,
        "the coordinator never answered"
    );

    // Paused for longer than the disconnect and registration timeouts of a
    // remote coordinator.
    signal(&coordinator.child, "STOP");
    tokio::time::sleep(Duration::from_secs(3)).await;
    signal(&coordinator.child, "CONT");
    tokio::time::sleep(Duration::from_secs(2)).await;
    assert!(!node.shutdown_token().is_cancelled());
    assert!(connection.is_connected());

    coordinator.kill().await;
    tokio::time::timeout(Duration::from_secs(5), node.shutdown_token().cancelled())
        .await
        .expect("the node notices the killed coordinator process");
}
