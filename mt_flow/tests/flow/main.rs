//! Flow integration tests, in one binary so it links once.

mod coordinator_process;
mod transfer;

use std::process::{Child, Command, Stdio};
use std::time::Duration;

/// Local-only Minot uses one fixed endpoint, so these must not overlap.
pub(crate) static COORDINATOR_PORT: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

pub(crate) struct Coordinator {
    pub(crate) child: Child,
}

impl Coordinator {
    pub(crate) async fn start() -> Option<Self> {
        let binary = coordinator_binary()?;
        let child = Command::new(binary)
            .arg("coordinator")
            .arg("--local-only")
            .env("RUST_LOG", "off")
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .ok()?;
        let coordinator = Self { child };
        if !wait_until(
            Duration::from_secs(30),
            mt_sea::network::local_router_is_running,
        )
        .await
        {
            return None;
        }
        Some(coordinator)
    }

    pub(crate) async fn kill(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
        wait_until(Duration::from_secs(30), || {
            !mt_sea::network::local_router_is_running()
        })
        .await;
    }
}

impl Drop for Coordinator {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn coordinator_binary() -> Option<std::path::PathBuf> {
    let mut dir = std::env::current_exe().ok()?;
    dir.pop();
    if dir.ends_with("deps") {
        dir.pop();
    }
    let candidate = dir.join("minot");
    candidate.is_file().then_some(candidate)
}

pub(crate) async fn wait_until(limit: Duration, mut condition: impl FnMut() -> bool) -> bool {
    let deadline = tokio::time::Instant::now() + limit;
    while tokio::time::Instant::now() < deadline {
        if condition() {
            return true;
        }
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
    condition()
}
