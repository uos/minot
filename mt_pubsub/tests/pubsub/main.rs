//! Pub/sub integration tests, in one binary so it links once. Tests that
//! change the process environment live in binaries of their own.

mod auto_start;
#[cfg(feature = "shm")]
mod peer;
mod peer_startup;
mod quic;
mod quic_process;
