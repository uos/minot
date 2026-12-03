//! Pub/sub integration tests, in one binary so it links once. Tests that
//! change the process environment, or start processes on ports they pick,
//! live in binaries of their own.

#[cfg(feature = "shm")]
mod peer;
mod quic;
