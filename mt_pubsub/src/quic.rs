//! Peer transport on QUIC (quinn), without Zenoh.
//!
//! Every node owns one UDP socket and keeps one QUIC connection to every other
//! node (full mesh). Per connection:
//!
//! * the first unidirectional stream of each side is its control stream: hello,
//!   known peers (gossip), and the writers and readers it declares. A closed
//!   connection withdraws everything its node declared.
//! * BestEffort samples travel as QUIC datagrams when they fit, otherwise on
//!   one unidirectional stream per sample.
//! * TryReliable and Reliable samples travel in order on one bidirectional
//!   stream per publisher; Reliable samples are acknowledged after enqueue.
//!
//! * Samples of 16 KiB and more reach subscribers on the same host through
//!   shared memory instead (`quic_shm.rs`): best-effort ones entirely, ordered
//!   ones with a token on the publisher's stream in place of the payload, so
//!   order and acknowledgements stay with QUIC.
//!
//! Connections are plain by default. With encryption on they are encrypted
//! but not authenticated: certificates are self-signed and never verified.
use super::NodeConfig;
use crate::peer::{
    ArchivedWireSample, Departures, Outgoing, SharedBuffer, aligned, enqueue, qos_code, topic_key,
    without_deadline,
};
use crate::quic_shm as shm;
use crate::quic_stream::{self as stream, QuicStats, Sample, SamplePolicy, SampleStreams, bump};
use crate::transfer;
use anyhow::{Context, Result, anyhow, bail, ensure};
use bytes::{BufMut, Bytes, BytesMut};
use mt_sea::{ArchivedMessage, Qos, Reliability, Sendable};
use rkyv::util::AlignedVec;
use std::{
    collections::{HashMap, HashSet},
    hash::{BuildHasher, Hasher},
    marker::PhantomData,
    net::{Ipv4Addr, SocketAddr, SocketAddrV4},
    sync::{
        Arc, Mutex,
        atomic::{AtomicU64, Ordering},
    },
    time::Duration,
};
use tokio::sync::{mpsc, oneshot};
use tokio_util::sync::CancellationToken;

const ALPN: &[u8] = b"minot-pubsub/1";
const BEACON_MAGIC: &[u8; 4] = b"MNQ1";
/// Not the Zenoh scouting group, so both transports can share a network.
const BEACON_GROUP: Ipv4Addr = Ipv4Addr::new(224, 0, 0, 225);
const BEACON_INTERVAL: Duration = Duration::from_secs(1);
/// Buffer between the connection tasks and a subscriber's own queue.
const SINK_DEPTH: usize = 64;
const MAX_SAMPLE: usize = 1 << 30;
const DATAGRAM_SEND_BUFFER: usize = 1 << 20;
/// How long a node that shuts down waits for its queued datagrams to leave.
const DATAGRAM_FLUSH: Duration = Duration::from_millis(100);

/// Keep-alives and pings go out this many times per lease.
const KEEP_ALIVES_PER_LEASE: u32 = 4;
fn key_hash(key: &str) -> u64 {
    key.bytes().fold(0xcbf2_9ce4_8422_2325, |hash, byte| {
        (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
    })
}
/// The `host:port` of an endpoint such as `quic/10.0.0.2:7447` or
/// `quic/robot.local:7447`. The protocol prefix is ignored.
fn endpoint_address(endpoint: &str) -> Result<&str> {
    let address = endpoint.rsplit('/').next().unwrap_or(endpoint);
    let valid = address.parse::<SocketAddr>().is_ok()
        || address
            .rsplit_once(':')
            .is_some_and(|(host, port)| !host.is_empty() && port.parse::<u16>().is_ok());
    ensure!(valid, "invalid QUIC endpoint '{endpoint}'");
    Ok(address)
}
/// Resolve an endpoint. Of several addresses, the first of the family the
/// endpoint socket uses (`ipv4`) is taken.
async fn resolve(endpoint: &str, ipv4: bool) -> Result<SocketAddr> {
    let address = endpoint_address(endpoint)?;
    let mut found: Vec<_> = tokio::net::lookup_host(address)
        .await
        .with_context(|| format!("cannot resolve QUIC endpoint '{endpoint}'"))?
        .collect();
    found.sort_by_key(|address| address.is_ipv4() != ipv4);
    found
        .into_iter()
        .next()
        .with_context(|| format!("QUIC endpoint '{endpoint}' resolves to no address"))
}

#[derive(rkyv::Archive, rkyv::Serialize, rkyv::Deserialize, Debug, Clone)]
enum Control {
    Hello {
        id: u64,
        domain: u16,
        mode: u8,
        peers: Vec<(u64, String)>,
        /// Shared memory socket of the node, empty without one.
        shm: String,
        /// Where the node runs, which decides how its liveness is watched.
        presence: mt_sea::presence::Presence,
    },
    Peers(Vec<(u64, String)>),
    Declare {
        endpoint: String,
        reader: bool,
        key: String,
        qos: u8,
    },
    Undeclare(String),
    Torpedo(String),
    /// Sent to a remote peer [`KEEP_ALIVES_PER_LEASE`] times per lease, so
    /// silence means the peer or the link is gone.
    Ping,
    /// The node shuts down on purpose. A sample of the peer that it leaves
    /// unanswered from now on is served. The peer records that and then
    /// closes the connection, which the leaving node waits for.
    Leaving,
}
async fn write_control(stream: &mut quinn::SendStream, control: &Control) -> Result<()> {
    let bytes = rkyv::to_bytes::<rkyv::rancor::Error>(control)?;
    stream
        .write_all(&(bytes.len() as u32).to_le_bytes())
        .await?;
    stream.write_all(&bytes).await?;
    Ok(())
}
async fn read_control(stream: &mut quinn::RecvStream) -> Result<Control> {
    let mut len = [0u8; 4];
    stream.read_exact(&mut len).await?;
    let len = u32::from_le_bytes(len) as usize;
    ensure!(len <= 1 << 20, "oversized control frame");
    let mut bytes = vec![0u8; len];
    stream.read_exact(&mut bytes).await?;
    Ok(rkyv::from_bytes::<Control, rkyv::rancor::Error>(&aligned(
        len,
        [bytes.as_slice()],
    ))?)
}

#[derive(Debug)]
struct NoVerify(Arc<rustls::crypto::CryptoProvider>);
impl rustls::client::danger::ServerCertVerifier for NoVerify {
    fn verify_server_cert(
        &self,
        _: &rustls::pki_types::CertificateDer<'_>,
        _: &[rustls::pki_types::CertificateDer<'_>],
        _: &rustls::pki_types::ServerName<'_>,
        _: &[u8],
        _: rustls::pki_types::UnixTime,
    ) -> Result<rustls::client::danger::ServerCertVerified, rustls::Error> {
        Ok(rustls::client::danger::ServerCertVerified::assertion())
    }
    fn verify_tls12_signature(
        &self,
        message: &[u8],
        cert: &rustls::pki_types::CertificateDer<'_>,
        dss: &rustls::DigitallySignedStruct,
    ) -> Result<rustls::client::danger::HandshakeSignatureValid, rustls::Error> {
        rustls::crypto::verify_tls12_signature(
            message,
            cert,
            dss,
            &self.0.signature_verification_algorithms,
        )
    }
    fn verify_tls13_signature(
        &self,
        message: &[u8],
        cert: &rustls::pki_types::CertificateDer<'_>,
        dss: &rustls::DigitallySignedStruct,
    ) -> Result<rustls::client::danger::HandshakeSignatureValid, rustls::Error> {
        rustls::crypto::verify_tls13_signature(
            message,
            cert,
            dss,
            &self.0.signature_verification_algorithms,
        )
    }
    fn supported_verify_schemes(&self) -> Vec<rustls::SignatureScheme> {
        self.0.signature_verification_algorithms.supported_schemes()
    }
}

/// `initial_window`: see [`NodeConfig::quic_initial_window`]. `lease`: see
/// [`mt_sea::Timing::peer_lease_ms`].
pub(crate) fn transport_config(
    initial_window: Option<u64>,
    lease: Duration,
) -> Result<quinn::TransportConfig> {
    let mut transport = quinn::TransportConfig::default();
    // QUIC's own idle timeout cannot tell a paused node on this machine from
    // a dead one. `watch_liveness` decides per connection instead. The
    // keep-alives hold NAT mappings open.
    transport
        .max_idle_timeout(None)
        .keep_alive_interval(Some(lease / KEEP_ALIVES_PER_LEASE))
        .max_concurrent_uni_streams(1024u32.into())
        .max_concurrent_bidi_streams(1024u32.into())
        .stream_receive_window((8u32 << 20).into())
        .send_window(32 << 20)
        .datagram_receive_buffer_size(Some(4 << 20))
        .datagram_send_buffer_size(DATAGRAM_SEND_BUFFER);
    // A publisher sends its next large sample once the last one is
    // acknowledged. Peers are asked to acknowledge within 1 ms instead of
    // holding the ACK of a last packet for their delayed-ACK timer.
    let mut acks = quinn::AckFrequencyConfig::default();
    acks.max_ack_delay(Some(Duration::from_millis(1)));
    transport.ack_frequency_config(Some(acks));
    if let Some(window) = initial_window {
        let mut cubic = quinn::congestion::CubicConfig::default();
        cubic.initial_window(window);
        transport.congestion_controller_factory(Arc::new(cubic));
    }
    Ok(transport)
}
pub(crate) fn quic_configs(
    encrypt: bool,
    initial_window: Option<u64>,
    lease: Duration,
) -> Result<(quinn::ServerConfig, quinn::ClientConfig)> {
    let transport = Arc::new(transport_config(initial_window, lease)?);

    let (mut server, mut client) = if encrypt {
        tls_configs()?
    } else {
        (
            crate::quic_plain::server_config(),
            crate::quic_plain::client_config(),
        )
    };
    server.transport_config(transport.clone());
    client.transport_config(transport);
    Ok((server, client))
}

/// TLS 1.3 with a certificate made up on the spot and accepted unchecked:
/// encrypted against listeners, but any node may join.
fn tls_configs() -> Result<(quinn::ServerConfig, quinn::ClientConfig)> {
    let provider = Arc::new(rustls::crypto::ring::default_provider());
    let rcgen::CertifiedKey { cert, signing_key } =
        rcgen::generate_simple_self_signed(vec!["minot".to_owned()])?;
    let key = rustls::pki_types::PrivatePkcs8KeyDer::from(signing_key.serialize_der());
    let mut server = rustls::ServerConfig::builder_with_provider(provider.clone())
        .with_protocol_versions(&[&rustls::version::TLS13])?
        .with_no_client_auth()
        .with_single_cert(vec![cert.der().clone()], key.into())?;
    server.alpn_protocols = vec![ALPN.to_vec()];
    let mut client = rustls::ClientConfig::builder_with_provider(provider.clone())
        .with_protocol_versions(&[&rustls::version::TLS13])?
        .dangerous()
        .with_custom_certificate_verifier(Arc::new(NoVerify(provider)))
        .with_no_client_auth();
    client.alpn_protocols = vec![ALPN.to_vec()];

    let server = quinn::ServerConfig::with_crypto(Arc::new(
        quinn::crypto::rustls::QuicServerConfig::try_from(server)?,
    ));
    let client = quinn::ClientConfig::new(Arc::new(
        quinn::crypto::rustls::QuicClientConfig::try_from(client)?,
    ));
    Ok((server, client))
}

#[derive(Debug, Clone)]
struct Decl {
    reader: bool,
    key: String,
    qos: u8,
}
#[derive(Debug)]
struct Peer {
    conn: quinn::Connection,
    /// Node that opened the connection; decides which of two duplicates stays.
    dialer: u64,
    mode: u8,
    control: mpsc::UnboundedSender<Control>,
    decls: HashMap<String, Decl>,
    /// Declarations kept from the connection this one replaced. The peer
    /// declares everything again on a new connection, and then sends its
    /// peers. One it did not declare again by then is gone.
    provisional: HashSet<String>,
    /// Set for a peer on this host.
    shm: Option<Arc<shm::Link>>,
}
#[derive(Debug)]
enum Incoming {
    Sample {
        bytes: Bytes,
        ack: Option<oneshot::Sender<bool>>,
    },
    /// A writer of the topic is gone. Its last sequence number is forgotten.
    Left(String),
}
#[derive(Debug)]
struct Sink {
    id: String,
    reliable: bool,
    tx: mpsc::Sender<Incoming>,
}
type Retained = Arc<Mutex<Option<Bytes>>>;
/// A peer with a subscriber.
#[derive(Debug)]
struct Reader {
    peer: u64,
    conn: quinn::Connection,
    link: Option<Arc<shm::Link>>,
    /// One of its subscribers expects reliable delivery. Every publisher
    /// serves a peer with only BestEffort subscribers best effort.
    reliable: bool,
}
/// In the length field of an ordered sample: a shared memory token follows
/// instead of the payload.
const SHARED: u32 = u32::MAX;
#[derive(Debug, Default)]
struct State {
    peers: HashMap<u64, Peer>,
    dialing: HashSet<SocketAddr>,
    /// Addresses that turned out to reach this node itself.
    myself: HashSet<SocketAddr>,
    /// Nodes this one waits for to dial it, see [`Inner::learn`].
    awaited: HashSet<u64>,
    /// Writers and readers of this node, by endpoint identifier.
    decls: HashMap<String, Decl>,
    /// Declarations of peers that closed their connection as a duplicate,
    /// for the connection that replaces it.
    superseded: HashMap<u64, HashMap<String, Decl>>,
    /// Subscribers of this node, by topic key hash.
    sinks: HashMap<u64, Vec<Sink>>,
    /// Last sample of every transient-local writer of this node.
    retained: HashMap<String, (String, Retained)>,
}
/// A BestEffort writer ends the reliable subscribers of its topic on this
/// node, wherever the writer runs.
fn refuse_best_effort(state: &mut State, key: &str) {
    if let Some(sinks) = state.sinks.get_mut(&key_hash(key))
        && sinks.iter().any(|sink| sink.reliable)
    {
        log::warn!("BestEffort publisher cannot satisfy a reliable subscriber");
        sinks.retain(|sink| !sink.reliable);
    }
}
/// Tell the local subscribers of an undeclared writer that it is gone.
fn forget(state: &State, endpoint: &str, decl: &Decl) {
    if decl.reader {
        return;
    }
    for sink in state.sinks.get(&key_hash(&decl.key)).into_iter().flatten() {
        let _ = sink.tx.try_send(Incoming::Left(endpoint.to_owned()));
    }
}

#[derive(Debug)]
struct Inner {
    id: u64,
    domain: u16,
    mode: u8,
    timeout: Duration,
    /// See [`mt_sea::Timing::peer_lease_ms`].
    lease: Duration,
    samples: SamplePolicy,
    counters: Arc<stream::Counters>,
    /// Traffic of the connections that are closed by now.
    closed: Mutex<Traffic>,
    endpoint: quinn::Endpoint,
    shutdown: CancellationToken,
    state: Mutex<State>,
    next: AtomicU64,
    shm: Option<Arc<shm::Hub>>,
    /// The tasks that serve or dial a connection.
    connections: tokio_util::task::TaskTracker,
    /// Cancelled once the node has closed, see [`QuicNode::close`].
    finished: CancellationToken,
    /// Cancelled by [`QuicNode::close`] before the shutdown.
    closing: CancellationToken,
    /// Peers that announced they shut down, see [`Control::Leaving`].
    departures: Arc<Departures<u64>>,
}

/// UDP traffic and packet counts of peer connections.
#[derive(Debug, Default, Clone, Copy)]
struct Traffic {
    tx_bytes: u64,
    rx_bytes: u64,
    sent_packets: u64,
    lost_packets: u64,
}
impl Traffic {
    fn add(&mut self, conn: &quinn::Connection) {
        let stats = conn.stats();
        self.tx_bytes += stats.udp_tx.bytes;
        self.rx_bytes += stats.udp_rx.bytes;
        self.sent_packets += stats.path.sent_packets;
        self.lost_packets += stats.path.lost_packets;
    }
}

/// Writer and sequence number of a serialized sample, for the trace.
fn envelope(bytes: &[u8]) -> Option<(String, u64)> {
    let mut copy = AlignedVec::<16>::new();
    copy.extend_from_slice(bytes);
    let sample = rkyv::access::<ArchivedWireSample, rkyv::rancor::Error>(&copy).ok()?;
    Some((sample.writer.to_string(), sample.sequence.to_native()))
}

impl Inner {
    fn stats(&self) -> QuicStats {
        let mut traffic = *self.closed.lock().unwrap();
        for peer in self.state.lock().unwrap().peers.values() {
            traffic.add(&peer.conn);
        }
        QuicStats {
            udp_tx_bytes: traffic.tx_bytes,
            udp_rx_bytes: traffic.rx_bytes,
            sent_packets: traffic.sent_packets,
            lost_packets: traffic.lost_packets,
            ..self.counters.snapshot()
        }
    }
    fn identifier(&self) -> String {
        format!(
            "{:016x}_{}",
            self.id,
            self.next.fetch_add(1, Ordering::Relaxed)
        )
    }
    fn declare(&self, endpoint: &str, decl: Decl) {
        let mut state = self.state.lock().unwrap();
        for peer in state.peers.values() {
            let _ = peer.control.send(Control::Declare {
                endpoint: endpoint.to_owned(),
                reader: decl.reader,
                key: decl.key.clone(),
                qos: decl.qos,
            });
        }
        if !decl.reader && decl.qos == 0 {
            refuse_best_effort(&mut state, &decl.key);
        }
        state.decls.insert(endpoint.to_owned(), decl);
    }
    /// Withdraw a subscriber of this node.
    fn remove_reader(&self, reader: &str, hash: u64) {
        self.undeclare(reader);
        let mut state = self.state.lock().unwrap();
        if let Some(sinks) = state.sinks.get_mut(&hash) {
            sinks.retain(|sink| sink.id != reader);
        }
    }
    /// Withdraw a writer or reader of this node. A node that fails keeps
    /// them declared until its connections close, so its peers see its
    /// reliable subscribers crash.
    fn undeclare(&self, endpoint: &str) {
        let mut state = self.state.lock().unwrap();
        state.retained.remove(endpoint);
        if let Some(decl) = state.decls.remove(endpoint) {
            if !self.failing() {
                for peer in state.peers.values() {
                    let _ = peer.control.send(Control::Undeclare(endpoint.to_owned()));
                }
            }
            forget(&state, endpoint, &decl);
        }
    }
    /// Whether the node shuts down without [`QuicNode::close`].
    fn failing(&self) -> bool {
        self.shutdown.is_cancelled() && !self.closing.is_cancelled()
    }
    /// Endpoints declared by this node and by connected peers.
    fn count(&self, key: &str, reader: bool, qos: Option<u8>) -> usize {
        let state = self.state.lock().unwrap();
        let matches = |decl: &&Decl| {
            decl.reader == reader && decl.key == key && qos.is_none_or(|qos| decl.qos == qos)
        };
        state.decls.values().filter(matches).count()
            + state
                .peers
                .values()
                .map(|peer| peer.decls.values().filter(matches).count())
                .sum::<usize>()
    }
    /// Connected peers with a subscriber for `key`.
    fn readers(&self, key: &str) -> Vec<Reader> {
        let state = self.state.lock().unwrap();
        state
            .peers
            .iter()
            .filter(|(_, peer)| peer.decls.values().any(|d| d.reader && d.key == key))
            .map(|(id, peer)| Reader {
                peer: *id,
                conn: peer.conn.clone(),
                link: peer.shm.clone(),
                reliable: peer
                    .decls
                    .values()
                    .any(|d| d.reader && d.key == key && d.qos != 0),
            })
            .collect()
    }
    /// Local subscribers, and whether each expects reliable delivery.
    fn sinks(&self, hash: u64) -> Vec<(mpsc::Sender<Incoming>, bool)> {
        let state = self.state.lock().unwrap();
        state
            .sinks
            .get(&hash)
            .map(|sinks| {
                sinks
                    .iter()
                    .filter(|sink| !sink.tx.is_closed())
                    .map(|sink| (sink.tx.clone(), sink.reliable))
                    .collect()
            })
            .unwrap_or_default()
    }
    fn deliver_lossy(&self, hash: u64, bytes: &Bytes) {
        for (sink, _) in self.sinks(hash) {
            let _ = sink.try_send(Incoming::Sample {
                bytes: bytes.clone(),
                ack: None,
            });
        }
    }
    /// A datagram: topic hash, then the sample.
    fn deliver_datagram(&self, bytes: &Bytes) {
        if bytes.len() > 8 {
            transfer::network_received(bytes.len() - 8);
            let hash = u64::from_le_bytes(bytes[..8].try_into().unwrap());
            self.deliver_lossy(hash, &bytes.slice(8..));
        }
    }
    /// Hand a sample to every local subscriber in order. With `ack`, wait until
    /// each has enqueued it. A subscriber that was closed meanwhile counts as
    /// served. BestEffort subscribers are served best effort, and nobody
    /// waits for them.
    async fn deliver_ordered(&self, hash: u64, bytes: &Bytes, ack: bool) -> bool {
        let mut pending = Vec::new();
        let mut accepted = true;
        for (sink, reliable) in self.sinks(hash) {
            if !reliable {
                let _ = sink.try_send(Incoming::Sample {
                    bytes: bytes.clone(),
                    ack: None,
                });
                continue;
            }
            let (tx, rx) = oneshot::channel();
            let incoming = Incoming::Sample {
                bytes: bytes.clone(),
                ack: ack.then_some(tx),
            };
            match sink.send(incoming).await {
                Ok(()) if ack => pending.push(rx),
                Ok(()) => {}
                Err(_) => {}
            }
        }
        for reply in pending {
            accepted &= reply.await.unwrap_or(true);
        }
        accepted
    }
    async fn fail(&self, message: &str) {
        {
            let state = self.state.lock().unwrap();
            for peer in state.peers.values() {
                let _ = peer.control.send(Control::Torpedo(message.to_owned()));
            }
        }
        // Closing the endpoint discards unsent stream data.
        tokio::time::sleep(Duration::from_millis(50)).await;
        self.shutdown.cancel();
    }

    /// Whether `address` needs no dial: connected, being dialed, or this node.
    fn connected(&self, address: SocketAddr) -> bool {
        let state = self.state.lock().unwrap();
        state.dialing.contains(&address)
            || state.myself.contains(&address)
            || state
                .peers
                .values()
                .any(|peer| peer.conn.remote_address() == address)
    }
    /// One socket serves both directions, so the address a peer is seen at is
    /// also the address it can be dialed at.
    fn learn(self: &Arc<Self>, id: u64, address: SocketAddr) {
        let mut state = self.state.lock().unwrap();
        if id == self.id || state.peers.contains_key(&id) {
            return;
        }
        // The lower identifier dials, so two nodes that learn of each other at
        // the same time open one connection.
        if self.id < id {
            drop(state);
            self.dial(address);
            return;
        }
        // The other node dials. If it has not connected after the idle
        // timeout, as when the address it learned does not reach this node,
        // this one dials. If both connect, one connection stays.
        if !state.awaited.insert(id) {
            return;
        }
        drop(state);
        let node = Arc::clone(self);
        tokio::spawn(async move {
            tokio::select! {
                _ = node.shutdown.cancelled() => return,
                _ = tokio::time::sleep(node.lease) => {}
            }
            let missing = {
                let mut state = node.state.lock().unwrap();
                state.awaited.remove(&id);
                !state.peers.contains_key(&id)
            };
            if missing {
                node.dial(address);
            }
        });
    }
    fn dial(self: &Arc<Self>, address: SocketAddr) {
        if self.shutdown.is_cancelled() || !self.state.lock().unwrap().dialing.insert(address) {
            return;
        }
        let node = Arc::clone(self);
        self.connections.spawn(async move {
            let attempt = async {
                let connecting = node.endpoint.connect(address, "minot")?;
                anyhow::Ok(
                    tokio::time::timeout(node.lease, connecting)
                        .await
                        .context("handshake timed out")??,
                )
            };
            // A dial still going when the node shuts down has no peer to say
            // goodbye to.
            let result = tokio::select! {
                _ = node.shutdown.cancelled() => Err(anyhow!("node shut down")),
                result = attempt => result,
            };
            match result {
                Ok(conn) => {
                    // Still marked as dialing until the peer is registered.
                    let served = node.serve(conn, true, Some(address)).await;
                    if let Err(error) = served {
                        log::debug!("QUIC connection to {address} ended: {error:#}");
                    }
                }
                Err(error) => {
                    node.state.lock().unwrap().dialing.remove(&address);
                    log::debug!("QUIC dial {address} failed: {error:#}");
                }
            }
        });
    }

    async fn serve(
        self: &Arc<Self>,
        conn: quinn::Connection,
        dialed: bool,
        dialing: Option<SocketAddr>,
    ) -> Result<()> {
        let greeting = tokio::select! {
            _ = self.shutdown.cancelled() => Err(anyhow!("node shut down")),
            greeting = self.greet(&conn) => greeting,
        };
        if let Some(address) = dialing {
            self.state.lock().unwrap().dialing.remove(&address);
        }
        let (mut control_tx, mut control_rx, remote, mode, peers, shm, presence) = match greeting {
            Ok(greeting) => greeting,
            Err(error) => {
                conn.close(1u32.into(), b"handshake");
                return Err(error);
            }
        };
        let dialer = if dialed { self.id } else { remote };
        let (queue, mut queued) = mpsc::unbounded_channel();
        let pings = queue.clone();
        let goodbye = queue.clone();
        {
            let mut state = self.state.lock().unwrap();
            if let Some(old) = state.peers.get(&remote) {
                // Both nodes apply the same rule, so they keep the same one.
                // Equal dialers mean a redial: the dialer has given up on the
                // old connection.
                if old.dialer < dialer && old.conn.close_reason().is_none() {
                    conn.close(1u32.into(), b"duplicate");
                    return Ok(());
                }
                old.conn.close(1u32.into(), b"duplicate");
            }
            // Samples keep reaching the peer's readers while it declares
            // them again on this connection.
            let carried = match state.peers.get(&remote) {
                Some(old) => old.decls.clone(),
                None => state.superseded.remove(&remote).unwrap_or_default(),
            };
            state.superseded.remove(&remote);
            for (endpoint, decl) in &state.decls {
                let _ = queue.send(Control::Declare {
                    endpoint: endpoint.clone(),
                    reader: decl.reader,
                    key: decl.key.clone(),
                    qos: decl.qos,
                });
            }
            let news = vec![(remote, conn.remote_address().to_string())];
            let mut known = Vec::new();
            for (id, peer) in &state.peers {
                if *id != remote {
                    let _ = peer.control.send(Control::Peers(news.clone()));
                    known.push((*id, peer.conn.remote_address().to_string()));
                }
            }
            // The hello listed the peers known before it was sent. A node that
            // registered since would otherwise stay unknown to this one, and
            // only the lower identifier of a pair dials.
            let _ = queue.send(Control::Peers(known));
            state.peers.insert(
                remote,
                Peer {
                    conn: conn.clone(),
                    dialer,
                    mode,
                    control: queue,
                    provisional: carried.keys().cloned().collect(),
                    decls: carried,
                    shm: None,
                },
            );
        }
        let relation = mt_sea::presence::Presence::relation_to(Some(&presence));
        log::debug!(
            "QUIC peer {remote:016x} connected at {}, watched by {relation:?}",
            conn.remote_address()
        );
        // Every control message from the peer counts as hearing from it.
        let heard = Arc::new(tokio::sync::Notify::new());
        watch_liveness(
            conn.clone(),
            relation,
            pings,
            Arc::clone(&heard),
            self.lease,
        );
        self.learn_all(peers, conn.remote_address());
        if self.shm.is_some() {
            // Not awaited before the peer is registered: until then the
            // connection counts as missing and would be dialed again.
            let (node, conn) = (Arc::clone(self), conn.clone());
            tokio::spawn(async move {
                let link = shm::Link::connect(&shm, node.id).await;
                let mut state = node.state.lock().unwrap();
                if let Some(peer) = state.peers.get_mut(&remote)
                    && peer.conn.stable_id() == conn.stable_id()
                {
                    peer.shm = link;
                }
            });
        }

        let writer = conn.clone();
        tokio::spawn(async move {
            while let Some(control) = queued.recv().await {
                if write_control(&mut control_tx, &control).await.is_err() {
                    close(&writer, 1, b"control");
                    break;
                }
            }
        });
        let node = Arc::clone(self);
        let reader = conn.clone();
        tokio::spawn(async move {
            while let Ok(control) = read_control(&mut control_rx).await {
                heard.notify_one();
                node.on_control(remote, &reader, control);
            }
            close(&reader, 1, b"control");
        });

        loop {
            tokio::select! {
                _ = self.shutdown.cancelled() => break,
                _ = conn.closed() => break,
                datagram = conn.read_datagram() => {
                    let Ok(bytes) = datagram else { break; };
                    self.deliver_datagram(&bytes);
                }
                stream = conn.accept_uni() => {
                    let Ok(mut stream) = stream else { break; };
                    let node = Arc::clone(self);
                    tokio::spawn(async move {
                        let accepted = stream::unix_ns();
                        let Ok(bytes) = stream.read_to_end(8 + MAX_SAMPLE).await else {
                            bump(&node.counters.incomplete);
                            stream::trace_line(format_args!(
                                "{{\"ev\":\"rx\",\"peer\":\"{remote:016x}\",\"accepted\":{accepted},\
                                 \"end\":{},\"outcome\":\"incomplete\"}}",
                                stream::unix_ns(),
                            ));
                            return;
                        };
                        let read = stream::unix_ns();
                        bump(&node.counters.received);
                        node.counters.received_bytes.fetch_add(bytes.len() as u64, Ordering::Relaxed);
                        transfer::network_received(bytes.len().saturating_sub(8));
                        if bytes.len() > 8 {
                            let hash = u64::from_le_bytes(bytes[..8].try_into().unwrap());
                            if stream::trace().is_some() {
                                let (writer, sequence) = envelope(&bytes[8..]).unwrap_or_default();
                                stream::trace_line(format_args!(
                                    "{{\"ev\":\"rx\",\"peer\":\"{remote:016x}\",\"topic\":\"{hash:016x}\",\
                                     \"writer\":\"{writer}\",\"seq\":{sequence},\"bytes\":{},\
                                     \"accepted\":{accepted},\"end\":{read},\"outcome\":\"received\"}}",
                                    bytes.len() - 8,
                                ));
                            }
                            node.deliver_lossy(hash, &Bytes::from(bytes).slice(8..));
                        }
                    });
                }
                stream = conn.accept_bi() => {
                    let Ok((send, recv)) = stream else { break; };
                    let node = Arc::clone(self);
                    tokio::spawn(async move { let _ = node.ordered(remote, send, recv).await; });
                }
            }
        }
        // A peer that shuts down right after publishing closes the connection
        // behind its last datagrams. They are still readable after the loop
        // above ended on the close.
        while let Some(Ok(bytes)) = now(conn.read_datagram()) {
            self.deliver_datagram(&bytes);
        }
        // A node closed on purpose tells the peer, which records it and
        // closes the connection. The peer so knows the node left on purpose
        // before the connection ends, even on a link that loses the close.
        // The node waits for that at most a lease.
        if self.closing.is_cancelled() && conn.close_reason().is_none() {
            flush_datagrams(std::slice::from_ref(&conn)).await;
            if goodbye.send(Control::Leaving).is_ok() {
                let _ = tokio::time::timeout(self.lease, conn.closed()).await;
            }
        }
        close(&conn, 0, b"");
        self.closed.lock().unwrap().add(&conn);
        let lost = {
            let mut state = self.state.lock().unwrap();
            match state.peers.get(&remote) {
                Some(peer) if peer.conn.stable_id() == conn.stable_id() => {
                    state.peers.remove(&remote)
                }
                _ => None,
            }
        };
        // A peer that closed this connection as a duplicate keeps another one
        // to this node, which registers once its handshake here is done.
        let superseded = matches!(
            conn.close_reason(),
            Some(quinn::ConnectionError::ApplicationClosed(close)) if &close.reason[..] == b"duplicate"
        );
        let lost = match lost {
            Some(peer) if superseded => {
                self.state
                    .lock()
                    .unwrap()
                    .superseded
                    .insert(remote, peer.decls);
                None
            }
            lost => lost,
        };
        if let Some(peer) = lost {
            log::debug!("QUIC peer {remote:016x} lost: {:?}", conn.close_reason());
            // A peer that leaves without a departure crashed. A subscriber of
            // it that expects reliable delivery fails this node's Reliable
            // publishers of the topic.
            let left = self.departures.gone(&remote);
            let crashed = !left && !self.shutdown.is_cancelled() && {
                let state = self.state.lock().unwrap();
                peer.decls.values().any(|theirs| {
                    theirs.reader
                        && theirs.qos != 0
                        && state
                            .decls
                            .values()
                            .any(|ours| !ours.reader && ours.qos == 1 && ours.key == theirs.key)
                })
            };
            if crashed {
                let message = format!("Reliable subscriber crashed: peer {remote:016x}");
                log::warn!("{message}");
                self.fail(&message).await;
            }
            if peer.mode == 1 && !self.shutdown.is_cancelled() {
                log::warn!("Reliable pub/sub peer disappeared: {remote:016x}");
                self.shutdown.cancel();
            }
        }
        Ok(())
    }
    /// Exchange hellos on the control streams.
    async fn greet(
        &self,
        conn: &quinn::Connection,
    ) -> Result<(
        quinn::SendStream,
        quinn::RecvStream,
        u64,
        u8,
        Vec<(u64, String)>,
        String,
        mt_sea::presence::Presence,
    )> {
        let exchange = async {
            let mut send = conn.open_uni().await?;
            let peers = {
                let state = self.state.lock().unwrap();
                state
                    .peers
                    .iter()
                    .map(|(id, peer)| (*id, peer.conn.remote_address().to_string()))
                    .collect()
            };
            let hello = Control::Hello {
                id: self.id,
                domain: self.domain,
                mode: self.mode,
                peers,
                shm: self.shm.as_ref().map(|hub| hub.path()).unwrap_or_default(),
                presence: mt_sea::presence::Presence::current(),
            };
            write_control(&mut send, &hello).await?;
            // Streams are accepted in the order the peer opened them.
            let mut recv = conn.accept_uni().await?;
            let Control::Hello {
                id,
                domain,
                mode,
                peers,
                shm,
                presence,
            } = read_control(&mut recv).await?
            else {
                bail!("peer did not start with a hello");
            };
            ensure!(domain == self.domain, "peer is in domain {domain}");
            if id == self.id {
                // As when a node's own address is among its bootstrap peers.
                let mut state = self.state.lock().unwrap();
                state.myself.insert(conn.remote_address());
                bail!("connected to self");
            }
            Ok((send, recv, id, mode, peers, shm, presence))
        };
        tokio::time::timeout(self.lease, exchange)
            .await
            .context("hello timed out")?
    }
    /// Learn the peers that the peer at `via` is connected to, at the
    /// addresses it sees them at.
    fn learn_all(self: &Arc<Self>, peers: Vec<(u64, String)>, via: SocketAddr) {
        for (id, address) in peers {
            let Ok(mut address) = address.parse::<SocketAddr>() else {
                continue;
            };
            // A node the peer reaches over loopback runs on the peer's host,
            // which this node reaches at the peer's address.
            if address.ip().is_loopback() && !via.ip().is_loopback() {
                address.set_ip(via.ip());
            }
            self.learn(id, address);
        }
    }
    fn on_control(self: &Arc<Self>, remote: u64, conn: &quinn::Connection, control: Control) {
        match control {
            Control::Hello { .. } | Control::Ping => {}
            Control::Leaving => {
                // Recorded before the connection closes, so a publisher that
                // sees the close sees the departure as well.
                self.departures.left(remote);
                close(conn, 0, b"leaving");
            }
            Control::Peers(peers) => {
                {
                    let mut state = self.state.lock().unwrap();
                    let stale: Vec<(String, Decl)> = match state.peers.get_mut(&remote) {
                        Some(peer) if peer.conn.stable_id() == conn.stable_id() => {
                            let provisional = std::mem::take(&mut peer.provisional);
                            provisional
                                .into_iter()
                                .filter_map(|endpoint| {
                                    peer.decls.remove(&endpoint).map(|decl| (endpoint, decl))
                                })
                                .collect()
                        }
                        _ => Vec::new(),
                    };
                    for (endpoint, decl) in &stale {
                        forget(&state, endpoint, decl);
                    }
                }
                self.learn_all(peers, conn.remote_address());
            }
            Control::Torpedo(message) => {
                log::warn!("pub/sub peer failed: {message}");
                self.shutdown.cancel();
            }
            Control::Undeclare(endpoint) => {
                let mut state = self.state.lock().unwrap();
                if let Some(peer) = state.peers.get_mut(&remote)
                    && peer.conn.stable_id() == conn.stable_id()
                    && let Some(decl) = peer.decls.remove(&endpoint)
                {
                    forget(&state, &endpoint, &decl);
                }
            }
            Control::Declare {
                endpoint,
                reader,
                key,
                qos,
            } => {
                let mut state = self.state.lock().unwrap();
                let Some(peer) = state.peers.get_mut(&remote) else {
                    return;
                };
                if peer.conn.stable_id() != conn.stable_id() {
                    return;
                }
                peer.provisional.remove(&endpoint);
                peer.decls.insert(
                    endpoint,
                    Decl {
                        reader,
                        key: key.clone(),
                        qos,
                    },
                );
                let hash = key_hash(&key);
                if reader {
                    // A late subscriber gets the retained samples pushed.
                    // Sequence numbers deduplicate overlap with live data.
                    for (retained_key, sample) in state.retained.values() {
                        if *retained_key != key {
                            continue;
                        }
                        if let Some(bytes) = sample.lock().unwrap().clone() {
                            let policy = SamplePolicy {
                                budget: self.timeout,
                                ..self.samples
                            };
                            SampleStreams::new(self.id, policy, Arc::clone(&self.counters))
                                .offer(Sample::new(conn.clone(), remote, hash, bytes, u64::MAX));
                        }
                    }
                } else if qos == 0 {
                    refuse_best_effort(&mut state, &key);
                }
            }
        }
    }
    /// Receive one publisher's ordered samples and acknowledge the reliable ones.
    async fn ordered(
        &self,
        remote: u64,
        mut send: quinn::SendStream,
        mut recv: quinn::RecvStream,
    ) -> Result<()> {
        loop {
            let mut header = [0u8; 13];
            recv.read_exact(&mut header).await?;
            let len = u32::from_le_bytes(header[..4].try_into().unwrap());
            let ack = header[4] == 1;
            let hash = u64::from_le_bytes(header[5..].try_into().unwrap());
            let bytes = if len == SHARED {
                let mut token = [0u8; 8];
                recv.read_exact(&mut token).await?;
                let token = u64::from_le_bytes(token);
                // Sent before its token, so normally here already.
                let hub = self.shm.as_ref().context("no shared memory")?;
                // A reliable sample waits for its data as long as the
                // connection lasts, like its publisher waits for the ack.
                hub.take(remote, token, hash, (!ack).then_some(self.timeout))
                    .await
                    .context("shared sample did not arrive")?
            } else {
                ensure!(len as usize <= MAX_SAMPLE, "oversized sample");
                let mut bytes = BytesMut::zeroed(len as usize);
                recv.read_exact(&mut bytes).await?;
                transfer::network_received(bytes.len());
                bytes.freeze()
            };
            let accepted = self.deliver_ordered(hash, &bytes, ack).await;
            // A failing node does not answer, so the sample counts as lost.
            ensure!(!self.failing(), "node fails");
            if ack {
                send.write_all(&[u8::from(accepted)]).await?;
            }
        }
    }

    async fn accept(self: Arc<Self>) {
        loop {
            tokio::select! {
                _ = self.shutdown.cancelled() => break,
                incoming = self.endpoint.accept() => {
                    let Some(incoming) = incoming else { break; };
                    let node = Arc::clone(&self);
                    self.connections.spawn(async move {
                        if let Ok(conn) = incoming.await {
                            let _ = node.serve(conn, false, None).await;
                        }
                    });
                }
            }
        }
        // Every peer has heard that this node leaves before the endpoint
        // closes.
        self.connections.close();
        self.connections.wait().await;
        self.endpoint.close(0u32.into(), b"shutdown");
        self.finished.cancel();
    }
    /// Keep a connection to every configured bootstrap peer. Host names are
    /// resolved on every attempt.
    async fn bootstrap(self: Arc<Self>, endpoints: Vec<String>) {
        let ipv4 = self.endpoint.local_addr().is_ok_and(|a| a.is_ipv4());
        let mut tick = tokio::time::interval(BEACON_INTERVAL);
        loop {
            tokio::select! {
                _ = self.shutdown.cancelled() => break,
                _ = tick.tick() => {
                    for endpoint in &endpoints {
                        match resolve(endpoint, ipv4).await {
                            Ok(address) if !self.connected(address) => self.dial(address),
                            Ok(_) => {}
                            Err(error) => log::debug!("{error:#}"),
                        }
                    }
                }
            }
        }
    }
    /// Announce this node by multicast and dial the nodes that announce
    /// themselves. A node that returns into range is found by its next beacon.
    async fn beacon(self: Arc<Self>, socket: tokio::net::UdpSocket, port: u16) {
        let group = SocketAddr::from((BEACON_GROUP, port));
        let mut packet = Vec::with_capacity(16);
        packet.extend_from_slice(BEACON_MAGIC);
        packet.extend_from_slice(&self.domain.to_le_bytes());
        packet.extend_from_slice(&self.id.to_le_bytes());
        let quic_port = self.endpoint.local_addr().map(|a| a.port()).unwrap_or(0);
        packet.extend_from_slice(&quic_port.to_le_bytes());
        let mut tick = tokio::time::interval(BEACON_INTERVAL);
        let mut buffer = [0u8; 64];
        loop {
            tokio::select! {
                _ = self.shutdown.cancelled() => break,
                _ = tick.tick() => { let _ = socket.send_to(&packet, group).await; }
                received = socket.recv_from(&mut buffer) => {
                    let Ok((len, source)) = received else { continue; };
                    let beacon = &buffer[..len];
                    if len != 16 || &beacon[..4] != BEACON_MAGIC {
                        continue;
                    }
                    let domain = u16::from_le_bytes(beacon[4..6].try_into().unwrap());
                    let id = u64::from_le_bytes(beacon[6..14].try_into().unwrap());
                    let port = u16::from_le_bytes(beacon[14..16].try_into().unwrap());
                    if domain == self.domain && id != self.id {
                        self.learn(id, SocketAddr::new(source.ip(), port));
                    }
                }
            }
        }
    }
}

fn beacon_socket(port: u16, local: bool) -> Result<tokio::net::UdpSocket> {
    use socket2::{Domain, Protocol, Socket, Type};
    let socket = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP))?;
    // Several nodes on one host all listen for beacons.
    socket.set_reuse_address(true)?;
    #[cfg(unix)]
    socket.set_reuse_port(true)?;
    socket.set_nonblocking(true)?;
    socket.bind(&SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, port).into())?;
    let interface = if local {
        Ipv4Addr::LOCALHOST
    } else {
        Ipv4Addr::UNSPECIFIED
    };
    socket.join_multicast_v4(&BEACON_GROUP, &interface)?;
    socket.set_multicast_loop_v4(true)?;
    if local {
        socket.set_multicast_if_v4(&interface)?;
    }
    Ok(tokio::net::UdpSocket::from_std(socket.into())?)
}

#[derive(Debug)]
pub struct QuicNode {
    pub(crate) mode: Qos,
    pub(crate) shutdown: CancellationToken,
    pub(crate) connection: Arc<mt_sea::ConnectionState>,
    inner: Arc<Inner>,
}
impl Drop for QuicNode {
    fn drop(&mut self) {
        self.shutdown.cancel();
    }
}
/// Socket buffer the QUIC endpoint asks for. With the system's default
/// buffer, the kernel dropped datagrams when many peers started at once. The
/// kernel caps the request at `net.core.rmem_max` and `wmem_max`.
const SOCKET_BUFFER: usize = 4 << 20;

fn endpoint_socket(listen: SocketAddr) -> Result<std::net::UdpSocket> {
    let socket = socket2::Socket::new(
        socket2::Domain::for_address(listen),
        socket2::Type::DGRAM,
        Some(socket2::Protocol::UDP),
    )?;
    if let Err(error) = socket.set_recv_buffer_size(SOCKET_BUFFER) {
        log::debug!("QUIC socket receive buffer: {error}");
    }
    if let Err(error) = socket.set_send_buffer_size(SOCKET_BUFFER) {
        log::debug!("QUIC socket send buffer: {error}");
    }
    socket.bind(&listen.into())?;
    Ok(socket.into())
}

impl QuicNode {
    pub(crate) fn stats(&self) -> QuicStats {
        self.inner.stats()
    }
    pub(crate) async fn create(config: &NodeConfig) -> Result<Arc<Self>> {
        config.node_options().timing.validate()?;
        let local = mt_sea::network::is_local_only();
        let listen = match &config.listen_endpoint {
            Some(endpoint) => resolve(endpoint, true).await?,
            None if local => SocketAddr::from((Ipv4Addr::LOCALHOST, 0)),
            None => SocketAddr::from((Ipv4Addr::UNSPECIFIED, 0)),
        };
        let lease = config.node_options().timing.peer_lease();
        let (server, client) = quic_configs(config.quic_encrypted(), config.quic_window(), lease)?;
        let socket = endpoint_socket(listen)
            .with_context(|| format!("cannot bind QUIC endpoint {listen}"))?;
        let runtime = quinn::default_runtime().context("no async runtime for QUIC")?;
        let mut endpoint = quinn::Endpoint::new(
            quinn::EndpointConfig::default(),
            Some(server),
            socket,
            runtime,
        )
        .with_context(|| format!("cannot start QUIC endpoint {listen}"))?;
        endpoint.set_default_client_config(client);

        let shutdown = CancellationToken::new();
        // Unique per node: the standard library seeds every hasher randomly.
        // `MINOT_QUIC_ID` fixes it, and so which of two nodes dials, for tests.
        let id = std::env::var("MINOT_QUIC_ID")
            .ok()
            .and_then(|id| id.parse().ok())
            .unwrap_or_else(|| {
                std::collections::hash_map::RandomState::new()
                    .build_hasher()
                    .finish()
            });
        let inner = Arc::new(Inner {
            id,
            domain: mt_sea::net::get_domain_id(),
            mode: qos_code(config.node_mode()),
            timeout: config.node_options().timing.registration_timeout(),
            lease,
            samples: config.quic_sample_policy(),
            counters: Arc::default(),
            closed: Mutex::default(),
            endpoint,
            shutdown: shutdown.clone(),
            state: Mutex::default(),
            next: AtomicU64::new(1),
            shm: shm::Hub::open(id),
            connections: tokio_util::task::TaskTracker::new(),
            finished: CancellationToken::new(),
            closing: CancellationToken::new(),
            departures: Arc::default(),
        });
        tokio::spawn(Arc::clone(&inner).accept());
        if let Some(hub) = &inner.shm {
            let node = Arc::clone(&inner);
            let deliver = move |hash, bytes| node.deliver_lossy(hash, &bytes);
            tokio::spawn(Arc::clone(hub).run(shutdown.clone(), deliver));
        }

        if let Some(endpoints) = config.bootstrap_endpoints() {
            for endpoint in &endpoints {
                endpoint_address(endpoint)?;
            }
            tokio::spawn(Arc::clone(&inner).bootstrap(endpoints));
        } else if !mt_sea::network::is_unicast_only() {
            let port = mt_sea::network::coordinator_port();
            match beacon_socket(port, local) {
                Ok(socket) => {
                    tokio::spawn(Arc::clone(&inner).beacon(socket, port));
                }
                Err(error) => log::warn!("QUIC peer discovery is unavailable: {error:#}"),
            }
        }
        Ok(Arc::new(Self {
            mode: config.node_mode(),
            connection: mt_sea::ConnectionState::for_session(shutdown.clone()),
            shutdown,
            inner,
        }))
    }
    fn check_alive(&self) -> Result<()> {
        ensure!(!self.shutdown.is_cancelled(), "pub/sub node is shut down");
        Ok(())
    }
    /// Shut down on purpose and wait until every peer heard that this node
    /// leaves and the endpoint is closed.
    pub(crate) async fn close(&self) {
        self.inner.closing.cancel();
        self.shutdown.cancel();
        self.inner.finished.cancelled().await;
    }
}

#[derive(Debug)]
struct Channel {
    connection: usize,
    send: quinn::SendStream,
    recv: quinn::RecvStream,
}
#[derive(Debug)]
struct Queue {
    connection: usize,
    tx: mpsc::Sender<shm::Lazy>,
}
#[derive(Debug, Default)]
struct Sending {
    /// Send buffer, kept for reuse.
    spare: Option<AlignedVec>,
    /// Reliable: ordered stream to every peer with a subscriber.
    channels: HashMap<u64, Channel>,
    /// TryReliable: queue to every peer with a subscriber.
    queues: HashMap<u64, Queue>,
    /// Large best-effort samples going out to each peer.
    streams: HashMap<u64, SampleStreams>,
}
#[derive(Debug)]
struct PublisherState {
    node: Arc<QuicNode>,
    key: String,
    hash: u64,
    writer: String,
    qos: Qos,
    sequence: AtomicU64,
    /// Serializes concurrent calls through clones to keep per-writer ordering.
    serial: tokio::sync::Mutex<Sending>,
    retained: Retained,
}
impl Drop for PublisherState {
    fn drop(&mut self) {
        self.node.inner.undeclare(&self.writer);
    }
}
#[derive(Debug)]
pub struct QuicPublisher<T> {
    state: Arc<PublisherState>,
    _type: PhantomData<fn() -> T>,
}
impl<T> Clone for QuicPublisher<T> {
    fn clone(&self) -> Self {
        Self {
            state: Arc::clone(&self.state),
            _type: PhantomData,
        }
    }
}
impl<T: Sendable> QuicPublisher<T> {
    pub(crate) async fn create(node: Arc<QuicNode>, topic: String, qos: Qos) -> Result<Self> {
        node.check_alive()?;
        ensure!(!topic.is_empty(), "topic must not be empty");
        let inner = &node.inner;
        let key = topic_key::<T>(inner.domain, &topic);
        if qos_code(qos) == 0 && inner.count(&key, true, Some(1)) > 0 {
            bail!("BestEffort publisher cannot satisfy a Reliable subscriber on {topic}");
        }
        let writer = inner.identifier();
        let retained = Arc::new(Mutex::new(None));
        if qos.is_transient_local() {
            inner
                .state
                .lock()
                .unwrap()
                .retained
                .insert(writer.clone(), (key.clone(), Arc::clone(&retained)));
        }
        inner.declare(
            &writer,
            Decl {
                reader: false,
                key: key.clone(),
                qos: qos_code(qos),
            },
        );
        Ok(Self {
            state: Arc::new(PublisherState {
                hash: key_hash(&key),
                node,
                key,
                writer,
                qos,
                sequence: AtomicU64::new(0),
                serial: tokio::sync::Mutex::default(),
                retained,
            }),
            _type: PhantomData,
        })
    }
    pub(crate) fn subscriber_count(&self) -> Result<usize> {
        self.state.node.check_alive()?;
        Ok(self.state.node.inner.count(&self.state.key, true, None))
    }
    pub(crate) async fn publish(&self, value: &T) -> Result<()> {
        let state = &self.state;
        state.node.check_alive()?;
        let mut sending = state.serial.lock().await;
        let mut buffer = sending.spare.take().unwrap_or_default();
        buffer.clear();
        let sequence = state.sequence.fetch_add(1, Ordering::Relaxed);
        let sample = Outgoing {
            writer: &state.writer,
            sequence,
            qos: qos_code(state.qos),
            value,
        };
        let buffer = Arc::new(
            rkyv::api::high::to_bytes_in::<_, rkyv::rancor::Error>(&sample, buffer)
                .context("Cannot serialize pub/sub message")?,
        );
        // Peers refuse a larger sample.
        ensure!(
            buffer.len() <= MAX_SAMPLE,
            "pub/sub sample of {} bytes exceeds the limit of {MAX_SAMPLE}",
            buffer.len()
        );
        let bytes = Bytes::from_owner(SharedBuffer(buffer.clone()));
        let result = self.send(&mut sending, bytes, sequence).await;
        // Ours again unless a retained copy, a local subscriber or a sample
        // stream still holds it; the next publish then allocates.
        if let Ok(buffer) = Arc::try_unwrap(buffer) {
            sending.spare = Some(buffer);
        }
        result
    }
    /// Send a sample best effort to each of `readers`: as a datagram if it
    /// fits, through shared memory to a peer on this host, or on a stream of
    /// its own that gives up after the sample budget.
    fn send_lossy(
        &self,
        sending: &mut Sending,
        readers: Vec<Reader>,
        bytes: &Bytes,
        shared: &shm::Lazy,
        sequence: u64,
    ) {
        let state = &self.state;
        let inner = &state.node.inner;
        let len = 8 + bytes.len();
        let mut datagram = None::<Bytes>;
        for Reader {
            peer, conn, link, ..
        } in readers
        {
            if conn.max_datagram_size().is_some_and(|max| len <= max) {
                let datagram = datagram.get_or_insert_with(|| {
                    let mut datagram = BytesMut::with_capacity(len);
                    datagram.put_u64_le(state.hash);
                    datagram.put_slice(bytes);
                    datagram.freeze()
                });
                if conn.send_datagram(datagram.clone()).is_ok() {
                    transfer::network_sent(bytes.len());
                }
                continue;
            }
            if let Some(link) = link {
                let worth = shm::worth_sharing(bytes.len());
                if worth {
                    transfer::shm_send_attempt();
                }
                match link.lossy(state.hash, shared) {
                    // Passed, or dropped for a subscriber that is behind.
                    Ok(()) => continue,
                    Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => continue,
                    Err(_) if worth => transfer::shm_send_fallback(),
                    Err(_) => {}
                }
            }
            // Datagrams are not fragmented. A larger sample gets a stream
            // of its own, see `quic_stream.rs`.
            let streams = sending.streams.entry(peer).or_insert_with(|| {
                SampleStreams::new(inner.id, inner.samples, Arc::clone(&inner.counters))
            });
            streams.offer(Sample::new(conn, peer, state.hash, bytes.clone(), sequence));
            transfer::network_sent(bytes.len());
        }
    }
    async fn send(&self, sending: &mut Sending, bytes: Bytes, sequence: u64) -> Result<()> {
        let state = &self.state;
        let inner = &state.node.inner;
        if state.qos.is_transient_local() {
            *state.retained.lock().unwrap() = Some(bytes.clone());
        }
        // Departures stay known until a reliable delivery ends. Taken before
        // the readers, so none of them departs unnoticed.
        let _sending = (state.qos.reliability_mode() == Reliability::Reliable)
            .then(|| inner.departures.sending());
        let readers = inner.readers(&state.key);
        let shared = shm::Lazy::new(bytes.clone());
        if state.qos.reliability_mode() == Reliability::BestEffort {
            inner.deliver_lossy(state.hash, &bytes);
            self.send_lossy(sending, readers, &bytes, &shared, sequence);
            return Ok(());
        }

        if state.qos.reliability_mode() == Reliability::TryReliable {
            // A peer that cannot take the sample misses it, and the send
            // still succeeds. A queue goes with the peer's last subscriber.
            sending
                .queues
                .retain(|peer, _| readers.iter().any(|reader| reader.peer == *peer));
            for Reader {
                peer, conn, link, ..
            } in readers
            {
                let fresh = sending.queues.get(&peer).is_none_or(|queue| {
                    queue.connection != conn.stable_id() || queue.tx.is_closed()
                });
                if fresh {
                    let queue = Queue {
                        connection: conn.stable_id(),
                        tx: ordered_queue(conn, link, state.hash),
                    };
                    sending.queues.insert(peer, queue);
                }
                if let Err(mpsc::error::TrySendError::Full(_)) =
                    sending.queues[&peer].tx.try_send(shared.clone())
                {
                    log::debug!(
                        "TryReliable sample on {} dropped for congested peer {peer:016x}",
                        state.key
                    );
                }
            }
            // Local subscribers hold the publisher up to the send budget.
            tokio::time::timeout(
                inner.timeout,
                inner.deliver_ordered(state.hash, &bytes, false),
            )
            .await
            .context("pub/sub send timed out")?;
            return Ok(());
        }

        // A peer with only BestEffort subscribers is served best effort.
        let (readers, lossy): (Vec<_>, Vec<_>) =
            readers.into_iter().partition(|reader| reader.reliable);
        self.send_lossy(sending, lossy, &bytes, &shared, sequence);
        // Stream to a peer that no longer has a subscriber.
        sending
            .channels
            .retain(|peer, _| readers.iter().any(|reader| reader.peer == *peer));
        let channels = &mut sending.channels;
        let delivery = async {
            // Peers that shut down on purpose while the sample was on its way are
            // no longer subscribers and do not fail the delivery.
            let mut gone = Vec::new();
            let departed = |peer: u64| inner.departures.has_left(&peer);
            for Reader {
                peer, conn, link, ..
            } in &readers
            {
                let written = async {
                    if channels
                        .get(peer)
                        .is_none_or(|channel| channel.connection != conn.stable_id())
                    {
                        let (send, recv) = conn.open_bi().await?;
                        let channel = Channel {
                            connection: conn.stable_id(),
                            send,
                            recv,
                        };
                        channels.insert(*peer, channel);
                    }
                    let channel = channels.get_mut(peer).unwrap();
                    write_ordered(
                        &mut channel.send,
                        state.hash,
                        true,
                        &shared,
                        link.as_deref(),
                    )
                    .await
                };
                match written.await {
                    Ok(()) => {}
                    Err(_) if departed(*peer) => gone.push(*peer),
                    Err(error) => return Err(error),
                }
            }
            let mut accepted = inner.deliver_ordered(state.hash, &bytes, true).await;
            for Reader { peer, .. } in &readers {
                if gone.contains(peer) {
                    continue;
                }
                let mut reply = [0u8; 1];
                let channel = channels.get_mut(peer).unwrap();
                match channel.recv.read_exact(&mut reply).await {
                    Ok(()) => accepted &= reply[0] == 1,
                    Err(_) if departed(*peer) => gone.push(*peer),
                    Err(error) => return Err(error.into()),
                }
            }
            for peer in gone {
                channels.remove(&peer);
            }
            anyhow::Ok(accepted)
        };
        // Reliable waits for its subscribers as long as they are connected. A
        // slow subscriber is alive. A peer that announced it shuts down is
        // served. One that loses its connection otherwise fails the delivery.
        let failure = match without_deadline(delivery, &state.key, inner.timeout).await {
            Ok(true) => return Ok(()),
            Ok(false) => anyhow!("a subscriber rejected the sample"),
            Err(error) => error,
        };
        // A stream may have stopped in the middle of a sample.
        sending.channels.clear();
        let message = format!("Reliable delivery failed: {failure:#}");
        inner.fail(&message).await;
        bail!(message);
    }
}

/// Write one sample on a publisher's ordered stream. To a peer on this host
/// the payload goes through shared memory, and the stream carries its token.
async fn write_ordered(
    send: &mut quinn::SendStream,
    hash: u64,
    ack: bool,
    shared: &shm::Lazy,
    link: Option<&shm::Link>,
) -> Result<()> {
    let bytes = shared.bytes();
    let mut header = [0u8; 13];
    header[4] = u8::from(ack);
    header[5..].copy_from_slice(&hash.to_le_bytes());
    let token = match link {
        Some(link) => {
            let worth = shm::worth_sharing(bytes.len());
            if worth {
                transfer::shm_send_attempt();
            }
            let token = link.ordered(hash, shared).await.ok();
            if worth && token.is_none() {
                transfer::shm_send_fallback();
            }
            token
        }
        None => None,
    };
    if let Some(token) = token {
        header[..4].copy_from_slice(&SHARED.to_le_bytes());
        send.write_all(&header).await?;
        send.write_all(&token.to_le_bytes()).await?;
    } else {
        header[..4].copy_from_slice(&(bytes.len() as u32).to_le_bytes());
        send.write_all(&header).await?;
        send.write_all(bytes).await?;
        transfer::network_sent(bytes.len());
    }
    Ok(())
}

/// Samples a TryReliable publisher queues for one peer. A full queue drops
/// the sample for that peer.
const ORDERED_QUEUE: usize = 16;

/// Write a TryReliable publisher's samples to one peer, in order. The queue
/// closes when the stream fails.
fn ordered_queue(
    conn: quinn::Connection,
    link: Option<Arc<shm::Link>>,
    hash: u64,
) -> mpsc::Sender<shm::Lazy> {
    let (tx, mut rx) = mpsc::channel::<shm::Lazy>(ORDERED_QUEUE);
    tokio::spawn(async move {
        let written = async {
            // The peer answers on the stream for acknowledged samples only.
            let (mut send, _recv) = conn.open_bi().await?;
            while let Some(shared) = rx.recv().await {
                write_ordered(&mut send, hash, false, &shared, link.as_deref()).await?;
            }
            anyhow::Ok(())
        };
        if let Err(error) = written.await {
            log::debug!(
                "TryReliable stream to {} ended: {error:#}",
                conn.remote_address()
            );
        }
    });
    tx
}

/// Wait, at most [`DATAGRAM_FLUSH`], until the datagrams queued on `conns`
/// are sent. Closing a connection discards them.
async fn flush_datagrams(conns: &[quinn::Connection]) {
    let deadline = tokio::time::Instant::now() + DATAGRAM_FLUSH;
    while conns.iter().any(|conn| {
        conn.close_reason().is_none() && conn.datagram_send_buffer_space() < DATAGRAM_SEND_BUFFER
    }) && tokio::time::Instant::now() < deadline
    {
        tokio::time::sleep(Duration::from_millis(2)).await;
    }
}

/// The output of `future` if it is ready without waiting.
fn now<F: std::future::Future>(future: F) -> Option<F::Output> {
    let future = std::pin::pin!(future);
    let mut context = std::task::Context::from_waker(std::task::Waker::noop());
    match future.poll(&mut context) {
        std::task::Poll::Ready(output) => Some(output),
        std::task::Poll::Pending => None,
    }
}

/// Close `conn` unless it is closed already. quinn's `close` replaces the
/// reason of a connection the peer closed with `LocallyClosed`, and the log
/// of a lost peer shows the peer's reason.
fn close(conn: &quinn::Connection, code: u32, reason: &[u8]) {
    if conn.close_reason().is_none() {
        conn.close(code.into(), reason);
    }
}

/// Close `conn` once its peer is gone. A remote peer is gone when `lease`
/// passes without a control message, although both sides send pings
/// [`KEEP_ALIVES_PER_LEASE`] times per lease. A peer on this machine is gone when its
/// process exits, however long it is silent, as when it is paused or swapped
/// out. A peer in this process closes its connections itself.
fn watch_liveness(
    conn: quinn::Connection,
    relation: mt_sea::presence::Relation,
    control: mpsc::UnboundedSender<Control>,
    heard: Arc<tokio::sync::Notify>,
    lease: Duration,
) {
    use mt_sea::presence::Relation;
    match relation {
        Relation::SameProcess => {}
        Relation::SameHost { pid } => {
            tokio::spawn(async move {
                tokio::select! {
                    _ = conn.closed() => {}
                    _ = mt_sea::presence::exited(pid) => close(&conn, 2, b"process exited"),
                }
            });
        }
        Relation::Remote => {
            let pinged = conn.clone();
            tokio::spawn(async move {
                let mut pings = tokio::time::interval(lease / KEEP_ALIVES_PER_LEASE);
                loop {
                    tokio::select! {
                        _ = pinged.closed() => return,
                        _ = pings.tick() => {
                            if control.send(Control::Ping).is_err() {
                                return;
                            }
                        }
                    }
                }
            });
            tokio::spawn(async move {
                loop {
                    tokio::select! {
                        _ = conn.closed() => return,
                        _ = heard.notified() => {}
                        _ = tokio::time::sleep(lease) => {
                            close(&conn, 2, b"idle");
                            return;
                        }
                    }
                }
            });
        }
    }
}

#[derive(Debug)]
pub struct QuicSubscriber<T: Sendable> {
    node: Arc<QuicNode>,
    reader: String,
    hash: u64,
    chan: mpsc::Receiver<ArchivedMessage<T>>,
    stop: CancellationToken,
}
impl<T: Sendable> Drop for QuicSubscriber<T> {
    fn drop(&mut self) {
        self.stop.cancel();
        self.node.inner.remove_reader(&self.reader, self.hash);
    }
}

impl<T: Sendable> QuicSubscriber<T> {
    pub(crate) async fn create(
        node: Arc<QuicNode>,
        topic: String,
        queue_size: usize,
        qos: Qos,
    ) -> Result<Self> {
        node.check_alive()?;
        ensure!(queue_size > 0, "subscriber queue size must be positive");
        ensure!(!topic.is_empty(), "topic must not be empty");
        let inner = &node.inner;
        let key = topic_key::<T>(inner.domain, &topic);
        if qos.expects_reliable_delivery() && inner.count(&key, false, Some(0)) > 0 {
            bail!("BestEffort publisher cannot satisfy a reliable subscriber on {topic}");
        }
        let reader = inner.identifier();
        let hash = key_hash(&key);
        let (tx, chan) = mpsc::channel(queue_size);
        let (sink, mut incoming) = mpsc::channel::<Incoming>(SINK_DEPTH);
        {
            // The sink is in place before peers learn of the reader.
            let mut state = inner.state.lock().unwrap();
            for (retained_key, sample) in state.retained.values() {
                if *retained_key == key
                    && let Some(bytes) = sample.lock().unwrap().clone()
                {
                    let _ = sink.try_send(Incoming::Sample { bytes, ack: None });
                }
            }
            state.sinks.entry(hash).or_default().push(Sink {
                id: reader.clone(),
                reliable: qos.expects_reliable_delivery(),
                tx: sink,
            });
        }
        inner.declare(
            &reader,
            Decl {
                reader: true,
                key,
                qos: qos_code(qos),
            },
        );
        let stop = node.shutdown.child_token();
        let quit = stop.clone();
        let counters = Arc::clone(&inner.counters);
        let (node_inner, task_reader) = (Arc::clone(inner), reader.clone());
        tokio::spawn(async move {
            let mut seen = HashMap::new();
            let mut scratch = AlignedVec::new();
            let counters = Arc::clone(&counters);
            loop {
                tokio::select! {
                    _ = quit.cancelled() => break,
                    _ = tx.closed() => break,
                    received = incoming.recv() => {
                        let (bytes, ack) = match received {
                            Some(Incoming::Sample { bytes, ack }) => (bytes, ack),
                            Some(Incoming::Left(writer)) => {
                                seen.remove(&writer);
                                continue;
                            }
                            None => break,
                        };
                        let result = enqueue(&mut scratch, [&bytes[..]], qos, &mut seen, &tx, &quit).await;
                        if let Ok(false) = result {
                            bump(&counters.stale);
                        }
                        // Closed while the sample waited for room: served,
                        // unless the node fails.
                        let ended = quit.is_cancelled() || tx.is_closed();
                        if let Some(ack) = ack {
                            let _ = ack.send(result.is_ok() || ended && !node_inner.failing());
                        }
                        if let Err(error) = result {
                            if !ended {
                                log::warn!("Peer sample rejected: {error}");
                            }
                            break;
                        }
                    }
                }
            }
            // An ended subscriber is withdrawn, so peers stop counting it and
            // stop waiting for it.
            node_inner.remove_reader(&task_reader, hash);
        });
        Ok(Self {
            node,
            reader,
            hash,
            chan,
            stop,
        })
    }
    pub(crate) fn try_next(&mut self) -> Option<T> {
        self.chan.try_recv().ok().map(|message| {
            message
                .deserialize()
                .expect("validated message must deserialize")
        })
    }
    pub(crate) async fn next_archived(&mut self) -> Option<ArchivedMessage<T>> {
        self.chan.recv().await
    }
}

#[cfg(test)]
mod liveness_tests {
    use super::*;

    /// A connection between two endpoints on this machine. It stays open as
    /// long as both endpoints and both of its ends are held.
    async fn connection() -> (
        quinn::Endpoint,
        quinn::Endpoint,
        quinn::Connection,
        quinn::Connection,
    ) {
        let (server, client) =
            quic_configs(false, None, mt_sea::Timing::default().peer_lease()).unwrap();
        let endpoint = |server: Option<quinn::ServerConfig>| {
            let socket = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
            let runtime = quinn::default_runtime().unwrap();
            quinn::Endpoint::new(quinn::EndpointConfig::default(), server, socket, runtime).unwrap()
        };
        let listener = endpoint(Some(server));
        let mut dialer = endpoint(None);
        dialer.set_default_client_config(client);
        let address = listener.local_addr().unwrap();
        let (dialed, accepted) = tokio::join!(
            async { dialer.connect(address, "minot").unwrap().await.unwrap() },
            async { listener.accept().await.unwrap().await.unwrap() },
        );
        (listener, dialer, dialed, accepted)
    }

    #[tokio::test]
    async fn a_remote_peer_stays_while_it_pings_and_is_closed_once_silent() {
        let (_listener, _dialer, conn, _accepted) = connection().await;
        let heard = Arc::new(tokio::sync::Notify::new());
        let (control, mut sent) = mpsc::unbounded_channel();
        // Short, so the test is quick.
        let lease = Duration::from_millis(600);
        watch_liveness(
            conn.clone(),
            mt_sea::presence::Relation::Remote,
            control,
            Arc::clone(&heard),
            lease,
        );
        // The peer answers every ping, as a live remote peer does.
        let answering = tokio::spawn(async move {
            while let Some(Control::Ping) = sent.recv().await {
                heard.notify_one();
            }
        });
        assert!(
            tokio::time::timeout(lease * 2, conn.closed())
                .await
                .is_err(),
            "a pinging peer stays connected"
        );
        answering.abort();
        tokio::time::timeout(lease * 2, conn.closed())
            .await
            .expect("a silent peer is closed after the lease");
    }
}
