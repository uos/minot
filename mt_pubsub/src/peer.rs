//! Native Zenoh matching, with Minot acknowledgements and retained samples.
use super::NodeConfig;
use anyhow::{Context, Result, anyhow, bail, ensure};
use mt_sea::{ArchivedMessage, Qos, Reliability, Sendable};
use rkyv::{
    Archive, Place, Serialize, SerializeUnsized,
    munge::munge,
    rancor::{Fallible, Source},
    ser::{Writer, WriterExt},
    string::{ArchivedString, StringResolver},
    util::AlignedVec,
    vec::{ArchivedVec, VecResolver},
};
use std::{
    collections::{HashMap, HashSet},
    marker::PhantomData,
    sync::{
        Arc, Mutex,
        atomic::{AtomicU64, Ordering},
    },
};
use tokio_util::sync::CancellationToken;
use zenoh::{
    bytes::ZBytes,
    query::{ConsolidationMode, QueryTarget},
    sample::SampleKind,
};

static NEXT_ID: AtomicU64 = AtomicU64::new(1);
fn identifier(session: &zenoh::Session) -> String {
    format!(
        "{}_{}",
        session.zid(),
        NEXT_ID.fetch_add(1, Ordering::Relaxed)
    )
}
pub(crate) fn qos_code(qos: Qos) -> u8 {
    match qos.reliability_mode() {
        Reliability::BestEffort => 0,
        Reliability::Reliable => 1,
        Reliability::TryReliable => 2,
    }
}
fn hex(value: &str) -> String {
    value.bytes().map(|byte| format!("{byte:02x}")).collect()
}
pub(crate) fn topic_key<T>(domain: u16, topic: &str) -> String {
    // A versioned namespace prevents coordinated data and incompatible Rust
    // message types from being accidentally interpreted as peer samples.
    format!(
        "minot/{domain}/pubsub/v1/topics/{}/{}",
        hex(std::any::type_name::<T>()),
        hex(topic)
    )
}
/// Query timeout of a reliable send. Zenoh needs one, and sends it in
/// milliseconds, so it is long rather than `Duration::MAX`.
const NO_DEADLINE: std::time::Duration = std::time::Duration::from_secs(100 * 365 * 24 * 3600);

/// Await a reliable delivery for as long as it takes. A warning every
/// `interval` tells that the publisher waits for its subscribers.
pub(crate) async fn without_deadline<F: std::future::Future>(
    delivery: F,
    key: &str,
    interval: std::time::Duration,
) -> F::Output {
    tokio::pin!(delivery);
    let started = tokio::time::Instant::now();
    loop {
        match tokio::time::timeout(interval, &mut delivery).await {
            Ok(output) => return output,
            Err(_) => log::warn!(
                "Reliable sample on {key} waits for its subscribers since {:.1}s",
                started.elapsed().as_secs_f64()
            ),
        }
    }
}
/// Where a subscriber that ends on purpose declares a token for its reader
/// key. Tokens of a session reach a peer in the order they were declared, and
/// ahead of the end of any query the subscriber leaves unanswered. A reader
/// whose token goes away without one crashed.
fn left_key(domain: u16) -> String {
    format!("minot/{domain}/pubsub/v1/left")
}
/// Readers or peers that left on purpose. An entry goes once it is gone for
/// good and no reliable delivery is in flight.
#[derive(Debug)]
pub(crate) struct Departures<K> {
    state: Mutex<DepartureState<K>>,
}
#[derive(Debug)]
struct DepartureState<K> {
    /// Departed ones, and whether each is gone for good.
    left: HashMap<K, bool>,
    /// Reliable deliveries in flight.
    sending: usize,
}
impl<K: Eq + std::hash::Hash> Default for Departures<K> {
    fn default() -> Self {
        Self {
            state: Mutex::new(DepartureState {
                left: HashMap::new(),
                sending: 0,
            }),
        }
    }
}
impl<K: Eq + std::hash::Hash> Departures<K> {
    pub(crate) fn left(&self, who: K) {
        self.state.lock().unwrap().left.entry(who).or_insert(false);
    }
    pub(crate) fn has_left(&self, who: &K) -> bool {
        self.state.lock().unwrap().left.contains_key(who)
    }
    /// `who` is gone for good, so no new delivery includes it. Returns
    /// whether it left on purpose.
    pub(crate) fn gone(&self, who: &K) -> bool {
        let mut state = self.state.lock().unwrap();
        let idle = state.sending == 0;
        match state.left.get_mut(who) {
            Some(_) if idle => {
                state.left.remove(who);
                true
            }
            Some(gone) => {
                *gone = true;
                true
            }
            None => false,
        }
    }
    /// Keeps departures until the returned guard of a delivery drops.
    pub(crate) fn sending(self: &Arc<Self>) -> Sending<K> {
        self.state.lock().unwrap().sending += 1;
        Sending(Arc::clone(self))
    }
}
/// A reliable delivery in flight, see [`Departures::sending`].
pub(crate) struct Sending<K: Eq + std::hash::Hash>(Arc<Departures<K>>);
impl<K: Eq + std::hash::Hash> Drop for Sending<K> {
    fn drop(&mut self) {
        let mut state = self.0.state.lock().unwrap();
        state.sending -= 1;
        if state.sending == 0 {
            state.left.retain(|_, gone| !*gone);
        }
    }
}
/// `endpoints`, with a TCP endpoint at the same address before each unicast
/// UDP one with a fixed port. Zenoh does not resend what a UDP link loses, so
/// on a UDP link alone a lost declaration or acknowledgement is lost for
/// good. With both links, Zenoh sends reliable traffic over TCP and
/// best-effort samples over UDP.
fn with_tcp(endpoints: Vec<String>) -> Vec<String> {
    let mut all = Vec::with_capacity(endpoints.len() * 2);
    for endpoint in endpoints {
        if let Some(address) = endpoint.strip_prefix("udp/") {
            match tcp_twin(address) {
                Some(tcp) if !all.contains(&tcp) => all.push(tcp),
                Some(_) => {}
                None => log::warn!(
                    "UDP endpoint {endpoint} gets no TCP link, so a lost reliable message stays lost"
                ),
            }
        }
        if !all.contains(&endpoint) {
            all.push(endpoint);
        }
    }
    all
}
/// The TCP endpoint for the address of a UDP endpoint, unless the address is
/// multicast or has port 0. A port 0 listener gets a different port for TCP
/// than for UDP, which a peer cannot know.
fn tcp_twin(address: &str) -> Option<String> {
    // Metadata and configuration follow `?` and `#`.
    let end = address.find(['?', '#']).unwrap_or(address.len());
    let (host, port) = address[..end].rsplit_once(':')?;
    if port.parse::<u16>().ok()? == 0 {
        return None;
    }
    let ip = host.trim_start_matches('[').trim_end_matches(']');
    if ip
        .parse::<std::net::IpAddr>()
        .is_ok_and(|ip| ip.is_multicast())
    {
        return None;
    }
    Some(format!("tcp/{}", &address[..end]))
}
/// The Zenoh id of the node of a reader key, which ends in `<zid>_<n>`.
fn reader_zid(reader: &str) -> &str {
    let id = reader.rsplit('/').next().unwrap_or(reader);
    id.rsplit_once('_').map_or(id, |(zid, _)| zid)
}
/// The streamed links to each peer, and the losses among them. Zenoh sends
/// reliable traffic on the first streamed link to a peer, and keeps the
/// connection while the peer has another link. What the first link still
/// carried when it went is gone and is never answered, so a reader on that
/// peer counts as lost. A later link carries no reliable traffic while the
/// first one is up, so losing it loses nothing.
#[derive(Debug, Default)]
struct Links {
    state: Mutex<LinkState>,
    /// Notified when a link comes or goes, or a reader goes.
    changed: tokio::sync::Notify,
    /// Whether the node has UDP links next to the streamed ones.
    with_udp: bool,
}
#[derive(Debug, Default)]
struct LinkState {
    /// Streamed links by Zenoh id of the peer, in the order Zenoh added them.
    streamed: HashMap<String, Vec<String>>,
    /// Losses of the first streamed link, by Zenoh id of the peer.
    lost: HashMap<String, u64>,
    /// Number of datagram links by Zenoh id of the peer.
    datagram: HashMap<String, usize>,
    /// Links that went, of any kind.
    removals: u64,
}
impl Links {
    fn added(&self, zid: String, link: String) {
        self.state
            .lock()
            .unwrap()
            .streamed
            .entry(zid)
            .or_default()
            .push(link);
        self.changed.notify_waiters();
    }
    fn removed(&self, zid: String, link: &str) {
        let mut state = self.state.lock().unwrap();
        let links = state.streamed.entry(zid.clone()).or_default();
        let first = links.first().is_some_and(|first| first == link);
        links.retain(|other| other != link);
        if links.is_empty() {
            state.streamed.remove(&zid);
        }
        if first {
            *state.lost.entry(zid).or_default() += 1;
        }
        state.removals += 1;
        self.changed.notify_waiters();
    }
    fn datagram_added(&self, zid: String) {
        *self.state.lock().unwrap().datagram.entry(zid).or_default() += 1;
        self.changed.notify_waiters();
    }
    fn datagram_removed(&self, zid: &str) {
        let mut state = self.state.lock().unwrap();
        if let Some(count) = state.datagram.get_mut(zid) {
            *count -= 1;
            if *count == 0 {
                state.datagram.remove(zid);
            }
        }
        state.removals += 1;
        self.changed.notify_waiters();
    }
    fn removals(&self) -> u64 {
        self.state.lock().unwrap().removals
    }
    fn lost(&self) -> HashMap<String, u64> {
        self.state.lock().unwrap().lost.clone()
    }
    /// Whether the node of one of `readers` lost the link that carried its
    /// reliable traffic since `before`.
    fn lost_since<'a>(
        &self,
        before: &HashMap<String, u64>,
        readers: impl IntoIterator<Item = &'a String>,
    ) -> bool {
        let state = self.state.lock().unwrap();
        readers.into_iter().any(|reader| {
            let zid = reader_zid(reader);
            state.lost.get(zid).copied().unwrap_or(0) > before.get(zid).copied().unwrap_or(0)
        })
    }
    /// Whether the node of each of `readers` has a link that carries its
    /// reliable traffic. With UDP links next to the streamed ones, only a
    /// streamed link does.
    fn reach<'a>(&self, readers: impl IntoIterator<Item = &'a String>) -> bool {
        let state = self.state.lock().unwrap();
        readers.into_iter().all(|reader| {
            let zid = reader_zid(reader);
            state.streamed.contains_key(zid) || !self.with_udp && state.datagram.contains_key(zid)
        })
    }
}
/// Tell every node of the domain to shut down.
async fn torpedo(session: &zenoh::Session, domain: u16, message: &str) {
    let _ = session
        .put(
            format!("minot/{domain}/pubsub/v1/torpedo"),
            message.to_owned(),
        )
        .await;
}
fn ze(error: impl std::fmt::Display) -> anyhow::Error {
    anyhow!("Zenoh: {error}")
}
#[derive(Clone, Copy)]
enum TokenQuery {
    // Discovery counts and QoS checks only describe peers observed so far.
    Observed,
    // Reliable delivery must not mistake an incomplete snapshot for no readers.
    Complete,
}
/// Copy `slices` into one buffer aligned for rkyv, allocated once.
pub(crate) fn aligned<'a>(len: usize, slices: impl IntoIterator<Item = &'a [u8]>) -> AlignedVec {
    let mut bytes = AlignedVec::with_capacity(len);
    for slice in slices {
        bytes.extend_from_slice(slice);
    }
    bytes
}

/// The wire envelope. `payload` is the rkyv archive of the message.
#[derive(rkyv::Archive, rkyv::Serialize, rkyv::Deserialize)]
pub(crate) struct WireSample {
    pub(crate) writer: String,
    pub(crate) sequence: u64,
    pub(crate) qos: u8,
    pub(crate) payload: Vec<u8>,
}

/// Serializes as a [`WireSample`] whose payload is the archive of `value`,
/// in one pass: the message is archived in place inside the envelope instead
/// of on its own and then copied in as a `Vec<u8>`.
pub(crate) struct Outgoing<'a, T> {
    pub(crate) writer: &'a str,
    pub(crate) sequence: u64,
    pub(crate) qos: u8,
    pub(crate) value: &'a T,
}
pub(crate) struct OutgoingResolver {
    writer: StringResolver,
    payload_pos: usize,
    payload_len: usize,
}
impl<T> Archive for Outgoing<'_, T> {
    type Archived = ArchivedWireSample;
    type Resolver = OutgoingResolver;
    fn resolve(&self, resolver: Self::Resolver, out: Place<Self::Archived>) {
        munge!(let ArchivedWireSample { writer, sequence, qos, payload } = out);
        ArchivedString::resolve_from_str(self.writer, resolver.writer, writer);
        self.sequence.resolve((), sequence);
        self.qos.resolve((), qos);
        ArchivedVec::<u8>::resolve_from_len(
            resolver.payload_len,
            VecResolver::from_pos(resolver.payload_pos),
            payload,
        );
    }
}
impl<T, S> Serialize<S> for Outgoing<'_, T>
where
    T: Serialize<S>,
    S: Fallible + Writer<S::Error> + ?Sized,
    S::Error: Source,
    str: SerializeUnsized<S>,
{
    fn serialize(&self, serializer: &mut S) -> Result<OutgoingResolver, S::Error> {
        let writer = ArchivedString::serialize_from_str(self.writer, serializer)?;
        // Readers copy the payload to the start of an `AlignedVec`. Starting it
        // at the same alignment here makes every padding decision, and so every
        // byte, the same as `rkyv::to_bytes(value)`.
        let payload_pos = serializer.align(AlignedVec::<16>::ALIGNMENT)?;
        self.value.serialize_unsized(serializer)?;
        Ok(OutgoingResolver {
            writer,
            payload_pos,
            payload_len: serializer.pos() - payload_pos,
        })
    }
}

/// Lends a serialized sample to Zenoh without copying it, so the buffer can be
/// taken back and reused once Zenoh has written it out.
pub(crate) struct SharedBuffer(pub(crate) Arc<AlignedVec>);
impl AsRef<[u8]> for SharedBuffer {
    fn as_ref(&self) -> &[u8] {
        &self.0
    }
}

#[derive(Debug)]
pub struct PeerNode {
    pub(crate) session: Arc<zenoh::Session>,
    pub(crate) mode: Qos,
    pub(crate) shutdown: CancellationToken,
    pub(crate) connection: Arc<mt_sea::ConnectionState>,
    domain: u16,
    timeout: std::time::Duration,
    /// The node's token. A node closed on purpose withdraws it before its
    /// session closes.
    alive: Mutex<Option<zenoh::liveliness::LivelinessToken>>,
    /// Readers anywhere that ended on purpose, see [`left_key`].
    departures: Arc<Departures<String>>,
    _departures: zenoh::pubsub::Subscriber<()>,
    /// Watches the readers of the topics in `reliable`.
    _readers: zenoh::pubsub::Subscriber<()>,
    /// Topic keys of this node's Reliable publishers, with their count.
    reliable: Arc<Mutex<HashMap<String, usize>>>,
    /// Cancelled by [`PeerNode::close`] before the shutdown.
    closing: CancellationToken,
    /// The subscriber tasks of this node.
    subscribers: tokio_util::task::TaskTracker,
    /// Cancelled once the session is closed.
    closed: CancellationToken,
    links: Arc<Links>,
    _link_events: zenoh::session::LinkEventsListener<()>,
}
impl Drop for PeerNode {
    fn drop(&mut self) {
        self.shutdown.cancel();
    }
}
impl PeerNode {
    pub(crate) async fn create(config: &NodeConfig) -> Result<Arc<Self>> {
        config.node_options().timing.validate()?;
        let mut network = mt_sea::network::zenoh_config(mt_sea::network::NetworkRole::PubSubPeer);
        // BestEffort uses CongestionControl::Drop. With zenoh's defaults (2 x 64 KiB
        // batches per queue, 50 ms deadline for all fragments of a message) any
        // sample larger than what the link drains in 50 ms is dropped by the
        // sender before it reaches the wire: at 20 Mbit/s that is everything
        // above ~128 KiB. Give large samples room and time to go out, like a DDS
        // best-effort writer. `wait_before_drop` stays at 1 ms, so a dead link
        // (queue already full) still drops new samples right away.
        network
            .insert_json5("transport/link/tx/queue/size/data", "16")
            .map_err(ze)?;
        network
            .insert_json5(
                "transport/link/tx/queue/congestion_control/drop/max_wait_before_drop_fragments",
                "1000000",
            )
            .map_err(ze)?;
        // A peer silent for the lease is gone. A link that cannot send for as
        // long is closed, not earlier.
        let lease = config.node_options().timing.peer_lease();
        network
            .insert_json5("transport/link/tx/lease", &lease.as_millis().to_string())
            .map_err(ze)?;
        network
            .insert_json5(
                "transport/link/tx/queue/congestion_control/block/wait_before_close",
                &lease.as_micros().to_string(),
            )
            .map_err(ze)?;
        let listen = config.listen_endpoint.iter().cloned().collect::<Vec<_>>();
        let bootstrap = config.bootstrap_endpoints();
        let with_udp = listen
            .iter()
            .chain(bootstrap.iter().flatten())
            .any(|e| e.starts_with("udp/"));
        if with_udp {
            // A TCP link next to the UDP one carries what must not be lost.
            network
                .insert_json5("transport/unicast/max_links", "2")
                .map_err(ze)?;
        }
        if !listen.is_empty() {
            network
                .insert_json5(
                    "listen/endpoints",
                    &serde_json::to_string(&with_tcp(listen))?,
                )
                .map_err(ze)?;
        }
        if let Some(endpoints) = bootstrap {
            network
                .insert_json5(
                    "connect/endpoints",
                    &serde_json::to_string(&with_tcp(endpoints))?,
                )
                .map_err(ze)?;
            network
                .insert_json5("connect/exit_on_failure", "false")
                .map_err(ze)?;
            network
                .insert_json5("scouting/multicast/enabled", "false")
                .map_err(ze)?;
        }
        let session = Arc::new(
            tokio::task::spawn_blocking(move || {
                mt_sea::network::open_zenoh_session_with_config(network)
            })
            .await??,
        );
        let domain = mt_sea::net::get_domain_id();
        let shutdown = CancellationToken::new();
        let id = identifier(&session);
        let nodes = format!("minot/{domain}/pubsub/v1/nodes");
        let live = session
            .liveliness()
            .declare_subscriber(format!("{nodes}/*/*"))
            .history(true)
            .await
            .map_err(ze)?;
        let torpedoes = session
            .declare_subscriber(format!("minot/{domain}/pubsub/v1/torpedo"))
            .await
            .map_err(ze)?;
        let alive = session
            .liveliness()
            .declare_token(format!("{nodes}/{id}/{}", qos_code(config.node_mode())))
            .await
            .map_err(ze)?;
        // Callbacks run as tokens arrive, in the order they were declared,
        // so a publisher sees a departure before the reader's token goes and
        // before a query the reader leaves unanswered ends.
        let departures = Arc::new(Departures::default());
        let left = format!("{}/", left_key(domain));
        let record = Arc::clone(&departures);
        let departed = session
            .liveliness()
            .declare_subscriber(format!("{left}**"))
            .callback(move |sample| {
                if sample.kind() == SampleKind::Put
                    && let Some(reader) = sample.key_expr().as_str().strip_prefix(&left)
                {
                    record.left(reader.to_owned());
                }
            })
            .await
            .map_err(ze)?;
        // A reader that expects reliable delivery and goes away without a
        // departure crashed. With a Reliable publisher on its topic, this
        // node fails.
        let reliable = Arc::new(Mutex::new(HashMap::<String, usize>::new()));
        let (crash, mut crashes) = tokio::sync::mpsc::unbounded_channel::<String>();
        let links = Arc::new(Links {
            with_udp,
            ..Links::default()
        });
        let (record, watched, failing, gone) = (
            Arc::clone(&departures),
            Arc::clone(&reliable),
            shutdown.clone(),
            Arc::clone(&links),
        );
        let readers = session
            .liveliness()
            .declare_subscriber(format!("minot/{domain}/pubsub/v1/topics/*/*/readers/*/*"))
            .history(true)
            .callback(move |sample| {
                if sample.kind() != SampleKind::Delete {
                    return;
                }
                gone.changed.notify_waiters();
                let token = sample.key_expr().as_str();
                let Some((reader, qos)) = token.rsplit_once('/') else {
                    return;
                };
                if record.gone(&reader.to_owned()) || qos == "0" || failing.is_cancelled() {
                    return;
                }
                let topic = reader
                    .rsplit_once("/readers/")
                    .map_or(reader, |(key, _)| key);
                if watched.lock().unwrap().contains_key(topic) {
                    let _ = crash.send(reader.to_owned());
                }
            })
            .await
            .map_err(ze)?;
        let record = Arc::clone(&links);
        let link_events = session
            .info()
            .link_events_listener()
            .history(true)
            .callback(move |event| {
                let link = event.link();
                log::debug!(
                    "Link {:?} to {}: {} -> {}",
                    event.kind(),
                    link.zid(),
                    link.src(),
                    link.dst()
                );
                let zid = link.zid().to_string();
                if link.is_streamed() {
                    let id = format!("{} {}", link.src(), link.dst());
                    match event.kind() {
                        SampleKind::Put => record.added(zid, id),
                        SampleKind::Delete => record.removed(zid, &id),
                    }
                } else {
                    match event.kind() {
                        SampleKind::Put => record.datagram_added(zid),
                        SampleKind::Delete => record.datagram_removed(&zid),
                    }
                }
            })
            .await
            .map_err(ze)?;
        let connection = mt_sea::ConnectionState::for_session(shutdown.clone());
        let session_task = Arc::clone(&session);
        let stop = shutdown.clone();
        let subscribers = tokio_util::task::TaskTracker::new();
        let announced = subscribers.clone();
        let closed = CancellationToken::new();
        let done = closed.clone();
        let closing = CancellationToken::new();
        let on_purpose = closing.clone();
        tokio::spawn(async move {
            let deliberate = loop {
                tokio::select! {
                    _ = stop.cancelled() => break on_purpose.is_cancelled(),
                    Some(reader) = crashes.recv() => {
                        let message = format!("Reliable subscriber crashed: {reader}");
                        log::warn!("{message}");
                        torpedo(&session_task, domain, &message).await;
                        stop.cancel(); break false;
                    }
                    event = live.recv_async() => match event {
                        Ok(sample) if sample.kind() == SampleKind::Delete && sample.key_expr().as_str().ends_with("/1") => {
                            log::warn!("Reliable pub/sub peer disappeared: {}", sample.key_expr());
                            stop.cancel(); break false;
                        }
                        Ok(_) => {},
                        Err(_) => { stop.cancel(); break false; }
                    },
                    _ = torpedoes.recv_async() => { stop.cancel(); break false; }
                }
            };
            // A node closed on purpose lets its subscribers announce that they
            // leave before the session goes.
            if deliberate {
                announced.close();
                announced.wait().await;
            }
            let _ = session_task.close().await;
            done.cancel();
        });
        Ok(Arc::new(Self {
            session,
            mode: config.node_mode(),
            shutdown,
            connection,
            domain,
            timeout: config.node_options().timing.registration_timeout(),
            alive: Mutex::new(Some(alive)),
            departures,
            _departures: departed,
            _readers: readers,
            reliable,
            closing,
            subscribers,
            closed,
            links,
            _link_events: link_events,
        }))
    }
    fn check_alive(&self) -> Result<()> {
        ensure!(!self.shutdown.is_cancelled(), "pub/sub node is shut down");
        Ok(())
    }
    async fn fail(&self, message: &str) {
        torpedo(&self.session, self.domain, message).await;
        self.shutdown.cancel();
    }
    /// Shut down on purpose and wait until the session is closed.
    pub(crate) async fn close(&self) {
        // A link that comes up while the session closes keeps the transport
        // to a peer open, and the peer then keeps the tokens of this node.
        // The withdrawn token reaches the peer before that.
        drop(self.alive.lock().unwrap().take());
        self.closing.cancel();
        self.shutdown.cancel();
        self.closed.cancelled().await;
    }
    async fn tokens(&self, selector: String, policy: TokenQuery) -> Result<HashSet<String>> {
        self.check_alive()?;
        let replies = self
            .session
            .liveliness()
            .get(selector)
            .timeout(self.timeout)
            .await
            .map_err(ze)?;
        let mut tokens = HashSet::new();
        while let Ok(reply) = replies.recv_async().await {
            let result = reply.result();
            match result.as_ref() {
                Ok(sample) => {
                    tokens.insert(sample.key_expr().to_string());
                }
                // A growing mesh may not finalize all discovery replies within
                // the budget. Keep the observations we have; later liveliness
                // events still enforce subscriber QoS compatibility.
                Err(error)
                    if matches!(policy, TokenQuery::Observed)
                        && error.payload().to_bytes().as_ref() == b"Timeout" => {}
                Err(error) => return Err(ze(error)),
            }
        }
        Ok(tokens)
    }
}

#[derive(Debug)]
struct PublisherState {
    node: Arc<PeerNode>,
    key: String,
    writer: String,
    qos: Qos,
    publisher: zenoh::pubsub::Publisher<'static>,
    _alive: zenoh::liveliness::LivelinessToken,
    _cache_alive: Option<zenoh::liveliness::LivelinessToken>,
    stop: CancellationToken,
    sequence: AtomicU64,
    /// Serializes concurrent calls through clones to keep per-writer ordering,
    /// and holds the send buffer for reuse.
    serial: tokio::sync::Mutex<Option<AlignedVec>>,
    retained: Arc<Mutex<Option<ZBytes>>>,
    /// Readers whose queryable this node knows, and the number of link
    /// removals when they were found. A link that goes takes the queryables
    /// of its peer along.
    reachable: Mutex<(u64, HashSet<String>)>,
}
impl Drop for PublisherState {
    fn drop(&mut self) {
        self.stop.cancel();
        if self.qos.reliability_mode() == Reliability::Reliable {
            let mut reliable = self.node.reliable.lock().unwrap();
            if let Some(count) = reliable.get_mut(&self.key) {
                *count -= 1;
                if *count == 0 {
                    reliable.remove(&self.key);
                }
            }
        }
    }
}
#[derive(Debug)]
pub struct PeerPublisher<T> {
    state: Arc<PublisherState>,
    _type: PhantomData<fn() -> T>,
}
impl<T> Clone for PeerPublisher<T> {
    fn clone(&self) -> Self {
        Self {
            state: Arc::clone(&self.state),
            _type: PhantomData,
        }
    }
}
impl<T: Sendable> PeerPublisher<T> {
    pub(crate) async fn create(node: Arc<PeerNode>, topic: String, qos: Qos) -> Result<Self> {
        node.check_alive()?;
        ensure!(!topic.is_empty(), "topic must not be empty");
        let key = topic_key::<T>(node.domain, &topic);
        if qos_code(qos) == 0
            && !node
                .tokens(format!("{key}/readers/*/1"), TokenQuery::Observed)
                .await?
                .is_empty()
        {
            bail!("BestEffort publisher cannot satisfy a Reliable subscriber on {topic}");
        }
        let writer = identifier(&node.session);
        let publisher = node
            .session
            .declare_publisher(format!("{key}/data"))
            .congestion_control(qos.congestion_control())
            .reliability(qos.reliability())
            .await
            .map_err(ze)?;
        let stop = node.shutdown.child_token();
        let retained = Arc::new(Mutex::new(None::<ZBytes>));
        let cache_alive = if qos.is_transient_local() {
            let cache_key = format!("{key}/cache/{writer}");
            let cache = node
                .session
                .declare_queryable(cache_key.clone())
                .await
                .map_err(ze)?;
            let last = Arc::clone(&retained);
            let quit = stop.clone();
            tokio::spawn(async move {
                loop {
                    tokio::select! {
                        _ = quit.cancelled() => break,
                        result = cache.recv_async() => {
                            let Ok(query) = result else { break; };
                            let bytes = last.lock().unwrap().clone();
                            if let Some(bytes) = bytes { let _ = query.reply(cache_key.clone(), bytes).await; }
                        }
                    }
                }
            });
            Some(
                node.session
                    .liveliness()
                    .declare_token(format!("{key}/caches/{writer}"))
                    .await
                    .map_err(ze)?,
            )
        } else {
            None
        };
        let alive = node
            .session
            .liveliness()
            .declare_token(format!("{key}/writers/{writer}/{}", qos_code(qos)))
            .await
            .map_err(ze)?;
        if qos.reliability_mode() == Reliability::Reliable {
            *node
                .reliable
                .lock()
                .unwrap()
                .entry(key.clone())
                .or_default() += 1;
        }
        Ok(Self {
            state: Arc::new(PublisherState {
                node,
                key,
                writer,
                qos,
                publisher,
                _alive: alive,
                _cache_alive: cache_alive,
                stop,
                sequence: AtomicU64::new(0),
                serial: tokio::sync::Mutex::new(None),
                retained,
                reachable: Mutex::default(),
            }),
            _type: PhantomData,
        })
    }
    pub(crate) async fn subscriber_count(&self) -> Result<usize> {
        Ok(self
            .state
            .node
            .tokens(
                format!("{}/readers/*/*", self.state.key),
                TokenQuery::Observed,
            )
            .await?
            .len())
    }
    pub(crate) async fn publish(&self, value: &T) -> Result<()> {
        let state = &self.state;
        state.node.check_alive()?;
        let mut spare = state.serial.lock().await;
        let mut buffer = spare.take().unwrap_or_default();
        buffer.clear();
        let sample = Outgoing {
            writer: &state.writer,
            sequence: state.sequence.fetch_add(1, Ordering::Relaxed),
            qos: qos_code(state.qos),
            value,
        };
        let buffer = Arc::new(
            rkyv::api::high::to_bytes_in::<_, rkyv::rancor::Error>(&sample, buffer)
                .context("Cannot serialize pub/sub message")?,
        );
        let len = buffer.len();
        let bytes = ZBytes::from(bytes::Bytes::from_owner(SharedBuffer(buffer.clone())));
        let result = self.send(bytes).await;
        // Peer mode sends every sample over the network, so the transfer report
        // shows it as network traffic, in the same format as QUIC.
        if result.is_ok() {
            crate::transfer::network_sent(len);
        }
        // Zenoh copies the sample into its batches while sending, so the buffer
        // is normally ours again. It is not while a retained copy or a local
        // subscriber still holds it; the next publish then allocates.
        if let Ok(buffer) = Arc::try_unwrap(buffer) {
            *spare = Some(buffer);
        }
        result
    }
    async fn send(&self, bytes: ZBytes) -> Result<()> {
        let state = &self.state;
        if state.qos.is_transient_local() {
            *state.retained.lock().unwrap() = Some(bytes.clone());
        }
        if state.qos.reliability_mode() != Reliability::Reliable {
            // BestEffort drops on congestion; TryReliable uses Zenoh's bounded
            // reliable enqueue and returns any send-budget failure to the caller.
            tokio::time::timeout(state.node.timeout, state.publisher.put(bytes))
                .await
                .context("pub/sub send timed out")?
                .map_err(ze)?;
            return Ok(());
        }
        // Departures stay known until this delivery ends.
        let _sending = state.node.departures.sending();
        // A reader's token ends in its QoS code.
        let mut expected = HashSet::new();
        let mut lossy = Vec::new();
        for token in state
            .node
            .tokens(format!("{}/readers/*/*", state.key), TokenQuery::Complete)
            .await?
        {
            let (reader, qos) = token.rsplit_once('/').unwrap();
            if qos == "0" {
                lossy.push(reader.to_owned());
            } else {
                expected.insert(reader.to_owned());
            }
        }
        // The publisher serves a BestEffort reader best effort: its query
        // drops on a congested link, and nobody waits for its acknowledgement.
        for reader in &lossy {
            let sent = state
                .node
                .session
                .get(reader)
                .payload(bytes.clone())
                .congestion_control(zenoh::qos::CongestionControl::Drop)
                .timeout(state.node.timeout)
                .callback(|_| {})
                .await;
            if let Err(error) = sent {
                log::debug!("Sample for BestEffort reader {reader} not sent: {error}");
            }
        }
        if expected.is_empty() {
            return Ok(());
        }
        // One query reaches all readers. With BestEffort readers about, each
        // of the others gets a query of its own instead.
        let mut selectors = if lossy.is_empty() {
            vec![format!("{}/readers/*", state.key)]
        } else {
            expected.iter().cloned().collect()
        };
        let links = &state.node.links;
        let departures = &state.node.departures;
        let mut pending = expected;
        loop {
            reach(state, &pending).await?;
            // Reliable waits for its subscribers as long as they are alive. A
            // slow subscriber is alive. Zenoh ends a query once every reader
            // replied, dropped its queryable, or lost its link.
            let links_before = links.lost();
            let mut queries = Vec::with_capacity(selectors.len());
            for selector in &selectors {
                // Replies that come after the last expected one go nowhere.
                let (reply, replies) = tokio::sync::mpsc::unbounded_channel();
                state
                    .node
                    .session
                    .get(selector)
                    .payload(bytes.clone())
                    .target(QueryTarget::All)
                    .consolidation(ConsolidationMode::None)
                    .timeout(NO_DEADLINE)
                    .callback(move |answer| {
                        let _ = reply.send(answer);
                    })
                    .await
                    .map_err(ze)?;
                queries.push(replies);
            }
            let collect = async {
                let mut acknowledged = HashSet::new();
                let mut lost_link = false;
                'queries: for replies in &mut queries {
                    while !pending.is_subset(&acknowledged) {
                        let lost = links.changed.notified();
                        tokio::pin!(lost);
                        lost.as_mut().enable();
                        // A reader whose node lost a reliable link does not
                        // answer, as what the link carried is gone.
                        let waiting = pending.difference(&acknowledged);
                        if links.lost_since(&links_before, waiting) {
                            log::debug!("Reliable sample on {} lost a link to a reader", state.key);
                            lost_link = true;
                            break 'queries;
                        }
                        tokio::select! {
                            reply = replies.recv() => {
                                let Some(reply) = reply else { break };
                                match reply.result() {
                                    Ok(sample) => {
                                        acknowledged.insert(sample.key_expr().to_string());
                                    }
                                    Err(error) => log::debug!(
                                        "Reliable sample on {} got an error reply: {}",
                                        state.key,
                                        error.payload().try_to_string().unwrap_or_default()
                                    ),
                                }
                            }
                            _ = &mut lost => {}
                        }
                    }
                }
                (acknowledged, lost_link)
            };
            let (acknowledged, lost_link) = tokio::select! {
                _ = state.node.shutdown.cancelled() => bail!("pub/sub node is shut down"),
                collected = without_deadline(collect, &state.key, state.node.timeout) => collected,
            };
            // A reader without an acknowledgement that announced it left ended
            // on purpose and counts as served.
            pending.retain(|reader| !acknowledged.contains(reader) && !departures.has_left(reader));
            if pending.is_empty() {
                return Ok(());
            }
            if !lost_link {
                log::debug!(
                    "Reliable sample on {}: acknowledged {acknowledged:?}, missing {pending:?}",
                    state.key
                );
                let message = format!(
                    "Reliable delivery missing {} subscriber acknowledgements",
                    pending.len()
                );
                state.node.fail(&message).await;
                bail!(message);
            }
            // The sample went with a link, and its readers are still there.
            // They get it again once a link reaches them. A reader drops a
            // sample it has and acknowledges it again.
            selectors = pending.iter().cloned().collect();
        }
    }
}

/// Wait until a link carries reliable traffic to every remote reader of
/// `readers` that has not left, and its queryable is known.
async fn reach(state: &PublisherState, readers: &HashSet<String>) -> Result<()> {
    let links = &state.node.links;
    let own = state.node.session.zid().to_string();
    let departures = &state.node.departures;
    // A peer learns the readers of another peer through any peer, but a
    // query reaches only the readers of peers it has a link to. Zenoh also
    // sends reliable traffic over a UDP link while a peer has no other, and a
    // lost message is never resent.
    let linked = async {
        loop {
            let changed = links.changed.notified();
            tokio::pin!(changed);
            changed.as_mut().enable();
            if links.reach(
                readers
                    .iter()
                    .filter(|reader| reader_zid(reader) != own && !departures.has_left(*reader)),
            ) {
                break;
            }
            changed.await;
        }
    };
    tokio::select! {
        _ = state.node.shutdown.cancelled() => bail!("pub/sub node is shut down"),
        () = without_deadline(linked, &state.key, state.node.timeout) => {}
    }
    // The token of a reader can come before its queryable, and a query
    // reaches only the queryables this node knows.
    let removals = links.removals();
    let unknown: Vec<String> = {
        let mut reachable = state.reachable.lock().unwrap();
        if reachable.0 != removals {
            *reachable = (removals, HashSet::new());
        }
        readers
            .iter()
            .filter(|reader| reader_zid(reader) != own && !reachable.1.contains(*reader))
            .cloned()
            .collect()
    };
    for reader in unknown {
        let known = async {
            let querier = state
                .node
                .session
                .declare_querier(reader.clone())
                .await
                .map_err(ze)?;
            let matching = querier.matching_listener().await.map_err(ze)?;
            loop {
                let changed = links.changed.notified();
                tokio::pin!(changed);
                changed.as_mut().enable();
                if departures.has_left(&reader) {
                    return Ok(false);
                }
                if querier.matching_status().await.map_err(ze)?.matching() {
                    return Ok(true);
                }
                tokio::select! {
                    status = matching.recv_async() => {
                        if status.is_err() {
                            return Ok(false);
                        }
                    }
                    _ = &mut changed => {}
                }
            }
        };
        let known: Result<bool> = tokio::select! {
            _ = state.node.shutdown.cancelled() => bail!("pub/sub node is shut down"),
            known = without_deadline(known, &state.key, state.node.timeout) => known,
        };
        if known? {
            state.reachable.lock().unwrap().1.insert(reader);
        }
    }
    Ok(())
}

#[derive(Debug)]
pub struct PeerSubscriber<T: Sendable> {
    _node: Arc<PeerNode>,
    chan: tokio::sync::mpsc::Receiver<ArchivedMessage<T>>,
    stop: CancellationToken,
}
impl<T: Sendable> Drop for PeerSubscriber<T> {
    fn drop(&mut self) {
        self.stop.cancel();
    }
}

/// Check a received sample and pass it to the subscriber's queue, unless its
/// writer sent a newer one already (`Ok(false)`). Shared by both peer transports.
pub(crate) async fn enqueue<'a, T: Sendable>(
    scratch: &mut AlignedVec,
    slices: impl IntoIterator<Item = &'a [u8]>,
    qos: Qos,
    seen: &mut HashMap<String, u64>,
    sender: &tokio::sync::mpsc::Sender<ArchivedMessage<T>>,
    stop: &CancellationToken,
) -> Result<bool> {
    // The envelope is only read here, so its buffer is reused across samples.
    scratch.clear();
    for slice in slices {
        scratch.extend_from_slice(slice);
    }
    let sample = rkyv::access::<ArchivedWireSample, rkyv::rancor::Error>(scratch)
        .context("Invalid pub/sub envelope")?;
    let sequence = sample.sequence.to_native();
    if qos.expects_reliable_delivery() && sample.qos == 0 {
        bail!("BestEffort publisher cannot satisfy a reliable subscriber");
    }
    if seen
        .get(sample.writer.as_str())
        .is_some_and(|last| *last >= sequence)
    {
        return Ok(false);
    }
    let message = ArchivedMessage::from_aligned_bytes(aligned(
        sample.payload.len(),
        [sample.payload.as_slice()],
    ))?;
    if qos.reliability_mode() == Reliability::BestEffort {
        match sender.try_send(message) {
            Ok(()) | Err(tokio::sync::mpsc::error::TrySendError::Full(_)) => {}
            Err(tokio::sync::mpsc::error::TrySendError::Closed(_)) => bail!("subscriber closed"),
        }
    } else {
        tokio::select! {
            _ = stop.cancelled() => bail!("subscriber shut down"),
            result = sender.send(message) => result.map_err(|_| anyhow!("subscriber closed"))?,
        }
    }
    seen.insert(sample.writer.to_string(), sequence);
    Ok(true)
}

impl<T: Sendable> PeerSubscriber<T> {
    pub(crate) async fn create(
        node: Arc<PeerNode>,
        topic: String,
        queue_size: usize,
        qos: Qos,
    ) -> Result<Self> {
        node.check_alive()?;
        ensure!(queue_size > 0, "subscriber queue size must be positive");
        ensure!(!topic.is_empty(), "topic must not be empty");
        let key = topic_key::<T>(node.domain, &topic);
        if qos.expects_reliable_delivery()
            && !node
                .tokens(format!("{key}/writers/*/0"), TokenQuery::Observed)
                .await?
                .is_empty()
        {
            bail!("BestEffort publisher cannot satisfy a reliable subscriber on {topic}");
        }
        let reader_key = format!("{key}/readers/{}", identifier(&node.session));
        let subscriber = node
            .session
            .declare_subscriber(format!("{key}/data"))
            .await
            .map_err(ze)?;
        let queryable = node
            .session
            .declare_queryable(reader_key.clone())
            .await
            .map_err(ze)?;
        let token = node
            .session
            .liveliness()
            .declare_token(format!("{reader_key}/{}", qos_code(qos)))
            .await
            .map_err(ze)?;
        let writers = node
            .session
            .liveliness()
            .declare_subscriber(format!("{key}/writers/*/*"))
            .history(true)
            .await
            .map_err(ze)?;
        // Only retained writers advertise caches. Querying every volatile
        // writer on discovery turns a swarm launch into an all-to-all storm.
        let caches = node
            .session
            .liveliness()
            .declare_subscriber(format!("{key}/caches/*"))
            .history(true)
            .await
            .map_err(ze)?;
        let (snapshot_tx, mut snapshot_rx) = tokio::sync::mpsc::channel::<ZBytes>(32);
        let session_for_cache = Arc::clone(&node.session);
        let cache_timeout = node.timeout;
        let left = left_key(node.domain);
        let session = Arc::clone(&node.session);
        let (tx, chan) = tokio::sync::mpsc::channel(queue_size);
        let stop = node.shutdown.child_token();
        let quit = stop.clone();
        let (shutdown, closing) = (node.shutdown.clone(), node.closing.clone());
        node.subscribers.spawn(async move {
            let mut seen = HashMap::new();
            let mut scratch = AlignedVec::new();
            // A subscriber ends on purpose unless its node fails.
            let on_purpose = || !shutdown.is_cancelled() || closing.is_cancelled();
            // Whether the subscriber was dropped, or its node shut down.
            let ended = || quit.is_cancelled() || tx.is_closed();
            loop {
                tokio::select! {
                    _ = quit.cancelled() => break,
                    _ = tx.closed() => break,
                    result = writers.recv_async() => {
                        let Ok(sample) = result else { break; };
                        if sample.kind() == SampleKind::Put && qos.expects_reliable_delivery() && sample.key_expr().as_str().ends_with("/0") {
                            log::warn!("BestEffort publisher cannot satisfy a reliable subscriber"); break;
                        }
                        if sample.kind() == SampleKind::Delete
                            && let Some(writer) = sample.key_expr().as_str().rsplit('/').nth(1) { seen.remove(writer); }
                    },
                    result = caches.recv_async() => {
                        let Ok(sample) = result else { break; };
                        if sample.kind() == SampleKind::Put {
                            // Cache availability is announced after declaring the
                            // queryable. History covers existing retained writers;
                            // new announcements cover writers discovered later.
                            // Sequence numbers deduplicate overlap with live data.
                            if let Some(writer) = sample.key_expr().as_str().rsplit('/').next() {
                                let cache_key = format!("{key}/cache/{writer}");
                                let session = Arc::clone(&session_for_cache);
                                let sender = snapshot_tx.clone();
                                let stop = quit.clone();
                                tokio::spawn(async move {
                                    // Replies after the subscriber stopped go nowhere.
                                    let (reply, mut replies) = tokio::sync::mpsc::unbounded_channel();
                                    let asked = session.get(cache_key).target(QueryTarget::All)
                                        .consolidation(ConsolidationMode::None).timeout(cache_timeout)
                                        .callback(move |answer| { let _ = reply.send(answer); }).await;
                                    if asked.is_err() { return; }
                                    loop {
                                        tokio::select! {
                                            _ = stop.cancelled() => break,
                                            result = replies.recv() => {
                                                let Some(reply) = result else { break; };
                                                if let Ok(sample) = reply.result() {
                                                    tokio::select! {
                                                        _ = stop.cancelled() => break,
                                                        result = sender.send(sample.payload().clone()) => if result.is_err() { break; },
                                                    }
                                                }
                                            }
                                        }
                                    }
                                });
                            }
                        }
                    },
                    Some(bytes) = snapshot_rx.recv() => {
                        if let Err(error) = enqueue(&mut scratch, bytes.slices(), qos, &mut seen, &tx, &quit).await {
                            if ended() { break; }
                            log::warn!("Discovered retained sample rejected: {error}"); break;
                        }
                    },
                    result = subscriber.recv_async() => {
                        let Ok(sample) = result else { break; };
                        crate::transfer::zenoh_received(sample.payload());
                        if let Err(error) = enqueue(&mut scratch, sample.payload().slices(), qos, &mut seen, &tx, &quit).await {
                            if ended() { break; }
                            log::warn!("Peer sample rejected: {error}"); break;
                        }
                    },
                    result = queryable.recv_async() => {
                        let Ok(query) = result else { break; };
                        if let Some(bytes) = query.payload() {
                            crate::transfer::zenoh_received(bytes);
                            match enqueue(&mut scratch, bytes.slices(), qos, &mut seen, &tx, &quit).await {
                                Ok(_) => { let _ = query.reply(reader_key.clone(), Vec::<u8>::new()).await; },
                                // Closed while the sample waited for room:
                                // served, unless the node fails.
                                Err(_) if ended() && on_purpose() => {
                                    let _ = query.reply(reader_key.clone(), Vec::<u8>::new()).await;
                                    break;
                                }
                                Err(error) => { let _ = query.reply_err(error.to_string()).await; }
                            }
                        }
                    }
                }
            }
            let mut departure = None;
            if on_purpose() {
                match session
                    .liveliness()
                    .declare_token(format!("{left}/{reader_key}"))
                    .await
                {
                    Ok(token) => departure = Some(token),
                    Err(error) => log::debug!("Departure of {reader_key} not announced: {error}"),
                }
            }
            drop(token);
            drop(queryable);
            drop(departure);
        });
        Ok(Self {
            _node: node,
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
mod tests {
    use super::*;

    #[test]
    fn a_departure_stays_while_a_delivery_is_in_flight() {
        let departures = Arc::new(Departures::default());
        departures.left(1);
        let sending = departures.sending();
        assert!(departures.gone(&1));
        assert!(departures.has_left(&1));
        drop(sending);
        assert!(!departures.has_left(&1));
    }

    #[test]
    fn a_departure_goes_once_gone_without_deliveries() {
        let departures = Arc::new(Departures::default());
        departures.left(1);
        assert!(departures.has_left(&1));
        assert!(departures.gone(&1));
        assert!(!departures.has_left(&1));
        // A reader that never announced its departure crashed.
        assert!(!departures.gone(&2));
    }

    #[test]
    fn only_losing_the_first_streamed_link_loses_reliable_traffic() {
        let links = Links {
            with_udp: true,
            ..Links::default()
        };
        let reader = "minot/0/pubsub/v1/topics/a/b/readers/peer_1".to_owned();
        assert!(!links.reach([&reader]));
        links.datagram_added("peer".into());
        assert!(!links.reach([&reader]));
        links.added("peer".into(), "first".into());
        links.added("peer".into(), "duplicate".into());
        assert!(links.reach([&reader]));
        let before = links.lost();
        links.removed("peer".into(), "duplicate");
        assert!(!links.lost_since(&before, [&reader]));
        links.removed("peer".into(), "first");
        assert!(links.lost_since(&before, [&reader]));
        assert!(!links.reach([&reader]));
    }

    #[test]
    fn without_udp_endpoints_any_link_reaches_a_reader() {
        let links = Links::default();
        let reader = "minot/0/pubsub/v1/topics/a/b/readers/peer_1".to_owned();
        assert!(!links.reach([&reader]));
        links.datagram_added("peer".into());
        assert!(links.reach([&reader]));
        links.datagram_removed("peer");
        assert!(!links.reach([&reader]));
    }

    #[test]
    fn tcp_goes_with_unicast_udp_endpoints_of_a_fixed_port() {
        assert_eq!(
            with_tcp(vec!["udp/10.0.0.1:7447".into()]),
            ["tcp/10.0.0.1:7447", "udp/10.0.0.1:7447"]
        );
        assert_eq!(
            with_tcp(vec!["udp/[::1]:7447#iface=eth0".into()]),
            ["tcp/[::1]:7447", "udp/[::1]:7447#iface=eth0"]
        );
        assert_eq!(with_tcp(vec!["udp/0.0.0.0:0".into()]), ["udp/0.0.0.0:0"]);
        assert_eq!(
            with_tcp(vec!["udp/224.0.0.224:7446".into()]),
            ["udp/224.0.0.224:7446"]
        );
        assert_eq!(with_tcp(vec!["tcp/host:7447".into()]), ["tcp/host:7447"]);
    }

    #[derive(rkyv::Archive, rkyv::Serialize, rkyv::Deserialize, Debug, PartialEq)]
    struct Cloud {
        frame_id: String,
        width: u32,
        stamp: u64,
        fields: Vec<(String, u8)>,
        data: Vec<u8>,
    }

    #[test]
    fn one_pass_envelope_matches_nested_serialization() {
        let value = Cloud {
            frame_id: "drone_7/1234".into(),
            width: 100_000,
            stamp: 1_700_000_000_123,
            fields: vec![("x".into(), 7), ("intensity".into(), 7)],
            data: (0..1_600_003u32).map(|i| (i * 31) as u8).collect(),
        };
        let nested = rkyv::to_bytes::<rkyv::rancor::Error>(&value).unwrap();
        // Reused buffers start dirty and too small or too large.
        for start in [AlignedVec::<16>::new(), AlignedVec::with_capacity(4 << 20)] {
            for writer in ["w", "a_writer_name_longer_than_inline"] {
                let mut buffer = start.clone();
                buffer.extend_from_slice(b"stale");
                buffer.clear();
                let sample = Outgoing {
                    writer,
                    sequence: 42,
                    qos: 2,
                    value: &value,
                };
                let wire = rkyv::api::high::to_bytes_in::<_, rkyv::rancor::Error>(&sample, buffer)
                    .unwrap();
                // Old readers deserialize the envelope.
                let old = rkyv::from_bytes::<WireSample, rkyv::rancor::Error>(&wire).unwrap();
                assert_eq!(old.writer, writer);
                assert_eq!(old.sequence, 42);
                assert_eq!(old.qos, 2);
                assert_eq!(old.payload, nested.as_slice());
                let message = ArchivedMessage::<Cloud>::from_aligned_bytes(aligned(
                    old.payload.len(),
                    [old.payload.as_slice()],
                ))
                .unwrap();
                assert_eq!(message.deserialize().unwrap(), value);
            }
        }
        // New readers accept envelopes from old writers.
        let old = WireSample {
            writer: "old".into(),
            sequence: 1,
            qos: 0,
            payload: nested.to_vec(),
        };
        let wire = rkyv::to_bytes::<rkyv::rancor::Error>(&old).unwrap();
        let sample = rkyv::access::<ArchivedWireSample, rkyv::rancor::Error>(&wire).unwrap();
        assert_eq!(sample.payload.as_slice(), nested.as_slice());
    }
}
