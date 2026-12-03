//! Minot nodes on emulated network links.
//!
//! Every node runs as a process of its own, in a network and PID namespace of
//! its own, so the nodes see each other as separate machines. All nodes hang
//! off one bridge. Each node's link to
//! the bridge carries a [`LinkSpec`], applied by `tc netem` in both
//! directions.
//!
//! The namespaces need no root: a test re-runs itself in a user namespace with
//! [`in_netns`]. That needs `unshare` and `nsenter` from util-linux, `ip` and
//! `tc` from iproute2, and a kernel that lets users create user namespaces.
//!
//! A scenario runs once per [`Backend`] and reduces what the user sees to
//! [`Facts`]. [`same_for_all`] fails on any fact that differs between backends.

use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    io::{BufRead, BufReader, Write},
    process::{Child, ChildStdin, Command, Stdio},
    sync::{Arc, Condvar, Mutex},
    time::{Duration, Instant},
};

/// A transport and the way its nodes find each other.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Backend {
    /// QUIC, with the first node as the bootstrap peer of the others.
    Quic,
    /// QUIC, with multicast discovery.
    QuicMulticast,
    /// Zenoh over TCP, with the first node as the bootstrap peer.
    ZenohTcp,
    /// Zenoh over UDP, with the first node as the bootstrap peer.
    ZenohUdp,
    /// Zenoh as configured by default: multicast discovery, and a TCP and a
    /// UDP link between every two peers.
    ZenohMultilink,
}

impl Backend {
    pub const ALL: [Backend; 5] = [
        Backend::Quic,
        Backend::QuicMulticast,
        Backend::ZenohTcp,
        Backend::ZenohUdp,
        Backend::ZenohMultilink,
    ];
    /// The endpoint the node at `address` listens on, and that others use to
    /// bootstrap from it. `None` for discovery by multicast.
    fn endpoint(self, address: &str) -> Option<String> {
        match self {
            Backend::Quic => Some(format!("quic/{address}:7447")),
            Backend::ZenohTcp => Some(format!("tcp/{address}:7447")),
            Backend::ZenohUdp => Some(format!("udp/{address}:7447")),
            Backend::QuicMulticast | Backend::ZenohMultilink => None,
        }
    }
}

#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reliability {
    BestEffort,
    TryReliable,
    Reliable,
}

/// The message type of a topic. Nodes only match on the same type.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Payload {
    /// A sequence number and padding.
    #[default]
    Bytes,
    /// A bare sequence number, a type of its own.
    Number,
}

/// A subscriber's settings beyond the topic and its QoS.
#[derive(Serialize, Deserialize, Clone, Copy, Debug)]
pub struct SubscriberSpec {
    pub queue: usize,
    /// Takes nothing from its queue until [`Order::Resume`].
    pub paused: bool,
    pub payload: Payload,
}

impl Default for SubscriberSpec {
    fn default() -> Self {
        Self {
            queue: 1000,
            paused: false,
            payload: Payload::Bytes,
        }
    }
}

/// An order to a node process.
#[derive(Serialize, Deserialize, Debug)]
pub enum Order {
    Start {
        backend: Backend,
        name: String,
        /// The node's own QoS mode. A Reliable node that disappears shuts
        /// the others down.
        mode: Reliability,
        listen: Option<String>,
        peers: Vec<String>,
    },
    Subscribe {
        id: u32,
        topic: String,
        qos: Reliability,
        spec: SubscriberSpec,
    },
    /// Start taking from a paused subscriber's queue.
    Resume { id: u32 },
    /// Drop the subscriber.
    Unsubscribe { id: u32 },
    Publisher {
        id: u32,
        topic: String,
        qos: Reliability,
        /// Transient local: late subscribers get the last sample.
        retained: bool,
        payload: Payload,
    },
    /// Drop the publisher.
    DropPublisher { id: u32 },
    WaitSubscribers {
        id: u32,
        count: usize,
        timeout_ms: u64,
    },
    /// Publish `count` samples numbered from `first`, `size` bytes each, one
    /// every `interval_ms`. Runs in the background and reports every result.
    Publish {
        id: u32,
        first: u64,
        count: u64,
        size: usize,
        interval_ms: u64,
    },
    /// `Node::close`.
    Close,
    /// Cancel the node's shutdown token, without waiting.
    Shutdown,
}

/// A command and the number its [`Event::Done`] answers to.
#[derive(Serialize, Deserialize, Debug)]
pub struct Request {
    pub req: u64,
    pub command: Order,
}

/// What a node process reports.
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub enum Event {
    /// The node process runs, so `unshare` has made its namespaces.
    Ready,
    Done {
        req: u64,
        error: Option<String>,
    },
    Published {
        id: u32,
        seq: u64,
        error: Option<String>,
    },
    PublishDone {
        id: u32,
    },
    Received {
        id: u32,
        seq: u64,
    },
    /// The subscriber's stream ended.
    SubscriptionEnded {
        id: u32,
    },
    /// The node shut down, by itself or by `close`.
    Shutdown,
}

/// Link conditions in each direction between a node and the bridge. Traffic
/// between two nodes passes both of their links.
#[derive(Clone, Copy, Debug, Default)]
pub struct LinkSpec {
    pub delay_ms: u32,
    pub jitter_ms: u32,
    pub loss_percent: f32,
    /// Correlation of successive losses, which makes them come in bursts.
    pub loss_correlation_percent: f32,
    /// Zero for no limit.
    pub rate_kbit: u32,
}

impl LinkSpec {
    /// A loopback-fast link.
    pub fn clean() -> Self {
        Self::default()
    }
    /// A busy WiFi link: some delay and jitter, losses in bursts.
    pub fn wifi() -> Self {
        Self {
            delay_ms: 4,
            jitter_ms: 3,
            loss_percent: 2.0,
            loss_correlation_percent: 25.0,
            rate_kbit: 50_000,
        }
    }
    /// Out of range: nothing gets through.
    pub fn outage() -> Self {
        Self {
            loss_percent: 100.0,
            ..Self::default()
        }
    }
    fn netem(&self) -> Vec<String> {
        let mut args = vec!["netem".to_owned()];
        if self.delay_ms > 0 || self.jitter_ms > 0 {
            args.extend(["delay".into(), format!("{}ms", self.delay_ms)]);
            if self.jitter_ms > 0 {
                // Jitter without reordering, as a WiFi link keeps order.
                args.extend([
                    format!("{}ms", self.jitter_ms),
                    "distribution".into(),
                    "normal".into(),
                ]);
            }
        }
        if self.loss_percent > 0.0 {
            args.extend(["loss".into(), format!("{}%", self.loss_percent)]);
            if self.loss_correlation_percent > 0.0 {
                args.push(format!("{}%", self.loss_correlation_percent));
            }
        }
        if self.rate_kbit > 0 {
            args.extend(["rate".into(), format!("{}kbit", self.rate_kbit)]);
        }
        args.extend(["limit".into(), "10000".into()]);
        args
    }
}

/// Run `body` inside a fresh user and network namespace, where it builds
/// links and spawns nodes. A test calls this with its own name: the test
/// binary runs that one test again inside the namespace.
pub fn in_netns(test: &str, body: impl FnOnce()) {
    const INSIDE: &str = "MINOT_NETSIM_INSIDE";
    if std::env::var_os(INSIDE).is_some() {
        body();
        return;
    }
    let exe = std::env::current_exe().expect("test binary path");
    let output = Command::new("unshare")
        .args(["--user", "--map-root-user", "--net", "--"])
        .arg(exe)
        .args([test, "--exact", "--nocapture", "--test-threads", "1"])
        .env(INSIDE, "1")
        .stdin(Stdio::null())
        .output()
        .expect("unshare from util-linux must be installed");
    // The test harness captures what goes through `print!`, so the facts and
    // the node logs show only for a failed test or with `--nocapture`.
    print!("{}", String::from_utf8_lossy(&output.stdout));
    print!("{}", String::from_utf8_lossy(&output.stderr));
    let status = output.status;
    assert!(
        status.success(),
        "{test} failed inside its network namespace ({status}). If unshare itself \
         failed, the kernel does not allow user namespaces: on Ubuntu 24.04 run \
         `sudo sysctl -w kernel.apparmor_restrict_unprivileged_userns=0`."
    );
}

/// `netsim-node`, which cargo builds next to the test binaries for the tests
/// of this crate.
fn node_binary() -> std::path::PathBuf {
    let exe = std::env::current_exe().expect("test binary path");
    let dir = exe
        .parent()
        .and_then(|deps| deps.parent())
        .expect("target directory");
    dir.join("netsim-node")
}

fn run(program: &str, args: &[&str]) {
    let output = Command::new(program)
        .args(args)
        .output()
        .unwrap_or_else(|error| panic!("{program} must be installed: {error}"));
    assert!(
        output.status.success(),
        "{program} {}: {}",
        args.join(" "),
        String::from_utf8_lossy(&output.stderr)
    );
}

/// The bridge and the nodes on it. Build it inside [`in_netns`].
pub struct Net {
    backend: Backend,
    nodes: usize,
    /// Tells the interfaces of this net apart from those of an earlier one,
    /// which the kernel removes in the background.
    id: usize,
    bridge: String,
}

impl Net {
    pub fn new(backend: Backend) -> Self {
        static NETS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
        let id = NETS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let bridge = format!("br{id}");
        run("ip", &["link", "set", "lo", "up"]);
        // Without snooping the bridge passes multicast to every node, so
        // discovery works without an IGMP querier.
        run(
            "ip",
            &[
                "link",
                "add",
                &bridge,
                "type",
                "bridge",
                "mcast_snooping",
                "0",
            ],
        );
        run("ip", &["link", "set", &bridge, "up"]);
        Self {
            backend,
            nodes: 0,
            id,
            bridge,
        }
    }
    pub fn backend(&self) -> Backend {
        self.backend
    }

    /// Start a node on a link to the bridge. A node of a backend with a
    /// bootstrap peer uses the first node.
    pub fn node(&mut self, name: &str, link: LinkSpec) -> NodeProc {
        self.nodes += 1;
        let index = self.nodes;
        let address = format!("10.77.0.{index}");
        let mut child = Command::new("unshare")
            .args(["--net", "--pid", "--fork", "--kill-child", "--"])
            .arg(node_binary())
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("node process");
        let events = Arc::new((Mutex::new(Vec::new()), Condvar::new()));
        let stdout = child.stdout.take().unwrap();
        let record = Arc::clone(&events);
        let label = name.to_owned();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else { break };
                match serde_json::from_str::<Event>(&line) {
                    Ok(event) => {
                        let (list, changed) = &*record;
                        list.lock().unwrap().push(event);
                        changed.notify_all();
                    }
                    Err(_) => eprintln!("[{label}] {line}"),
                }
            }
        });
        let ready = {
            let (list, changed) = &*events;
            let list = list.lock().unwrap();
            let (list, _) = changed
                .wait_timeout_while(list, Duration::from_secs(10), |list| {
                    !list.contains(&Event::Ready)
                })
                .unwrap();
            list.contains(&Event::Ready)
        };
        assert!(ready, "{name} did not start");
        // `unshare` itself runs in the node's network namespace.
        let pid = child.id().to_string();
        let host = format!("v{}h{index}", self.id);
        let inner = format!("v{}n{index}", self.id);
        run(
            "ip",
            &["link", "add", &host, "type", "veth", "peer", "name", &inner],
        );
        run("ip", &["link", "set", &inner, "netns", &pid]);
        run("ip", &["link", "set", &host, "master", &self.bridge]);
        run("ip", &["link", "set", &host, "up"]);
        let inside = |args: &[&str]| {
            let mut all = vec!["-t", pid.as_str(), "-n"];
            all.extend_from_slice(args);
            run("nsenter", &all);
        };
        inside(&["ip", "link", "set", "lo", "up"]);
        inside(&["ip", "addr", "add", &format!("{address}/24"), "dev", &inner]);
        inside(&["ip", "link", "set", &inner, "up"]);
        inside(&["ip", "route", "add", "224.0.0.0/4", "dev", &inner]);

        let node = NodeProc {
            name: name.to_owned(),
            index,
            pid,
            host,
            inner,
            stdin: child.stdin.take().unwrap(),
            child,
            events,
            next: 1,
        };
        node.set_link(link);
        node
    }

    /// The order that starts the node with `index` (from 1) of this net.
    fn start_order(&self, name: &str, index: usize, mode: Reliability) -> Order {
        let listen = self.backend.endpoint(&format!("10.77.0.{index}"));
        let peers = match (index, self.backend.endpoint("10.77.0.1")) {
            (1, _) | (_, None) => Vec::new(),
            (_, Some(first)) => vec![first],
        };
        Order::Start {
            backend: self.backend,
            name: name.to_owned(),
            mode,
            listen,
            peers,
        }
    }

    /// Start the Minot node in `node`, in BestEffort mode.
    pub fn start(&self, node: &mut NodeProc) {
        self.start_in_mode(node, Reliability::BestEffort);
    }

    /// Start the Minot node in `node` in the node mode `mode`.
    pub fn start_in_mode(&self, node: &mut NodeProc, mode: Reliability) {
        let command = self.start_order(&node.name, node.index, mode);
        node.call(command, Duration::from_secs(10))
            .unwrap_or_else(|error| panic!("{} did not start: {error}", node.name));
    }
}

pub struct NodeProc {
    pub name: String,
    /// Its place on the bridge, from 1. Node 1 is the bootstrap peer.
    index: usize,
    pid: String,
    host: String,
    inner: String,
    stdin: ChildStdin,
    child: Child,
    events: Arc<(Mutex<Vec<Event>>, Condvar)>,
    next: u64,
}

impl NodeProc {
    /// Change this node's link, in both directions.
    pub fn set_link(&self, link: LinkSpec) {
        let netem = link.netem();
        let netem: Vec<&str> = netem.iter().map(String::as_str).collect();
        let mut args = vec!["qdisc", "replace", "dev", self.host.as_str(), "root"];
        args.extend_from_slice(&netem);
        run("tc", &args);
        let mut args = vec![
            "-t",
            self.pid.as_str(),
            "-n",
            "tc",
            "qdisc",
            "replace",
            "dev",
            self.inner.as_str(),
            "root",
        ];
        args.extend_from_slice(&netem);
        run("nsenter", &args);
    }

    fn send(&mut self, command: Order) -> u64 {
        let req = self.next;
        self.next += 1;
        let line = serde_json::to_string(&Request { req, command }).unwrap();
        writeln!(self.stdin, "{line}").expect("node process is running");
        self.stdin.flush().unwrap();
        req
    }

    /// Run a command and wait for its result.
    pub fn call(&mut self, command: Order, timeout: Duration) -> Result<(), String> {
        let req = self.send(command);
        let mut result = None;
        let found = self.wait(timeout, |events| {
            result = events.iter().find_map(|event| match event {
                Event::Done { req: done, error } if *done == req => Some(error.clone()),
                _ => None,
            });
            result.is_some()
        });
        if !found {
            return Err(format!("no answer within {timeout:?}"));
        }
        match result.flatten() {
            Some(error) => Err(error),
            None => Ok(()),
        }
    }

    /// Send a command without waiting for its result.
    pub fn cast(&mut self, command: Order) {
        self.send(command);
    }

    /// Wait until `done` holds for the events so far, at most `timeout`.
    pub fn wait(&self, timeout: Duration, mut done: impl FnMut(&[Event]) -> bool) -> bool {
        let deadline = Instant::now() + timeout;
        let (list, changed) = &*self.events;
        let mut events = list.lock().unwrap();
        loop {
            if done(&events) {
                return true;
            }
            let now = Instant::now();
            if now >= deadline {
                return false;
            }
            events = changed.wait_timeout(events, deadline - now).unwrap().0;
        }
    }

    pub fn events(&self) -> Vec<Event> {
        self.events.0.lock().unwrap().clone()
    }

    /// Wait until subscriber `id` has `count` samples, at most `timeout`.
    pub fn wait_received(&self, id: u32, count: usize, timeout: Duration) -> bool {
        self.wait(timeout, |events| {
            events
                .iter()
                .filter(|event| matches!(event, Event::Received { id: of, .. } if *of == id))
                .count()
                >= count
        })
    }

    /// Sequence numbers subscriber `id` received, in order of arrival.
    pub fn received(&self, id: u32) -> Vec<u64> {
        self.events()
            .iter()
            .filter_map(|event| match event {
                Event::Received { id: of, seq } if *of == id => Some(*seq),
                _ => None,
            })
            .collect()
    }

    /// Publish results of publisher `id`: sequence number and error.
    pub fn published(&self, id: u32) -> Vec<(u64, Option<String>)> {
        self.events()
            .iter()
            .filter_map(|event| match event {
                Event::Published { id: of, seq, error } if *of == id => Some((*seq, error.clone())),
                _ => None,
            })
            .collect()
    }

    pub fn wait_published(&self, id: u32, timeout: Duration) -> bool {
        self.wait(timeout, |events| {
            events.contains(&Event::PublishDone { id })
        })
    }

    pub fn has(&self, event: &Event) -> bool {
        self.events().contains(event)
    }

    /// Kill the node process.
    pub fn kill(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl Drop for NodeProc {
    fn drop(&mut self) {
        self.kill();
    }
}

/// What the user of one backend saw in a scenario, as named facts. A key that
/// starts with `~` is a measurement, such as a duration: it is shown for
/// every backend but not compared.
pub type Facts = BTreeMap<String, String>;

/// Record how long something took, as a measurement.
pub fn measure(facts: &mut Facts, what: &str, took: Duration) {
    facts.insert(format!("~ {what}"), format!("{:.1} s", took.as_secs_f64()));
}

/// Facts about a stream of received sequence numbers, against the `sent`
/// ones. `reliable` adds the facts of a stream that must not lose any: that
/// it has no gaps, and whether it got everything. How far a stream got
/// before a failure depends on timing, so it is no fact.
pub fn stream_facts(
    prefix: &str,
    sent: &[u64],
    received: &[u64],
    reliable: bool,
    facts: &mut Facts,
) {
    let ordered = received.windows(2).all(|pair| pair[0] < pair[1]);
    let known = received.iter().all(|seq| sent.contains(seq));
    facts.insert(
        format!("{prefix} in order without duplicates"),
        ordered.to_string(),
    );
    facts.insert(format!("{prefix} only sent samples"), known.to_string());
    facts.insert(
        format!("{prefix} got any"),
        (!received.is_empty()).to_string(),
    );
    if reliable {
        let gapless = received.iter().zip(sent).all(|(got, sent)| got == sent);
        facts.insert(format!("{prefix} without gaps"), gapless.to_string());
        facts.insert(
            format!("{prefix} everything"),
            (received == sent).to_string(),
        );
    }
}

/// Facts about publish results.
pub fn publish_facts(
    prefix: &str,
    results: &[(u64, Option<String>)],
    expected: u64,
    facts: &mut Facts,
) {
    let errors = results.iter().filter(|(_, error)| error.is_some()).count();
    if let Some((seq, Some(error))) = results.iter().find(|(_, error)| error.is_some()) {
        facts.insert(
            format!("~ {prefix} first error"),
            format!("sample {seq}: {error}"),
        );
    }
    facts.insert(
        format!("{prefix} results reported"),
        (results.len() as u64 == expected).to_string(),
    );
    facts.insert(
        format!("{prefix} any publish error"),
        (errors > 0).to_string(),
    );
}

/// Run `scenario` on every backend, each on a fresh bridge, and fail if the
/// facts differ in any way. `MINOT_NETSIM_BACKENDS` takes a comma-separated
/// list of backends to run instead.
pub fn same_for_all(scenario: &str, run: impl Fn(&mut Net) -> Facts) {
    let mut all = Vec::new();
    // `MINOT_NETSIM_BACKENDS=ZenohTcp,Quic` runs only those, for debugging.
    let only = std::env::var("MINOT_NETSIM_BACKENDS").ok();
    let chosen = Backend::ALL.into_iter().filter(|backend| {
        only.as_ref().is_none_or(|only| {
            only.split(',')
                .any(|name| name.trim() == format!("{backend:?}"))
        })
    });
    for backend in chosen {
        let facts = {
            let mut net = Net::new(backend);
            let facts = run(&mut net);
            let _ = Command::new("ip")
                .args(["link", "del", &net.bridge])
                .status();
            facts
        };
        all.push((backend, facts));
    }
    let keys: std::collections::BTreeSet<&String> =
        all.iter().flat_map(|(_, facts)| facts.keys()).collect();
    let mut report = String::new();
    let mut differ = false;
    for key in keys {
        let values: Vec<String> = all
            .iter()
            .map(|(_, facts)| {
                facts
                    .get(key)
                    .cloned()
                    .unwrap_or_else(|| "<missing>".into())
            })
            .collect();
        let measured = key.starts_with('~');
        let same = measured || values.windows(2).all(|pair| pair[0] == pair[1]);
        differ |= !same;
        report.push_str(&format!("{} {key}\n", if same { " " } else { "!" }));
        let each = !same || measured || all.len() == 1;
        for ((backend, _), value) in all.iter().zip(&values) {
            if each {
                report.push_str(&format!("      {backend:?}: {value}\n"));
            }
        }
        if !each {
            report.push_str(&format!("      all: {}\n", values[0]));
        }
    }
    eprintln!("{scenario}\n{report}");
    assert!(
        !differ,
        "{scenario}: the backends differ, see the facts marked with !"
    );
}
