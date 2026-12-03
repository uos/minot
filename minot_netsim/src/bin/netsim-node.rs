//! One Minot node, driven by [`Request`]s on stdin. Reports [`Event`]s on
//! stdout, one JSON object per line.
use minot_netsim::{Backend, Event, Order, Payload, Reliability, Request, SubscriberSpec};
use mt_pubsub::{Node, NodeConfig, PeerTransport, Publisher, Qos, Subscriber};
use std::{collections::HashMap, time::Duration};
use tokio::io::{AsyncBufReadExt, BufReader};
use tokio::sync::{mpsc, watch};

/// A sample: its sequence number, then padding to the requested size.
type Sample = Vec<u8>;

fn started(node: &Option<Node>) -> anyhow::Result<&Node> {
    node.as_ref().ok_or_else(|| anyhow::anyhow!("not started"))
}

fn qos(reliability: Reliability) -> Qos {
    match reliability {
        Reliability::BestEffort => Qos::BestEffort,
        Reliability::TryReliable => Qos::TryReliable,
        Reliability::Reliable => Qos::Reliable,
    }
}

#[derive(Clone)]
enum AnyPublisher {
    Bytes(Publisher<Sample>),
    Number(Publisher<u64>),
}

impl AnyPublisher {
    async fn publish(&self, seq: u64, size: usize) -> anyhow::Result<()> {
        match self {
            AnyPublisher::Bytes(publisher) => {
                let mut sample = vec![0u8; size.max(8)];
                sample[..8].copy_from_slice(&seq.to_le_bytes());
                publisher.publish(&sample).await
            }
            AnyPublisher::Number(publisher) => publisher.publish(&seq).await,
        }
    }
    async fn wait(&self, count: usize, timeout: Duration) -> anyhow::Result<()> {
        match self {
            AnyPublisher::Bytes(publisher) => {
                publisher.wait_for_subscriber_count(count, timeout).await
            }
            AnyPublisher::Number(publisher) => {
                publisher.wait_for_subscriber_count(count, timeout).await
            }
        }
    }
}

/// A subscriber's reporting task, and the switch that lets a paused one read.
struct Reading {
    task: tokio::task::JoinHandle<()>,
    resume: watch::Sender<bool>,
}

fn read_bytes(
    id: u32,
    mut subscriber: Subscriber<Sample>,
    mut resumed: watch::Receiver<bool>,
    events: mpsc::UnboundedSender<Event>,
) -> tokio::task::JoinHandle<()> {
    tokio::spawn(async move {
        let _ = resumed.wait_for(|resumed| *resumed).await;
        while let Some(sample) = subscriber.next().await {
            let seq = u64::from_le_bytes(sample[..8].try_into().expect("8 bytes"));
            let _ = events.send(Event::Received { id, seq });
        }
        let _ = events.send(Event::SubscriptionEnded { id });
    })
}

fn read_numbers(
    id: u32,
    mut subscriber: Subscriber<u64>,
    mut resumed: watch::Receiver<bool>,
    events: mpsc::UnboundedSender<Event>,
) -> tokio::task::JoinHandle<()> {
    tokio::spawn(async move {
        let _ = resumed.wait_for(|resumed| *resumed).await;
        while let Some(seq) = subscriber.next().await {
            let _ = events.send(Event::Received { id, seq });
        }
        let _ = events.send(Event::SubscriptionEnded { id });
    })
}

#[tokio::main(flavor = "multi_thread", worker_threads = 4)]
async fn main() {
    env_logger::init();
    // One writer keeps the lines whole.
    let (events, mut outgoing) = mpsc::unbounded_channel::<Event>();
    tokio::spawn(async move {
        use std::io::Write;
        let mut stdout = std::io::stdout();
        while let Some(event) = outgoing.recv().await {
            let line = serde_json::to_string(&event).unwrap();
            let _ = writeln!(stdout, "{line}");
            let _ = stdout.flush();
        }
    });
    let _ = events.send(Event::Ready);

    let mut node: Option<Node> = None;
    let mut publishers: HashMap<u32, AnyPublisher> = HashMap::new();
    let mut subscribers: HashMap<u32, Reading> = HashMap::new();
    let mut lines = BufReader::new(tokio::io::stdin()).lines();
    while let Ok(Some(line)) = lines.next_line().await {
        let Request { req, command } = serde_json::from_str(&line).expect("a request");
        let result: anyhow::Result<()> = async {
            match command {
                Order::Start {
                    backend,
                    name,
                    mode,
                    listen,
                    peers,
                } => {
                    let transport = match backend {
                        Backend::Quic | Backend::QuicMulticast => PeerTransport::Quic,
                        _ => PeerTransport::Zenoh,
                    };
                    let mut config = NodeConfig::new(name)
                        .peer_transport(transport)
                        .mode(qos(mode));
                    if let Some(listen) = listen {
                        config = config.listen_endpoint(listen);
                    }
                    if !peers.is_empty() {
                        config = config.peer_endpoints(peers);
                    }
                    let created = Node::create(config).await?;
                    let shutdown = created.shutdown_token();
                    let events = events.clone();
                    tokio::spawn(async move {
                        shutdown.cancelled().await;
                        let _ = events.send(Event::Shutdown);
                    });
                    node = Some(created);
                }
                Order::Subscribe {
                    id,
                    topic,
                    qos: reliability,
                    spec:
                        SubscriberSpec {
                            queue,
                            paused,
                            payload,
                        },
                } => {
                    let node = started(&node)?;
                    let (resume, resumed) = watch::channel(!paused);
                    let task = match payload {
                        Payload::Bytes => {
                            let subscriber = node
                                .create_subscriber::<Sample>(topic, queue, qos(reliability))
                                .await?;
                            read_bytes(id, subscriber, resumed, events.clone())
                        }
                        Payload::Number => {
                            let subscriber = node
                                .create_subscriber::<u64>(topic, queue, qos(reliability))
                                .await?;
                            read_numbers(id, subscriber, resumed, events.clone())
                        }
                    };
                    subscribers.insert(id, Reading { task, resume });
                }
                Order::Resume { id } => {
                    let reading = subscribers
                        .get(&id)
                        .ok_or_else(|| anyhow::anyhow!("no subscriber {id}"))?;
                    let _ = reading.resume.send(true);
                }
                Order::Unsubscribe { id } => {
                    if let Some(reading) = subscribers.remove(&id) {
                        // Aborting drops the subscriber inside the task.
                        reading.task.abort();
                        let _ = reading.task.await;
                    }
                }
                Order::Publisher {
                    id,
                    topic,
                    qos: reliability,
                    retained,
                    payload,
                } => {
                    let node = started(&node)?;
                    let mut qos = qos(reliability);
                    if retained {
                        qos = qos.transient_local();
                    }
                    let publisher = match payload {
                        Payload::Bytes => {
                            AnyPublisher::Bytes(node.create_publisher::<Sample>(topic, qos).await?)
                        }
                        Payload::Number => {
                            AnyPublisher::Number(node.create_publisher::<u64>(topic, qos).await?)
                        }
                    };
                    publishers.insert(id, publisher);
                }
                Order::DropPublisher { id } => {
                    publishers.remove(&id);
                }
                Order::WaitSubscribers {
                    id,
                    count,
                    timeout_ms,
                } => {
                    let publisher = publishers
                        .get(&id)
                        .ok_or_else(|| anyhow::anyhow!("no publisher {id}"))?;
                    publisher
                        .wait(count, Duration::from_millis(timeout_ms))
                        .await?;
                }
                Order::Publish {
                    id,
                    first,
                    count,
                    size,
                    interval_ms,
                } => {
                    let publisher = publishers
                        .get(&id)
                        .cloned()
                        .ok_or_else(|| anyhow::anyhow!("no publisher {id}"))?;
                    let events = events.clone();
                    tokio::spawn(async move {
                        let mut ticks =
                            tokio::time::interval(Duration::from_millis(interval_ms.max(1)));
                        for seq in first..first + count {
                            ticks.tick().await;
                            let error = publisher
                                .publish(seq, size)
                                .await
                                .err()
                                .map(|error| format!("{error:#}"));
                            let _ = events.send(Event::Published { id, seq, error });
                        }
                        let _ = events.send(Event::PublishDone { id });
                    });
                }
                Order::Close => {
                    if let Some(node) = &node {
                        node.close().await;
                    }
                }
                Order::Shutdown => {
                    started(&node)?.shutdown_token().cancel();
                }
            }
            Ok(())
        }
        .await;
        let _ = events.send(Event::Done {
            req,
            error: result.err().map(|error| format!("{error:#}")),
        });
    }
}
