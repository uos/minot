//! Every scenario runs on every backend, each node in a namespace of its own,
//! and fails if the user sees any difference between backends.
use minot_netsim::{
    Event, Facts, LinkSpec, Net, NodeProc, Order, Payload, Reliability, SubscriberSpec, in_netns,
    measure, publish_facts, same_for_all, stream_facts,
};
use std::time::{Duration, Instant};

macro_rules! scenario {
    ($(#[$attr:meta])* $name:ident, $body:expr) => {
        #[test]
        $(#[$attr])*
        fn $name() {
            in_netns(stringify!($name), || same_for_all(stringify!($name), $body));
        }
    };
}

const SECOND: Duration = Duration::from_secs(1);
const TOPIC: &str = "/netsim";

fn subscribe(
    node: &mut NodeProc,
    id: u32,
    qos: Reliability,
    spec: SubscriberSpec,
) -> Result<(), String> {
    subscribe_to(node, TOPIC, id, qos, spec)
}

fn subscribe_to(
    node: &mut NodeProc,
    topic: &str,
    id: u32,
    qos: Reliability,
    spec: SubscriberSpec,
) -> Result<(), String> {
    node.call(
        Order::Subscribe {
            id,
            topic: topic.into(),
            qos,
            spec,
        },
        10 * SECOND,
    )
}

fn publisher(
    node: &mut NodeProc,
    id: u32,
    qos: Reliability,
    retained: bool,
    payload: Payload,
) -> Result<(), String> {
    publisher_on(node, TOPIC, id, qos, retained, payload)
}

fn publisher_on(
    node: &mut NodeProc,
    topic: &str,
    id: u32,
    qos: Reliability,
    retained: bool,
    payload: Payload,
) -> Result<(), String> {
    node.call(
        Order::Publisher {
            id,
            topic: topic.into(),
            qos,
            retained,
            payload,
        },
        10 * SECOND,
    )
}

fn wait_subscribers(
    node: &mut NodeProc,
    id: u32,
    count: usize,
    timeout_ms: u64,
) -> Result<(), String> {
    node.call(
        Order::WaitSubscribers {
            id,
            count,
            timeout_ms,
        },
        Duration::from_millis(timeout_ms) + 5 * SECOND,
    )
}

/// A writer and a reader node, started.
fn pair(net: &mut Net, writer: LinkSpec, reader: LinkSpec) -> (NodeProc, NodeProc) {
    let mut w = net.node("writer", writer);
    let mut r = net.node("reader", reader);
    net.start(&mut w);
    net.start(&mut r);
    (w, r)
}

/// Subscriber 1 on `reader`, publisher 1 on `writer`, and whether the
/// publisher found the subscriber.
fn connect(
    writer: &mut NodeProc,
    reader: &mut NodeProc,
    qos: (Reliability, Reliability),
    spec: SubscriberSpec,
    facts: &mut Facts,
) {
    subscribe(reader, 1, qos.1, spec).expect("subscriber");
    publisher(writer, 1, qos.0, false, Payload::Bytes).expect("publisher");
    let found = wait_subscribers(writer, 1, 1, 15_000);
    facts.insert(
        "publisher finds the subscriber".into(),
        found.is_ok().to_string(),
    );
}

fn publish(writer: &mut NodeProc, first: u64, count: u64, size: usize, interval_ms: u64) {
    writer.cast(Order::Publish {
        id: 1,
        first,
        count,
        size,
        interval_ms,
    });
}

/// Wait until subscriber 1 of the reader has `count` samples or `timeout`
/// passed.
fn wait_received(reader: &NodeProc, count: usize, timeout: Duration) {
    reader.wait_received(1, count, timeout);
}

fn shutdown_facts(writer: &NodeProc, reader: Option<&NodeProc>, facts: &mut Facts) {
    facts.insert(
        "writer shut down".into(),
        writer.has(&Event::Shutdown).to_string(),
    );
    if let Some(reader) = reader {
        facts.insert(
            "reader shut down".into(),
            reader.has(&Event::Shutdown).to_string(),
        );
        facts.insert(
            "subscription ended".into(),
            reader.has(&Event::SubscriptionEnded { id: 1 }).to_string(),
        );
    }
}

/// Publishes `count` samples and records everything the user sees.
fn stream(
    net: &mut Net,
    links: (LinkSpec, LinkSpec),
    qos: (Reliability, Reliability),
    count: u64,
    size: usize,
    interval_ms: u64,
    during: impl FnOnce(&mut NodeProc, &mut NodeProc),
) -> Facts {
    let mut facts = Facts::new();
    let (mut writer, mut reader) = pair(net, links.0, links.1);
    connect(
        &mut writer,
        &mut reader,
        qos,
        SubscriberSpec::default(),
        &mut facts,
    );
    publish(&mut writer, 0, count, size, interval_ms);
    during(&mut writer, &mut reader);
    let finished = writer.wait_published(1, 60 * SECOND);
    facts.insert("publishing finished".into(), finished.to_string());
    wait_received(&reader, count as usize, 10 * SECOND);
    let sent: Vec<u64> = (0..count).collect();
    publish_facts("publish", &writer.published(1), count, &mut facts);
    let reliable = qos.0 == Reliability::Reliable && qos.1 == Reliability::Reliable;
    stream_facts("received", &sent, &reader.received(1), reliable, &mut facts);
    shutdown_facts(&writer, Some(&reader), &mut facts);
    facts
}

scenario!(reliable_over_wifi, |net| {
    stream(
        net,
        (LinkSpec::wifi(), LinkSpec::wifi()),
        (Reliability::Reliable, Reliability::Reliable),
        200,
        1024,
        5,
        |_, _| {},
    )
});

scenario!(best_effort_over_wifi, |net| {
    stream(
        net,
        (LinkSpec::wifi(), LinkSpec::wifi()),
        (Reliability::BestEffort, Reliability::BestEffort),
        200,
        1024,
        5,
        |_, _| {},
    )
});

scenario!(try_reliable_over_a_slow_link, |net| {
    let slow = LinkSpec {
        delay_ms: 5,
        rate_kbit: 2_000,
        ..LinkSpec::clean()
    };
    stream(
        net,
        (LinkSpec::clean(), slow),
        (Reliability::TryReliable, Reliability::TryReliable),
        100,
        64 * 1024,
        10,
        |_, _| {},
    )
});

scenario!(reliable_through_a_short_outage, |net| {
    stream(
        net,
        (LinkSpec::wifi(), LinkSpec::wifi()),
        (Reliability::Reliable, Reliability::Reliable),
        300,
        1024,
        10,
        |_, reader| {
            std::thread::sleep(SECOND);
            reader.set_link(LinkSpec::outage());
            std::thread::sleep(Duration::from_millis(1500));
            reader.set_link(LinkSpec::wifi());
        },
    )
});

/// Reliable while the reader is out of range for `outage`.
fn reliable_through_outage(net: &mut Net, outage: Duration) -> Facts {
    stream(
        net,
        (LinkSpec::wifi(), LinkSpec::wifi()),
        (Reliability::Reliable, Reliability::Reliable),
        300,
        1024,
        10,
        |_, reader| {
            std::thread::sleep(SECOND);
            reader.set_link(LinkSpec::outage());
            std::thread::sleep(outage);
            reader.set_link(LinkSpec::wifi());
        },
    )
}

// The peer lease is 10 s. An outage well within it keeps the peers
// connected. Resends back off during an outage, so the first one after it
// comes a few seconds late.
scenario!(reliable_through_an_outage_within_the_lease, |net| {
    reliable_through_outage(net, 5 * SECOND)
});

scenario!(reliable_through_an_outage_past_the_lease, |net| {
    reliable_through_outage(net, 15 * SECOND)
});

scenario!(all_delivery_modes_on_a_clean_link, |net| {
    let mut facts = Facts::new();
    let (mut writer, mut reader) = pair(net, LinkSpec::clean(), LinkSpec::clean());
    let modes = [
        Reliability::BestEffort,
        Reliability::TryReliable,
        Reliability::Reliable,
    ];
    for (id, qos) in (1..).zip(modes) {
        let topic = format!("/mode/{id}");
        subscribe_to(&mut reader, &topic, id, qos, SubscriberSpec::default()).unwrap();
        publisher_on(&mut writer, &topic, id, qos, false, Payload::Bytes).unwrap();
        let found = wait_subscribers(&mut writer, id, 1, 15_000);
        facts.insert(
            format!("{qos:?}: publisher finds the subscriber"),
            found.is_ok().to_string(),
        );
        writer.cast(Order::Publish {
            id,
            first: 0,
            count: 20,
            size: 64,
            interval_ms: 5,
        });
        writer.wait_published(id, 30 * SECOND);
        reader.wait_received(id, 20, 10 * SECOND);
        let sent: Vec<u64> = (0..20).collect();
        let mut part = Facts::new();
        publish_facts("publish", &writer.published(id), 20, &mut part);
        stream_facts(
            "received",
            &sent,
            &reader.received(id),
            qos == Reliability::Reliable,
            &mut part,
        );
        for (key, value) in part {
            facts.insert(format!("{qos:?}: {key}"), value);
        }
    }
    shutdown_facts(&writer, Some(&reader), &mut facts);
    facts
});

/// A node of the subscriber goes away mid-stream: killed, or closed.
fn subscriber_leaves(net: &mut Net, subscriber: Reliability, kill: bool) -> Facts {
    let mut facts = Facts::new();
    let (mut writer, mut reader) = pair(net, LinkSpec::wifi(), LinkSpec::wifi());
    connect(
        &mut writer,
        &mut reader,
        (Reliability::Reliable, subscriber),
        SubscriberSpec::default(),
        &mut facts,
    );
    publish(&mut writer, 0, 400, 1024, 10);
    std::thread::sleep(SECOND);
    if kill {
        reader.kill();
    } else {
        let closed = reader.call(Order::Close, 30 * SECOND);
        facts.insert("close returns".into(), closed.is_ok().to_string());
    }
    let finished = writer.wait_published(1, 60 * SECOND);
    facts.insert("publishing finished".into(), finished.to_string());
    // Liveness notices a crash once the lease passes.
    writer.wait(20 * SECOND, |events| events.contains(&Event::Shutdown));
    publish_facts("publish", &writer.published(1), 400, &mut facts);
    shutdown_facts(&writer, None, &mut facts);
    facts
}

scenario!(reliable_subscriber_killed, |net| {
    subscriber_leaves(net, Reliability::Reliable, true)
});

scenario!(reliable_subscriber_closed, |net| {
    subscriber_leaves(net, Reliability::Reliable, false)
});

scenario!(
    best_effort_subscriber_of_a_reliable_publisher_killed,
    |net| { subscriber_leaves(net, Reliability::BestEffort, true) }
);

/// How a subscriber goes away.
#[derive(Clone, Copy, PartialEq)]
enum Leave {
    /// Its process is killed.
    Kill,
    /// Its node is shut down through the shutdown token.
    ShutDown,
    /// Its node is closed.
    Close,
    /// The subscriber is dropped.
    Unsubscribe,
}

/// A subscriber goes away while its publisher sends nothing.
fn subscriber_leaves_idle(net: &mut Net, subscriber: Reliability, leave: Leave) -> Facts {
    let mut facts = Facts::new();
    let (mut writer, mut reader) = pair(net, LinkSpec::wifi(), LinkSpec::wifi());
    connect(
        &mut writer,
        &mut reader,
        (Reliability::Reliable, subscriber),
        SubscriberSpec::default(),
        &mut facts,
    );
    publish(&mut writer, 0, 10, 64, 10);
    writer.wait_published(1, 30 * SECOND);
    match leave {
        Leave::Kill => reader.kill(),
        Leave::ShutDown => reader.call(Order::Shutdown, 10 * SECOND).unwrap(),
        Leave::Close => reader.call(Order::Close, 30 * SECOND).unwrap(),
        Leave::Unsubscribe => reader
            .call(Order::Unsubscribe { id: 1 }, 10 * SECOND)
            .unwrap(),
    }
    let crash =
        subscriber == Reliability::Reliable && matches!(leave, Leave::Kill | Leave::ShutDown);
    if crash {
        writer.wait(30 * SECOND, |events| events.contains(&Event::Shutdown));
    } else {
        let gone = wait_subscribers(&mut writer, 1, 0, 30_000);
        facts.insert(
            "publisher sees the subscriber go".into(),
            gone.is_ok().to_string(),
        );
        publish(&mut writer, 10, 10, 64, 10);
        let done = Event::PublishDone { id: 1 };
        writer.wait(30 * SECOND, |events| {
            events.iter().filter(|event| **event == done).count() == 2
        });
        publish_facts("publish", &writer.published(1), 20, &mut facts);
    }
    shutdown_facts(&writer, None, &mut facts);
    facts
}
scenario!(best_effort_subscriber_takes_a_reliable_publisher, |net| {
    let mut facts = Facts::new();
    let (mut writer, mut reader) = pair(net, LinkSpec::wifi(), LinkSpec::wifi());
    // A paused subscriber with a queue of one: it can never keep up.
    let spec = SubscriberSpec {
        queue: 1,
        paused: true,
        ..SubscriberSpec::default()
    };
    connect(
        &mut writer,
        &mut reader,
        (Reliability::Reliable, Reliability::BestEffort),
        spec,
        &mut facts,
    );
    publish(&mut writer, 0, 50, 1024, 5);
    let finished = writer.wait_published(1, 20 * SECOND);
    facts.insert(
        "publishing finished despite the full subscriber".into(),
        finished.to_string(),
    );
    reader.call(Order::Resume { id: 1 }, 10 * SECOND).unwrap();
    wait_received(&reader, 1, 10 * SECOND);
    publish_facts("publish", &writer.published(1), 50, &mut facts);
    let sent: Vec<u64> = (0..50).collect();
    stream_facts("received", &sent, &reader.received(1), false, &mut facts);
    shutdown_facts(&writer, Some(&reader), &mut facts);
    facts
});

scenario!(retained_sample_reaches_a_late_subscriber, |net| {
    let mut facts = Facts::new();
    let (mut writer, mut reader) = pair(net, LinkSpec::wifi(), LinkSpec::wifi());
    publisher(&mut writer, 1, Reliability::Reliable, true, Payload::Bytes).unwrap();
    // No subscriber yet: the sample is only retained.
    publish(&mut writer, 7, 1, 64, 1);
    writer.wait_published(1, 10 * SECOND);
    subscribe(
        &mut reader,
        1,
        Reliability::Reliable,
        SubscriberSpec::default(),
    )
    .unwrap();
    wait_received(&reader, 1, 10 * SECOND);
    facts.insert(
        "late subscriber gets".into(),
        format!("{:?}", reader.received(1)),
    );
    let found = wait_subscribers(&mut writer, 1, 1, 15_000);
    facts.insert(
        "publisher finds the subscriber".into(),
        found.is_ok().to_string(),
    );
    publish(&mut writer, 8, 1, 64, 1);
    wait_received(&reader, 2, 10 * SECOND);
    // Give a duplicate of the retained sample the time to show up.
    std::thread::sleep(SECOND);
    facts.insert("then gets".into(), format!("{:?}", reader.received(1)));
    shutdown_facts(&writer, Some(&reader), &mut facts);
    facts
});

/// A subscriber that does not read. With a queue of one it holds the second
/// sample up.
fn stalled(
    net: &mut Net,
    qos: Reliability,
    count: u64,
    size: usize,
) -> (NodeProc, NodeProc, Facts) {
    let mut facts = Facts::new();
    let (mut writer, mut reader) = pair(net, LinkSpec::wifi(), LinkSpec::wifi());
    let spec = SubscriberSpec {
        queue: 1,
        paused: true,
        ..SubscriberSpec::default()
    };
    connect(&mut writer, &mut reader, (qos, qos), spec, &mut facts);
    publish(&mut writer, 0, count, size, 1);
    (writer, reader, facts)
}

scenario!(reliable_waits_for_a_stalled_subscriber, |net| {
    let (writer, mut reader, mut facts) = stalled(net, Reliability::Reliable, 3, 64);
    // Well past the send budget.
    let finished = writer.wait_published(1, 5 * SECOND);
    facts.insert(
        "publishing finished while stalled".into(),
        finished.to_string(),
    );
    facts.insert(
        "writer shut down while stalled".into(),
        writer.has(&Event::Shutdown).to_string(),
    );
    reader.call(Order::Resume { id: 1 }, 10 * SECOND).unwrap();
    let finished = writer.wait_published(1, 20 * SECOND);
    facts.insert(
        "publishing finished after resume".into(),
        finished.to_string(),
    );
    wait_received(&reader, 3, 10 * SECOND);
    publish_facts("publish", &writer.published(1), 3, &mut facts);
    stream_facts(
        "received",
        &[0, 1, 2],
        &reader.received(1),
        true,
        &mut facts,
    );
    shutdown_facts(&writer, Some(&reader), &mut facts);
    facts
});

scenario!(try_reliable_does_not_fail_for_a_stalled_subscriber, |net| {
    let (writer, mut reader, mut facts) = stalled(net, Reliability::TryReliable, 400, 64 * 1024);
    let finished = writer.wait_published(1, 60 * SECOND);
    facts.insert(
        "publishing finished while stalled".into(),
        finished.to_string(),
    );
    reader.call(Order::Resume { id: 1 }, 10 * SECOND).unwrap();
    wait_received(&reader, 1, 10 * SECOND);
    publish_facts("publish", &writer.published(1), 400, &mut facts);
    let sent: Vec<u64> = (0..400).collect();
    stream_facts("received", &sent, &reader.received(1), false, &mut facts);
    shutdown_facts(&writer, Some(&reader), &mut facts);
    facts
});

scenario!(
    closing_a_stalled_reliable_subscriber_serves_its_sample,
    |net| {
        let (writer, mut reader, mut facts) = stalled(net, Reliability::Reliable, 3, 64);
        std::thread::sleep(SECOND);
        reader
            .call(Order::Unsubscribe { id: 1 }, 10 * SECOND)
            .unwrap();
        let finished = writer.wait_published(1, 20 * SECOND);
        facts.insert("publishing finished".into(), finished.to_string());
        publish_facts("publish", &writer.published(1), 3, &mut facts);
        shutdown_facts(&writer, Some(&reader), &mut facts);
        facts
    }
);

scenario!(
    closing_the_node_of_a_stalled_reliable_subscriber_serves_its_sample,
    |net| {
        let (writer, mut reader, mut facts) = stalled(net, Reliability::Reliable, 3, 64);
        std::thread::sleep(SECOND);
        let closed = reader.call(Order::Close, 30 * SECOND);
        facts.insert("close returns".into(), closed.is_ok().to_string());
        let finished = writer.wait_published(1, 20 * SECOND);
        facts.insert("publishing finished".into(), finished.to_string());
        publish_facts("publish", &writer.published(1), 3, &mut facts);
        shutdown_facts(&writer, None, &mut facts);
        facts
    }
);

scenario!(incompatible_qos_is_refused, |net| {
    let mut facts = Facts::new();
    let (mut writer, mut reader) = pair(net, LinkSpec::wifi(), LinkSpec::wifi());
    // A Reliable subscriber, known to the writer before the BestEffort
    // publisher comes.
    subscribe(
        &mut reader,
        1,
        Reliability::Reliable,
        SubscriberSpec::default(),
    )
    .unwrap();
    publisher(&mut writer, 1, Reliability::Reliable, false, Payload::Bytes).unwrap();
    wait_subscribers(&mut writer, 1, 1, 15_000).unwrap();
    let refused = publisher(
        &mut writer,
        2,
        Reliability::BestEffort,
        false,
        Payload::Bytes,
    )
    .is_err();
    facts.insert(
        "BestEffort publisher for a Reliable subscriber refused".into(),
        refused.to_string(),
    );
    // A BestEffort publisher known to the reader before a Reliable
    // subscriber comes.
    let other = "/netsim/other";
    subscribe_to(
        &mut reader,
        other,
        2,
        Reliability::BestEffort,
        SubscriberSpec::default(),
    )
    .unwrap();
    publisher_on(
        &mut writer,
        other,
        3,
        Reliability::BestEffort,
        false,
        Payload::Bytes,
    )
    .unwrap();
    wait_subscribers(&mut writer, 3, 1, 15_000).unwrap();
    let refused = subscribe_to(
        &mut reader,
        other,
        3,
        Reliability::Reliable,
        SubscriberSpec::default(),
    )
    .is_err();
    facts.insert(
        "Reliable subscriber for a BestEffort publisher refused".into(),
        refused.to_string(),
    );
    shutdown_facts(&writer, Some(&reader), &mut facts);
    facts
});

scenario!(different_types_do_not_match, |net| {
    let mut facts = Facts::new();
    let (mut writer, mut reader) = pair(net, LinkSpec::wifi(), LinkSpec::wifi());
    let spec = SubscriberSpec {
        payload: Payload::Number,
        ..SubscriberSpec::default()
    };
    subscribe(&mut reader, 1, Reliability::Reliable, spec).unwrap();
    publisher(&mut writer, 1, Reliability::Reliable, false, Payload::Bytes).unwrap();
    let found = wait_subscribers(&mut writer, 1, 1, 3_000);
    facts.insert(
        "publisher finds the subscriber".into(),
        found.is_ok().to_string(),
    );
    shutdown_facts(&writer, Some(&reader), &mut facts);
    facts
});

scenario!(
    a_local_best_effort_writer_ends_a_local_reliable_subscriber,
    |net| {
        let mut facts = Facts::new();
        let mut node = net.node("node", LinkSpec::clean());
        net.start(&mut node);
        subscribe(
            &mut node,
            1,
            Reliability::TryReliable,
            SubscriberSpec::default(),
        )
        .unwrap();
        let created = publisher(&mut node, 1, Reliability::BestEffort, false, Payload::Bytes);
        facts.insert("publisher created".into(), created.is_ok().to_string());
        let ended = node.wait(5 * SECOND, |events| {
            events.contains(&Event::SubscriptionEnded { id: 1 })
        });
        facts.insert("subscription ended".into(), ended.to_string());
        facts
    }
);

/// A node in Reliable mode leaves: killed, or closed.
fn reliable_node_leaves(net: &mut Net, kill: bool) -> Facts {
    let mut facts = Facts::new();
    let mut writer = net.node("writer", LinkSpec::wifi());
    let mut reader = net.node("reader", LinkSpec::wifi());
    net.start_in_mode(&mut writer, Reliability::Reliable);
    net.start(&mut reader);
    connect(
        &mut writer,
        &mut reader,
        (Reliability::Reliable, Reliability::Reliable),
        SubscriberSpec::default(),
        &mut facts,
    );
    if kill {
        writer.kill();
    } else {
        let closed = writer.call(Order::Close, 30 * SECOND);
        facts.insert("close returns".into(), closed.is_ok().to_string());
    }
    let down = reader.wait(20 * SECOND, |events| events.contains(&Event::Shutdown));
    facts.insert("reader shut down".into(), down.to_string());
    facts
}

scenario!(a_killed_reliable_node_shuts_the_others_down, |net| {
    reliable_node_leaves(net, true)
});

scenario!(a_closed_reliable_node_shuts_the_others_down, |net| {
    reliable_node_leaves(net, false)
});

scenario!(
    peers_stay_connected_after_the_bootstrap_node_leaves,
    |net| {
        let mut facts = Facts::new();
        let mut seed = net.node("seed", LinkSpec::wifi());
        let mut writer = net.node("writer", LinkSpec::wifi());
        let mut reader = net.node("reader", LinkSpec::wifi());
        net.start(&mut seed);
        net.start(&mut writer);
        net.start(&mut reader);
        connect(
            &mut writer,
            &mut reader,
            (Reliability::Reliable, Reliability::Reliable),
            SubscriberSpec::default(),
            &mut facts,
        );
        let closed = seed.call(Order::Close, 30 * SECOND);
        facts.insert("seed closes".into(), closed.is_ok().to_string());
        publish(&mut writer, 0, 20, 64, 5);
        let finished = writer.wait_published(1, 30 * SECOND);
        facts.insert("publishing finished".into(), finished.to_string());
        wait_received(&reader, 20, 10 * SECOND);
        publish_facts("publish", &writer.published(1), 20, &mut facts);
        let sent: Vec<u64> = (0..20).collect();
        stream_facts("received", &sent, &reader.received(1), true, &mut facts);
        shutdown_facts(&writer, Some(&reader), &mut facts);
        facts
    }
);

scenario!(a_shut_down_node_reports_errors, |net| {
    let mut facts = Facts::new();
    let (mut writer, mut reader) = pair(net, LinkSpec::wifi(), LinkSpec::wifi());
    connect(
        &mut writer,
        &mut reader,
        (Reliability::BestEffort, Reliability::BestEffort),
        SubscriberSpec::default(),
        &mut facts,
    );
    writer.call(Order::Shutdown, 10 * SECOND).unwrap();
    let counted = wait_subscribers(&mut writer, 1, 1, 5_000);
    facts.insert(
        "waiting for subscribers fails".into(),
        counted.is_err().to_string(),
    );
    publish(&mut writer, 0, 1, 64, 1);
    writer.wait_published(1, 10 * SECOND);
    publish_facts("publish", &writer.published(1), 1, &mut facts);
    let created = publisher(
        &mut writer,
        2,
        Reliability::BestEffort,
        false,
        Payload::Bytes,
    );
    facts.insert("new publisher fails".into(), created.is_err().to_string());
    facts
});

/// A link far worse than a busy WiFi: long bursts of loss, and jitter.
fn very_lossy() -> LinkSpec {
    LinkSpec {
        delay_ms: 30,
        jitter_ms: 20,
        loss_percent: 30.0,
        loss_correlation_percent: 50.0,
        rate_kbit: 20_000,
    }
}

/// Subscriber 1 and publisher 1, then wait for discovery for up to `timeout`
/// and record whether it succeeded and how long it took.
fn discover(
    writer: &mut NodeProc,
    reader: &mut NodeProc,
    qos: Reliability,
    timeout_ms: u64,
    facts: &mut Facts,
) {
    subscribe(reader, 1, qos, SubscriberSpec::default()).expect("subscriber");
    publisher(writer, 1, qos, false, Payload::Bytes).expect("publisher");
    let started = Instant::now();
    let found = wait_subscribers(writer, 1, 1, timeout_ms);
    facts.insert(
        "publisher finds the subscriber".into(),
        found.is_ok().to_string(),
    );
    measure(facts, "discovery", started.elapsed());
}

/// Reliable delivery of 20 samples once discovery is done.
fn deliver_after_discovery(writer: &mut NodeProc, reader: &NodeProc, facts: &mut Facts) {
    publish(writer, 0, 20, 64, 20);
    let finished = writer.wait_published(1, 120 * SECOND);
    facts.insert("publishing finished".into(), finished.to_string());
    wait_received(reader, 20, 30 * SECOND);
    publish_facts("publish", &writer.published(1), 20, facts);
    let sent: Vec<u64> = (0..20).collect();
    stream_facts("received", &sent, &reader.received(1), true, facts);
}

scenario!(
    #[ignore = "Zenoh loses peers on this link. Its TCP stalls past the lease, and its own control messages get lost over UDP."]
    discovery_over_a_very_lossy_link,
    |net| {
        let mut facts = Facts::new();
        let (mut writer, mut reader) = pair(net, very_lossy(), very_lossy());
        discover(
            &mut writer,
            &mut reader,
            Reliability::Reliable,
            60_000,
            &mut facts,
        );
        deliver_after_discovery(&mut writer, &reader, &mut facts);
        shutdown_facts(&writer, Some(&reader), &mut facts);
        facts
    }
);

scenario!(discovery_after_starting_out_of_range, |net| {
    let mut facts = Facts::new();
    let (mut writer, mut reader) = pair(net, LinkSpec::wifi(), LinkSpec::outage());
    subscribe(
        &mut reader,
        1,
        Reliability::Reliable,
        SubscriberSpec::default(),
    )
    .unwrap();
    publisher(&mut writer, 1, Reliability::Reliable, false, Payload::Bytes).unwrap();
    let early = wait_subscribers(&mut writer, 1, 1, 4_000);
    facts.insert(
        "publisher finds the subscriber out of range".into(),
        early.is_ok().to_string(),
    );
    reader.set_link(LinkSpec::wifi());
    let back = Instant::now();
    let found = wait_subscribers(&mut writer, 1, 1, 60_000);
    facts.insert(
        "publisher finds the subscriber in range".into(),
        found.is_ok().to_string(),
    );
    measure(&mut facts, "discovery once in range", back.elapsed());
    deliver_after_discovery(&mut writer, &reader, &mut facts);
    shutdown_facts(&writer, Some(&reader), &mut facts);
    facts
});

scenario!(discovery_while_the_link_flaps, |net| {
    let mut facts = Facts::new();
    let (mut writer, mut reader) = pair(net, LinkSpec::wifi(), LinkSpec::outage());
    subscribe(
        &mut reader,
        1,
        Reliability::Reliable,
        SubscriberSpec::default(),
    )
    .unwrap();
    publisher(&mut writer, 1, Reliability::Reliable, false, Payload::Bytes).unwrap();
    let started = Instant::now();
    // In range for one second, out of range for one second, ten times.
    let mut found = false;
    for _ in 0..10 {
        reader.set_link(LinkSpec::wifi());
        if wait_subscribers(&mut writer, 1, 1, 1_000).is_ok() {
            found = true;
            break;
        }
        reader.set_link(LinkSpec::outage());
        std::thread::sleep(SECOND);
    }
    reader.set_link(LinkSpec::wifi());
    facts.insert(
        "publisher finds the subscriber while flapping".into(),
        found.to_string(),
    );
    let found = wait_subscribers(&mut writer, 1, 1, 60_000);
    facts.insert(
        "publisher finds the subscriber".into(),
        found.is_ok().to_string(),
    );
    measure(&mut facts, "discovery", started.elapsed());
    deliver_after_discovery(&mut writer, &reader, &mut facts);
    shutdown_facts(&writer, Some(&reader), &mut facts);
    facts
});

scenario!(rediscovery_after_a_partition_past_the_lease, |net| {
    let mut facts = Facts::new();
    let (mut writer, mut reader) = pair(net, LinkSpec::wifi(), LinkSpec::wifi());
    discover(
        &mut writer,
        &mut reader,
        Reliability::BestEffort,
        15_000,
        &mut facts,
    );
    // One sample every 100 ms for a minute.
    publish(&mut writer, 0, 600, 64, 100);
    wait_received(&reader, 10, 10 * SECOND);
    reader.set_link(LinkSpec::outage());
    std::thread::sleep(15 * SECOND);
    let before = reader.received(1).len();
    reader.set_link(LinkSpec::wifi());
    let back = Instant::now();
    let again = reader.wait(60 * SECOND, |events| {
        events
            .iter()
            .filter(|event| matches!(event, Event::Received { id: 1, .. }))
            .count()
            > before
    });
    facts.insert("samples flow again".into(), again.to_string());
    measure(&mut facts, "until samples flow again", back.elapsed());
    writer.wait_published(1, 90 * SECOND);
    publish_facts("publish", &writer.published(1), 600, &mut facts);
    shutdown_facts(&writer, Some(&reader), &mut facts);
    facts
});

scenario!(reliable_subscriber_killed_while_idle, |net| {
    subscriber_leaves_idle(net, Reliability::Reliable, Leave::Kill)
});

scenario!(reliable_subscriber_shut_down_while_idle, |net| {
    subscriber_leaves_idle(net, Reliability::Reliable, Leave::ShutDown)
});

scenario!(reliable_subscriber_closed_while_idle, |net| {
    subscriber_leaves_idle(net, Reliability::Reliable, Leave::Close)
});

scenario!(reliable_subscriber_unsubscribed_while_idle, |net| {
    subscriber_leaves_idle(net, Reliability::Reliable, Leave::Unsubscribe)
});

scenario!(best_effort_subscriber_killed_while_idle, |net| {
    subscriber_leaves_idle(net, Reliability::BestEffort, Leave::Kill)
});
