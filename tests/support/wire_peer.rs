// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Test-owned wire subscribers. No native client, SDK, process or synthetic packets.
#![allow(dead_code)]
use gz_sim_proto::{msgs::Header, prost::Message};
use std::{
    collections::VecDeque,
    sync::{Arc, Condvar, Mutex},
    time::{Duration, Instant},
};
use zenoh::Wait;

#[derive(Clone, Copy, Debug)]
pub struct Identity {
    pub time: Duration,
    pub sequence: Option<u64>,
}
pub fn identity(header: &Header) -> Result<Identity, String> {
    let stamp = header.stamp.as_ref().ok_or("missing acquisition stamp")?;
    let seconds = u64::try_from(stamp.sec).map_err(|_| "negative acquisition seconds")?;
    let nanos = u32::try_from(stamp.nsec).map_err(|_| "negative acquisition nanos")?;
    if nanos >= 1_000_000_000 {
        return Err("acquisition nanos outside second".into());
    }
    let mut sequences = header.data.iter().filter(|field| field.key == "seq");
    let sequence = match sequences.next() {
        None => None,
        Some(field) => {
            if sequences.next().is_some() || field.value.len() != 1 {
                return Err("duplicate or non-single sequence".into());
            }
            let value = field.value[0]
                .parse::<u64>()
                .map_err(|_| "invalid sequence")?;
            if value.to_string() != field.value[0] {
                return Err("noncanonical sequence".into());
            }
            Some(value)
        }
    };
    Ok(Identity {
        time: Duration::new(seconds, nanos),
        sequence,
    })
}
type Inspect = Arc<dyn Fn(&[u8]) -> Result<Identity, String> + Send + Sync>;
#[derive(Default)]
struct ClockObservation {
    stamp: Option<Duration>,
    revision: u64,
    error: Option<String>,
}
impl ClockObservation {
    fn reaches(&self, expected: Duration, after: Option<u64>) -> bool {
        self.stamp == Some(expected) && after.is_none_or(|after| self.revision > after)
    }
}
type ClockState = Arc<(Mutex<ClockObservation>, Condvar)>;
type ClockWatch = (zenoh::pubsub::Subscriber<()>, ClockState, String);

/// Existing 13-field Gazebo wire discovery layout for MP, MS and SS roles.
/// Process identity may be a UUID or an upstream Zenoh ID; node identity stays a UUID.
#[derive(Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct DiscoveryRecord {
    key: String,
    role: String,
    process: String,
    node: String,
    types: String,
}
pub fn discovery_process_id_is_supported(value: &str) -> bool {
    uuid::Uuid::parse_str(value).is_ok()
        || value
            .parse::<zenoh::session::ZenohId>()
            .is_ok_and(|id| id.to_string() == value)
}
pub fn discovery_records(
    observer: &zenoh::Session,
    key: &str,
    role: &str,
    timeout: Duration,
) -> Vec<DiscoveryRecord> {
    assert!(matches!(role, "MP" | "MS" | "SS"));
    assert!(!timeout.is_zero());
    let (partition, topic) = key.strip_prefix('@').unwrap().split_once('@').unwrap();
    assert!(!partition.is_empty() && topic.starts_with('/'));
    let partition = partition.replace('/', "%");
    let topic = topic.replace('/', "%");
    let selector = format!("@gz/{partition}/*/*/*/{role}/%/%/%/{topic}/*/%/%");
    let deadline = Instant::now() + timeout;
    let replies = observer
        .liveliness()
        .get(selector)
        .timeout(timeout)
        .wait()
        .unwrap();
    let mut records = Vec::new();
    loop {
        let reply = match replies.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
            Ok(Some(reply)) => reply,
            Ok(None) => panic!("wire discovery snapshot did not finish before its deadline"),
            Err(error) => {
                assert!(replies.is_disconnected(), "{error}");
                assert!(!observer.is_closed());
                break;
            }
        };
        let sample = reply.into_result().unwrap();
        let fields: Vec<_> = sample.key_expr().as_str().split('/').collect();
        assert_eq!(fields.len(), 13);
        assert_eq!(&fields[..2], &["@gz", partition.as_str()]);
        assert!(
            discovery_process_id_is_supported(fields[2]),
            "invalid wire discovery process identifier: {}",
            fields[2]
        );
        uuid::Uuid::parse_str(fields[3]).unwrap();
        assert_eq!(fields[3], fields[4]);
        assert_eq!(&fields[5..10], &[role, "%", "%", "%", topic.as_str()]);
        assert_eq!(&fields[11..], &["%", "%"]);
        assert!(records.len() < 64, "bounded wire discovery records");
        records.push(DiscoveryRecord {
            key: key.into(),
            role: role.into(),
            process: fields[2].into(),
            node: fields[3].into(),
            types: fields[10].into(),
        });
    }
    records.sort();
    records
}
impl DiscoveryRecord {
    /// Input declaration identity, not command receipt or semantic admission.
    pub fn is_input_generation(&self, key: &str, types: &str, previous: Option<&Self>) -> bool {
        self.key == key
            && self.role == "MS"
            && self.types == types
            && previous.is_none_or(|old| {
                old.key == key
                    && old.role == "MS"
                    && old.types == types
                    && old.process == self.process
                    && old.node != self.node
            })
    }
}
/// Observe exactly one current input declaration on this route. A replacement
/// must retain the process/type while changing this route's actual node UUID.
/// The old token must be absent from the complete snapshot. No put is sent.
pub fn input_generation_until(
    observer: &zenoh::Session,
    key: &str,
    types: &str,
    previous: Option<&DiscoveryRecord>,
    deadline: Instant,
) -> DiscoveryRecord {
    loop {
        let left = deadline.saturating_duration_since(Instant::now());
        assert!(!left.is_zero(), "input generation deadline for {key}");
        let mut records =
            discovery_records(observer, key, "MS", left.min(Duration::from_millis(100)));
        assert!(
            Instant::now() < deadline,
            "late input generation snapshot for {key}: {records:?}"
        );
        if records.len() == 1 && records[0].is_input_generation(key, types, previous) {
            return records.remove(0);
        }
        std::thread::yield_now();
    }
}
pub fn expect_discovery_until(
    observer: &zenoh::Session,
    key: &str,
    role: &str,
    types: &str,
    present: bool,
    deadline: Instant,
) {
    expect_discovery_until_phase(observer, key, role, types, present, deadline, "unspecified");
}
fn expect_discovery_until_phase(
    observer: &zenoh::Session,
    key: &str,
    role: &str,
    types: &str,
    present: bool,
    deadline: Instant,
    phase: &str,
) {
    assert!(phase.len() <= 64);
    loop {
        let left = deadline.saturating_duration_since(Instant::now());
        assert!(
            !left.is_zero(),
            "wire discovery phase={phase} present={present} {role} deadline for {key}"
        );
        let records = discovery_records(observer, key, role, left.min(Duration::from_millis(100)));
        if if present {
            records.len() == 1 && records[0].types == types
        } else {
            records.is_empty()
        } {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "wire discovery phase={phase} present={present} {role}/{key} expected_type={types} current={records:?} remaining_ns={}",
            deadline
                .saturating_duration_since(Instant::now())
                .as_nanos()
        );
        std::thread::yield_now();
    }
}
pub fn expect_discovery(
    observer: &zenoh::Session,
    key: &str,
    role: &str,
    types: &str,
    present: bool,
    timeout: Duration,
) {
    expect_discovery_until(
        observer,
        key,
        role,
        types,
        present,
        Instant::now() + timeout,
    );
}
pub struct Route {
    key: String,
    type_name: &'static str,
    period: Option<Duration>,
    cap: usize,
    fifo_cap: usize,
    equal_stamps: bool,
    allow_zero: bool,
    inspect: Inspect,
}
impl Route {
    pub fn message<M: Message + Default + 'static>(
        key: String,
        type_name: &'static str,
        period: Option<Duration>,
        cap: usize,
        header: fn(&M) -> Option<&Header>,
    ) -> Self {
        assert!(cap > 0 && cap <= 1024 * 1024);
        assert!(period.is_none_or(|value| !value.is_zero()));
        Self {
            key,
            type_name,
            period,
            cap,
            fifo_cap: 64,
            equal_stamps: false,
            allow_zero: false,
            inspect: Arc::new(move |bytes| {
                let message = M::decode(bytes).map_err(|error| format!("{error}"))?;
                identity(header(&message).ok_or("missing canonical header")?)
            }),
        }
    }
    pub fn allow_zero_stamp(mut self) -> Self {
        self.allow_zero = true;
        self
    }
    pub fn allow_equal_stamps(mut self) -> Self {
        self.equal_stamps = true;
        self
    }
    pub fn fifo_capacity(mut self, capacity: usize) -> Self {
        assert!((1..=256).contains(&capacity));
        self.fifo_cap = capacity;
        self
    }
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Frozen,
    Prime,
    Record,
}
struct State {
    mode: Mode,
    active: bool,
    generation: u64,
    target: Option<Duration>,
    prime: Option<(Identity, Vec<u8>)>,
    last: Option<Identity>,
    fifo: VecDeque<Vec<u8>>,
    error: Option<String>,
}
impl Default for State {
    fn default() -> Self {
        Self {
            mode: Mode::Frozen,
            active: false,
            generation: 0,
            target: None,
            prime: None,
            last: None,
            fifo: VecDeque::new(),
            error: None,
        }
    }
}
struct Channel {
    route: Route,
    state: Arc<(Mutex<State>, Condvar)>,
    subscriber: Option<zenoh::pubsub::Subscriber<()>>,
}
pub struct Peer {
    session: zenoh::Session,
    channels: Vec<Channel>,
    packets: VecDeque<(usize, Vec<u8>)>,
    clock: Option<ClockWatch>,
    input_metadata: Vec<(String, &'static str)>,
    input_publishers: Vec<zenoh::pubsub::Publisher<'static>>,
}
impl Peer {
    pub fn new(config: zenoh::Config, routes: Vec<Route>) -> Self {
        let mut peer = Self::new_unwatched(config, routes);
        for index in 0..peer.channels.len() {
            peer.watch(index);
        }
        peer
    }
    pub fn new_unwatched(config: zenoh::Config, routes: Vec<Route>) -> Self {
        assert!(!routes.is_empty() && routes.len() <= 24);
        for (index, route) in routes.iter().enumerate() {
            assert!(!routes[..index].iter().any(|other| other.key == route.key));
        }
        let session = zenoh::open(config).wait().unwrap();
        let channels = routes
            .into_iter()
            .map(|route| Channel {
                route,
                state: Arc::new((Mutex::new(State::default()), Condvar::new())),
                subscriber: None,
            })
            .collect();
        Self {
            session,
            channels,
            packets: VecDeque::new(),
            clock: None,
            input_metadata: Vec::new(),
            input_publishers: Vec::new(),
        }
    }
    pub fn watch(&mut self, slot: usize) {
        let channel = &mut self.channels[slot];
        assert!(channel.subscriber.is_none());
        let (mutex, _) = &*channel.state;
        let mut state = mutex.lock().unwrap();
        assert!(state.error.is_none() && state.fifo.is_empty());
        let generation = state.generation.checked_add(1).unwrap();
        *state = State {
            active: true,
            generation,
            ..Default::default()
        };
        drop(state);
        let shared = Arc::clone(&channel.state);
        let inspect = Arc::clone(&channel.route.inspect);
        let (type_name, cap, period, fifo_cap, equal_stamps, allow_zero) = (
            channel.route.type_name,
            channel.route.cap,
            channel.route.period,
            channel.route.fifo_cap,
            channel.route.equal_stamps,
            channel.route.allow_zero,
        );
        channel.subscriber = Some(
            self.session
                .declare_subscriber(channel.route.key.clone())
                .callback(move |sample: zenoh::sample::Sample| {
                    let (mutex, changed) = &*shared;
                    let mut state = mutex.lock().unwrap();
                    if !state.active || state.generation != generation || state.error.is_some() {
                        return;
                    }
                    let result = (|| -> Result<(), String> {
                        if sample.payload().len() > cap {
                            return Err("bounded wire payload exceeded".into());
                        }
                        if sample
                            .attachment()
                            .is_none_or(|value| value.to_bytes().as_ref() != type_name.as_bytes())
                        {
                            return Err("canonical protobuf type attachment differs".into());
                        }
                        let payload = sample.payload().to_bytes();
                        let value = inspect(payload.as_ref())?;
                        if value.time.is_zero() && !allow_zero {
                            return Err("positive acquisition stamp required".into());
                        }
                        match state.mode {
                            Mode::Prime
                                if state.target.is_none_or(|target| value.time == target) =>
                            {
                                state.prime = Some((value, payload.into_owned()));
                                state.mode = Mode::Frozen;
                            }
                            Mode::Record => {
                                if state.fifo.len() >= fifo_cap {
                                    return Err("bounded wire FIFO exceeded".into());
                                }
                                let last = state.last;
                                if last.is_some_and(|last| {
                                    value.time < last.time
                                        || value.time == last.time && !equal_stamps
                                }) || period.is_some_and(|p| {
                                    !value.time.as_nanos().is_multiple_of(p.as_nanos())
                                }) {
                                    return Err("nonmonotonic acquisition or wrong cadence".into());
                                }
                                if let Some(sequence) = last.and_then(|last| last.sequence)
                                    && value.sequence != sequence.checked_add(1)
                                {
                                    return Err("noncontiguous sequence".into());
                                }
                                state.last = Some(value);
                                state.fifo.push_back(payload.into_owned());
                            }
                            _ => {}
                        }
                        Ok(())
                    })();
                    if let Err(error) = result {
                        state.error = Some(error);
                    }
                    changed.notify_all();
                })
                .wait()
                .unwrap(),
        );
    }
    /// Match on the real sending session before a measured acquisition. The
    /// temporary publishers send no data and are dropped before returning.
    pub fn matching(&self, sender: &zenoh::Session) -> Vec<bool> {
        self.channels
            .iter()
            .map(|channel| {
                sender
                    .declare_publisher(channel.route.key.clone())
                    .wait()
                    .unwrap()
                    .matching_status()
                    .wait()
                    .unwrap()
                    .matching()
            })
            .collect()
    }
    pub fn ready(&self, sender: &zenoh::Session) {
        self.ready_in_phase(sender, "ready");
    }
    pub fn ready_in_phase(&self, sender: &zenoh::Session, phase: &str) {
        assert!(phase.len() <= 64);
        self.check_clock();
        let mut publishers: Vec<_> = self
            .channels
            .iter()
            .filter(|channel| channel.subscriber.is_some())
            .map(|channel| {
                sender
                    .declare_publisher(channel.route.key.clone())
                    .wait()
                    .unwrap()
            })
            .collect();
        // Require the sending session's Clock subscriber route before publishing.
        if let Some((_, _, key)) = &self.clock {
            publishers.push(sender.declare_publisher(key.clone()).wait().unwrap());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            if publishers
                .iter()
                .all(|publisher| publisher.matching_status().wait().unwrap().matching())
            {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "actual per-route subscriber matching deadline: phase={phase}"
            );
            std::thread::yield_now();
        }
        for channel in self
            .channels
            .iter()
            .filter(|channel| channel.subscriber.is_some())
        {
            expect_discovery_until_phase(
                &self.session,
                &channel.route.key,
                "MP",
                channel.route.type_name,
                true,
                deadline,
                phase,
            );
        }
        if let Some((_, _, key)) = &self.clock {
            expect_discovery_until_phase(
                &self.session,
                key,
                "MP",
                "gz.msgs.Clock",
                true,
                deadline,
                phase,
            );
        }
        self.input_presence(true, deadline, phase);
        self.check_clock();
    }
    pub fn expect_inputs(&mut self, routes: Vec<(String, &'static str)>) {
        assert!(
            self.input_metadata.is_empty()
                && self.input_publishers.is_empty()
                && !routes.is_empty()
                && routes.len() <= 24
        );
        // These same handles witness admission, every command, reconnect/reset
        // and retirement. Do not create replacement witnesses at a boundary.
        self.input_publishers = routes
            .iter()
            .map(|(key, _)| self.session.declare_publisher(key.clone()).wait().unwrap())
            .collect();
        self.input_metadata = routes;
    }
    fn input_presence(&self, present: bool, deadline: Instant, phase: &str) {
        assert_eq!(self.input_publishers.len(), self.input_metadata.len());
        for ((key, types), publisher) in self.input_metadata.iter().zip(&self.input_publishers) {
            loop {
                let matching = publisher.matching_status().wait().unwrap().matching();
                if matching == present {
                    break;
                }
                assert!(
                    Instant::now() < deadline,
                    "actual input route lifetime deadline: phase={phase} present={present} route={key} expected_matching={present} current_matching={matching} remaining_ns={}",
                    deadline
                        .saturating_duration_since(Instant::now())
                        .as_nanos()
                );
                std::thread::yield_now();
            }
            expect_discovery_until_phase(&self.session, key, "MS", types, present, deadline, phase);
        }
    }
    pub fn send_wrench(&self, body: u64, input: WrenchInput, spatial: bool) {
        assert_eq!(self.input_publishers.len(), 3);
        assert_eq!(self.input_metadata.len(), 3);
        let slot = match input {
            WrenchInput::OnceForce | WrenchInput::OnceTorque => 0,
            WrenchInput::PersistentForce | WrenchInput::PersistentTorque => 1,
            WrenchInput::Clear => 2,
        };
        assert_eq!(
            self.input_metadata[slot].1,
            if slot == 2 {
                "gz.msgs.Entity"
            } else {
                "gz.msgs.EntityWrench"
            }
        );
        let publisher = &self.input_publishers[slot];
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            let matching = publisher.matching_status().wait().unwrap().matching();
            if matching {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "actual wrench input matching deadline: phase=command present=true route={} expected_matching=true current_matching={matching} remaining_ns={}",
                self.input_metadata[slot].0,
                deadline
                    .saturating_duration_since(Instant::now())
                    .as_nanos()
            );
            std::thread::yield_now();
        }
        publish_wrench(publisher, body, input, spatial);
    }
    pub fn session(&self) -> &zenoh::Session {
        &self.session
    }
    pub fn start_recording(&mut self, slot: usize) {
        self.check_clock();
        let channel = &self.channels[slot];
        let mut state = channel.state.0.lock().unwrap();
        assert!(
            channel.subscriber.is_some()
                && state.error.is_none()
                && state.mode == Mode::Frozen
                && state.fifo.is_empty()
        );
        state.last = None;
        state.mode = Mode::Record;
    }
    pub fn observe_clock(&mut self, key: String) {
        assert!(self.clock.is_none());
        let shared = Arc::new((Mutex::new(ClockObservation::default()), Condvar::new()));
        let observed = Arc::clone(&shared);
        let subscriber = self
            .session
            .declare_subscriber(key.clone())
            .callback(move |sample: zenoh::sample::Sample| {
                let (mutex, changed) = &*observed;
                let mut saved = mutex.lock().unwrap();
                if saved.error.is_some() {
                    return;
                }
                let result = (|| -> Result<Duration, String> {
                    if sample.payload().len() > 8192 {
                        return Err("bounded Clock payload exceeded".into());
                    }
                    if sample
                        .attachment()
                        .is_none_or(|value| value.to_bytes().as_ref() != b"gz.msgs.Clock")
                    {
                        return Err("canonical Clock attachment differs".into());
                    }
                    let bytes = sample.payload().to_bytes();
                    let message = gz_sim_proto::msgs::Clock::decode(bytes.as_ref())
                        .map_err(|error| error.to_string())?;
                    if message.header.is_some() || message.encode_to_vec() != bytes.as_ref() {
                        return Err("canonical Clock shape differs".into());
                    }
                    let time =
                        |value: Option<&gz_sim_proto::msgs::Time>| -> Result<Duration, String> {
                            let value = value.ok_or("missing Clock time field")?;
                            if value.sec < 0
                                || !(0..1_000_000_000).contains(&value.nsec)
                                || value.sec > (i64::MAX - i64::from(value.nsec)) / 1_000_000_000
                            {
                                return Err("Clock time outside signed nanosecond bounds".into());
                            }
                            Ok(Duration::new(value.sec as u64, value.nsec as u32))
                        };
                    let sim = time(message.sim.as_ref())?;
                    time(message.real.as_ref())?;
                    time(message.system.as_ref())?;
                    Ok(sim)
                })();
                match result {
                    Ok(stamp) => match saved.revision.checked_add(1) {
                        Some(revision) => {
                            saved.stamp = Some(stamp);
                            saved.revision = revision;
                        }
                        None => saved.error = Some("Clock callback revision exhausted".into()),
                    },
                    Err(error) => saved.error = Some(error),
                }
                changed.notify_all();
            })
            .wait()
            .unwrap();
        self.clock = Some((subscriber, shared, key));
    }
    fn check_clock(&self) {
        if let Some((_, shared, _)) = &self.clock {
            let error = shared.0.lock().unwrap().error.clone();
            assert!(error.is_none(), "retained wire Clock failure: {error:?}");
        }
    }
    pub fn clock_revision(&self) -> u64 {
        let (_, shared, _) = self.clock.as_ref().expect("same-session Clock subscriber");
        let observed = shared.0.lock().unwrap();
        let (revision, error) = (observed.revision, observed.error.clone());
        drop(observed);
        assert!(error.is_none(), "retained wire Clock failure: {error:?}");
        revision
    }
    pub fn clock_observed_after(&self, expected: Duration, after: u64) -> bool {
        let (_, shared, _) = self.clock.as_ref().expect("same-session Clock subscriber");
        let observed = shared.0.lock().unwrap();
        let (reached, error) = (
            observed.reaches(expected, Some(after)),
            observed.error.clone(),
        );
        drop(observed);
        assert!(error.is_none(), "retained wire Clock failure: {error:?}");
        reached
    }
    pub fn wait_clock(&self, expected: Duration) {
        self.wait_clock_until(expected, None, Instant::now() + Duration::from_secs(5));
    }
    /// Actual fresh Clock callback, sharing the caller's existing phase deadline.
    /// This witnesses queue progress, not delivery of another publisher's data.
    pub fn wait_clock_after_until(&self, expected: Duration, after: u64, deadline: Instant) {
        self.wait_clock_until(expected, Some(after), deadline);
    }
    fn wait_clock_until(&self, expected: Duration, after: Option<u64>, deadline: Instant) {
        self.check_clock();
        assert!(
            Instant::now() < deadline,
            "actual same-session Clock phase deadline before wait"
        );
        let (_, shared, _) = self.clock.as_ref().expect("same-session Clock subscriber");
        let observed = shared.0.lock().unwrap();
        let (observed, _) = shared
            .1
            .wait_timeout_while(
                observed,
                deadline.saturating_duration_since(Instant::now()),
                |value| value.error.is_none() && !value.reaches(expected, after),
            )
            .unwrap();
        let error = observed.error.clone();
        let (stamp, revision) = (observed.stamp, observed.revision);
        let reached = observed.reaches(expected, after);
        drop(observed);
        assert!(error.is_none(), "retained wire Clock failure: {error:?}");
        assert!(
            Instant::now() < deadline,
            "actual same-session Clock phase deadline after wait: expected={expected:?} after={after:?} observed={stamp:?} revision={revision}"
        );
        assert!(
            reached,
            "actual same-session Clock fence: expected={expected:?} after={after:?} observed={stamp:?} revision={revision}"
        );
    }
    pub fn prime(&mut self, slot: usize, target: Duration) {
        self.check_clock();
        let channel = &self.channels[slot];
        assert!(channel.subscriber.is_some());
        let mut state = channel.state.0.lock().unwrap();
        assert!(state.error.is_none() && state.mode == Mode::Frozen && state.fifo.is_empty());
        state.prime = None;
        state.target = Some(target);
        state.mode = Mode::Prime;
    }
    pub fn prime_any(&mut self, slot: usize) {
        self.prime(slot, Duration::ZERO);
        self.channels[slot].state.0.lock().unwrap().target = None;
    }
    pub fn try_prime_packet(&self, slot: usize, timeout: Duration) -> Option<Vec<u8>> {
        self.check_clock();
        let (mutex, changed) = &*self.channels[slot].state;
        let state = mutex.lock().unwrap();
        let (state, _) = changed
            .wait_timeout_while(state, timeout, |state| {
                state.prime.is_none() && state.error.is_none()
            })
            .unwrap();
        assert!(state.error.is_none(), "wire callback: {:?}", state.error);
        state.prime.as_ref().map(|(_, bytes)| bytes.clone())
    }
    pub fn fail(&self, message: impl std::fmt::Display) -> ! {
        panic!("wire peer: {message}");
    }
    pub fn cutoff(&mut self, slot: usize) {
        self.check_clock();
        let channel = &self.channels[slot];
        let (mutex, changed) = &*channel.state;
        let deadline = Instant::now() + Duration::from_secs(5);
        let mut state = mutex.lock().unwrap();
        while state.prime.is_none() && state.error.is_none() {
            let left = deadline.saturating_duration_since(Instant::now());
            assert!(
                !left.is_zero(),
                "actual same-topic cutoff deadline: {}",
                channel.route.key
            );
            state = changed.wait_timeout(state, left).unwrap().0;
        }
        assert!(state.error.is_none(), "wire callback: {:?}", state.error);
        self.packets
            .push_back((slot, state.prime.as_ref().unwrap().1.clone()));
        self.check_clock();
    }
    pub fn arm(&mut self, slot: usize) {
        self.check_clock();
        let channel = &self.channels[slot];
        let mut state = channel.state.0.lock().unwrap();
        assert!(
            channel.subscriber.is_some()
                && state.error.is_none()
                && state.mode == Mode::Frozen
                && state.fifo.is_empty()
        );
        state.last = Some(state.prime.as_ref().expect("actual cutoff before arm").0);
        state.mode = Mode::Record;
    }
    pub fn drain(&mut self, slot: usize, count: usize) {
        self.drain_until(
            slot,
            count,
            Instant::now() + Duration::from_secs(5),
            "unspecified",
        );
    }
    pub fn drain_until(&mut self, slot: usize, count: usize, deadline: Instant, context: &str) {
        self.check_clock();
        assert!(context.len() <= 256);
        assert!(
            Instant::now() < deadline,
            "actual wire FIFO phase deadline before wait: context={context}"
        );
        assert!(count <= self.channels[slot].route.fifo_cap);
        let channel = &self.channels[slot];
        let (mutex, changed) = &*channel.state;
        let mut state = mutex.lock().unwrap();
        assert!(channel.subscriber.is_some() && state.mode == Mode::Record);
        while state.fifo.len() < count && state.error.is_none() {
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                let (received, error) = (state.fifo.len(), state.error.clone());
                drop(state);
                panic!(
                    "actual wire FIFO deadline: {} context={context} expected={count} received={received} callback_error={error:?}",
                    channel.route.key
                );
            }
            state = changed.wait_timeout(state, left).unwrap().0;
        }
        if Instant::now() >= deadline {
            let (received, error) = (state.fifo.len(), state.error.clone());
            drop(state);
            panic!(
                "actual wire FIFO phase deadline after wait: {} context={context} expected={count} received={received} callback_error={error:?}",
                channel.route.key
            );
        }
        assert!(state.error.is_none(), "wire callback: {:?}", state.error);
        assert_eq!(
            state.fifo.len(),
            count,
            "exact wire packet count: {}",
            channel.route.key
        );
        self.packets
            .extend(state.fifo.drain(..).map(|bytes| (slot, bytes)));
        self.check_clock();
    }
    pub fn try_packet(&mut self, slot: usize) -> Option<Vec<u8>> {
        self.check_clock();
        assert!(!self.packets.iter().any(|(owner, _)| *owner == slot));
        let mut state = self.channels[slot].state.0.lock().unwrap();
        assert!(state.error.is_none(), "wire callback: {:?}", state.error);
        state.fifo.pop_front()
    }
    pub fn packet(&mut self, slot: usize) -> Vec<u8> {
        self.check_clock();
        let (actual, bytes) = self
            .packets
            .pop_front()
            .expect("actual packet before decode");
        assert_eq!(actual, slot, "independent same-topic packet");
        bytes
    }
    pub fn unwatch(&mut self, slot: usize) {
        self.check_clock();
        let channel = &mut self.channels[slot];
        let mut state = channel.state.0.lock().unwrap();
        assert!(channel.subscriber.is_some() && state.error.is_none() && state.fifo.is_empty());
        assert!(!self.packets.iter().any(|(owner, _)| *owner == slot));
        state.active = false;
        state.mode = Mode::Frozen;
        drop(state);
        channel
            .subscriber
            .take()
            .unwrap()
            .undeclare()
            .wait()
            .unwrap();
    }
    pub fn assert_unwatched(&self, slot: usize) {
        self.check_clock();
        let channel = &self.channels[slot];
        let state = channel.state.0.lock().unwrap();
        assert!(
            channel.subscriber.is_none()
                && !state.active
                && state.error.is_none()
                && state.fifo.is_empty()
        );
    }
    pub fn finish(&self) {
        self.check_clock();
        assert!(self.packets.is_empty());
        for slot in 0..self.channels.len() {
            self.assert_unwatched(slot);
        }
        self.check_clock();
    }
    pub fn assert_publisher_retired_until(&self, slot: usize, deadline: Instant) {
        self.assert_publisher_retired_until_phase(slot, deadline, "publisher-retirement");
    }
    fn assert_publisher_retired_until_phase(&self, slot: usize, deadline: Instant, phase: &str) {
        self.check_clock();
        let channel = &self.channels[slot];
        expect_discovery_until_phase(
            &self.session,
            &channel.route.key,
            "MP",
            channel.route.type_name,
            false,
            deadline,
            phase,
        );
        self.check_clock();
    }
    pub fn assert_retired(&self, slot: usize) {
        self.assert_unwatched(slot);
        self.assert_publisher_retired_until(slot, Instant::now() + Duration::from_secs(5));
    }
    pub fn assert_all_retired_until(&self, deadline: Instant) {
        self.assert_all_retired_until_phase(deadline, "retirement");
    }
    fn assert_all_retired_until_phase(&self, deadline: Instant, phase: &str) {
        assert!(phase.len() <= 64);
        for slot in 0..self.channels.len() {
            self.assert_unwatched(slot);
            self.assert_publisher_retired_until_phase(slot, deadline, phase);
        }
        self.input_presence(false, deadline, phase);
        self.check_clock();
    }
    pub fn assert_all_retired(&self) {
        self.assert_all_retired_until(Instant::now() + Duration::from_secs(5));
    }
    pub fn assert_all_retired_in_phase(&self, phase: &str) {
        self.assert_all_retired_until_phase(Instant::now() + Duration::from_secs(5), phase);
    }
}

#[derive(Clone, Copy, Debug)]
pub enum WrenchInput {
    OnceForce,
    OnceTorque,
    PersistentForce,
    PersistentTorque,
    Clear,
}
pub fn send_wrench(
    session: &zenoh::Session,
    key: impl Fn(&str) -> String,
    body: u64,
    input: WrenchInput,
    spatial: bool,
) {
    use WrenchInput::*;
    let topic = match input {
        OnceForce | OnceTorque => "/world/default/wrench",
        PersistentForce | PersistentTorque => "/world/default/wrench/persistent",
        Clear => "/world/default/wrench/clear",
    };
    let publisher = session.declare_publisher(key(topic)).wait().unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    while !publisher.matching_status().wait().unwrap().matching() {
        assert!(
            Instant::now() < deadline,
            "actual wrench input matching deadline"
        );
        std::thread::yield_now();
    }
    publish_wrench(&publisher, body, input, spatial);
}
fn publish_wrench(
    publisher: &zenoh::pubsub::Publisher<'_>,
    body: u64,
    input: WrenchInput,
    spatial: bool,
) {
    use WrenchInput::*;
    use gz_sim_proto::msgs::{Entity, EntityWrench, Vector3d, Wrench, entity::Type};
    let entity = Entity {
        id: body,
        r#type: Type::Link as i32,
        ..Default::default()
    };
    if matches!(input, Clear) {
        publisher
            .put(entity.encode_to_vec())
            .attachment("gz.msgs.Entity")
            .wait()
            .unwrap();
    } else {
        let vectors: Vec<([f64; 3], [f64; 3])> = match input {
            OnceForce => vec![([4., 2., 6.], [0.; 3])],
            OnceTorque => vec![([0.; 3], [2., 4., 6.])],
            PersistentForce => vec![([1., 0.5, 1.5], [0.; 3]), ([3., 1.5, 4.5], [0.; 3])],
            PersistentTorque => vec![([0.; 3], [2., 1., 3.]), ([0.; 3], [4., 2., 3.])],
            Clear => unreachable!(),
        };
        let vector = |[x, y, z]: [f64; 3]| Vector3d {
            x,
            y,
            z,
            ..Default::default()
        };
        for (force, torque) in vectors {
            let (force, torque) = if spatial {
                (force, torque)
            } else {
                ([force[0], 0., 0.], [0., 0., torque[0]])
            };
            let message = EntityWrench {
                entity: Some(entity.clone()),
                wrench: Some(Wrench {
                    force: Some(vector(force)),
                    torque: Some(vector(torque)),
                    ..Default::default()
                }),
                ..Default::default()
            };
            publisher
                .put(message.encode_to_vec())
                .attachment("gz.msgs.EntityWrench")
                .wait()
                .unwrap();
        }
    }
}

/// Actual typed command publishers. A temporary same-session subscriber records
/// the bytes put on the wire; semantic admission is checked separately on Server.
pub struct Inputs {
    session: zenoh::Session,
    publishers: Vec<zenoh::pubsub::Publisher<'static>>,
    keys: Vec<String>,
    types: Vec<&'static str>,
}
impl Inputs {
    pub fn new(config: zenoh::Config, routes: Vec<(String, &'static str)>) -> Self {
        let (keys, types): (Vec<_>, Vec<_>) = routes.into_iter().unzip();
        assert!(!keys.is_empty() && keys.len() <= 24);
        let session = zenoh::open(config).wait().unwrap();
        for (index, key) in keys.iter().enumerate() {
            assert!(!keys[..index].contains(key));
        }
        let publishers = keys
            .iter()
            .map(|key| session.declare_publisher(key.clone()).wait().unwrap())
            .collect();
        Self {
            session,
            publishers,
            keys,
            types,
        }
    }
    pub fn matching(&self, slots: &[usize], expected: bool) -> bool {
        slots.iter().all(|&slot| {
            self.publishers[slot]
                .matching_status()
                .wait()
                .unwrap()
                .matching()
                == expected
        })
    }
    fn wait_transport_matching(&self, slots: &[usize], expected: bool, deadline: Instant) {
        while !self.matching(slots, expected) {
            assert!(
                Instant::now() < deadline,
                "actual typed input matching deadline"
            );
            std::thread::yield_now();
        }
    }
    pub fn wait_matching_until(&self, slots: &[usize], expected: bool, deadline: Instant) {
        self.wait_transport_matching(slots, expected, deadline);
        for &slot in slots {
            expect_discovery_until(
                &self.session,
                &self.keys[slot],
                "MS",
                self.types[slot],
                expected,
                deadline,
            );
        }
    }
    pub fn wait_matching(&self, slots: &[usize], expected: bool) {
        self.wait_matching_until(slots, expected, Instant::now() + Duration::from_secs(5));
    }
    pub fn send<M: Message>(&self, slot: usize, type_name: &'static str, message: &M) -> Vec<u8> {
        assert_eq!(type_name, self.types[slot]);
        self.wait_transport_matching(&[slot], true, Instant::now() + Duration::from_secs(5));
        let witness = self
            .session
            .declare_subscriber(self.keys[slot].clone())
            .with(zenoh::handlers::FifoChannel::new(1))
            .wait()
            .unwrap();
        let encoded = message.encode_to_vec();
        assert!(
            encoded.len() <= 65536,
            "bounded command payload before publication"
        );
        self.publishers[slot]
            .put(encoded)
            .attachment(type_name)
            .wait()
            .unwrap();
        let sample = witness
            .recv_timeout(Duration::from_secs(5))
            .unwrap()
            .expect("actual sent wire callback");
        assert_eq!(
            sample.attachment().unwrap().to_bytes().as_ref(),
            type_name.as_bytes()
        );
        let bytes = sample.payload().to_bytes().into_owned();
        assert!(bytes.len() <= 65536);
        assert!(
            witness.try_recv().unwrap().is_none(),
            "exactly one command witness"
        );
        witness.undeclare().wait().unwrap();
        bytes
    }
}
