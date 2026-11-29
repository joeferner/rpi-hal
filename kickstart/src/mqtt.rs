//! A Home Assistant session over MQTT 5: the connection, availability and
//! discovery every board does the same way, around what only the board
//! knows.
//!
//! ```ignore
//! struct Remote;
//!
//! impl mqtt::Board for Remote {
//!     fn discovery(&mut self, topics: &mqtt::Topics) -> Vec<mqtt::Message> {
//!         let device = mqtt::Device { name: "IR receiver", ..mqtt::Device::DEFAULT };
//!         vec![topics.entity("event", "remote", r#""name":"Remote""#, &device)]
//!     }
//!     async fn next(&mut self) -> mqtt::Message {
//!         let event = EVENTS.receive().await;
//!         mqtt::Message::new(TOPICS.topic("event"), event.to_string())
//!     }
//! }
//!
//! #[embassy_executor::task]
//! async fn mqtt_task(stack: Stack<'static>, config: MqttConfig<'static>, topics: Topics) -> ! {
//!     mqtt::run(stack, &config, &topics, &mut Remote).await
//! }
//! ```
//!
//! # What the session does
//!
//! - **Connects** to the broker in [`MqttConfig`](crate::mqtt::MqttConfig) (resolving its name over
//!   DNS), as client `<kind>-<mac>`, with a retained `offline` on
//!   `<kind>/<hostname>/status` as its will.
//! - **Announces**: publishes a retained `online` on that topic, then the
//!   board's [`Board::discovery`](crate::mqtt::Board::discovery) configs, retained.
//! - **Announces again** whenever Home Assistant publishes a live (not
//!   retained) `online` on `<discovery_prefix>/status`, which it does when
//!   it restarts.
//! - **Keeps the connection alive** with a ping every half keep-alive (60 s),
//!   and a socket timeout of one and a half, so a pulled cable is noticed
//!   on this side about when the broker publishes the will on its side.
//! - **Reconnects** after a lost connection in 2 s, and after a failed
//!   attempt with a backoff that doubles up to a minute.
//! - **Reports** whether it is connected through [`connected`](crate::mqtt::connected), for a
//!   status page.
//!
//! In between, it publishes whatever the board hands it from
//! [`Board::next`](crate::mqtt::Board::next), and passes it what arrives on the board's
//! [`Board::subscriptions`](crate::mqtt::Board::subscriptions).
//!
//! # One session per program
//!
//! [`connected`](crate::mqtt::connected) is a static, so a board runs one session. Nothing stops a
//! second one, but they would share that flag.
//!
//! # What stays the board's
//!
//! What its entities are, what its payloads look like, and when it has
//! something to say. [`Topics::entity`](crate::mqtt::Topics::entity) builds the boilerplate around a
//! discovery config (identity, availability, the device block), and the
//! board writes the fields particular to the entity.
//!
//! QoS is 0 throughout: a state that is retained and republished, or a
//! button press that is worthless late, gains nothing from redelivery.

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;
use core::convert::Infallible;
use core::fmt::{self, Write as _};
use core::future::Future;
use core::num::NonZero;
use core::sync::atomic::{AtomicBool, Ordering};

use embassy_futures::select::{Either3, select3};
use embassy_net::Stack;
use embassy_net::dns::{self, DnsQueryType};
use embassy_net::tcp::{ConnectError, TcpSocket};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use rust_mqtt::buffer::AllocBuffer;
use rust_mqtt::client::event::Event;
use rust_mqtt::client::options::{
    ConnectOptions, DisconnectOptions, PublicationOptions, SubscriptionOptions, TopicReference,
    WillOptions,
};
use rust_mqtt::client::{Client, MqttError};
use rust_mqtt::config::KeepAlive;
use rust_mqtt::types::{MqttBinary, MqttString, TopicFilter, TopicName};

use crate::logln;

const KEEP_ALIVE: NonZero<u16> = NonZero::new(60).unwrap();
const MAX_PACKET: NonZero<u32> = NonZero::new(4096).unwrap();
const SOCKET_BUFFER: usize = 2048;
const CONNECT_TIMEOUT: Duration = Duration::from_secs(10);
const FIRST_RETRY: Duration = Duration::from_secs(2);
const MAX_RETRY: Duration = Duration::from_secs(60);

/// The most topic filters a board may subscribe to, besides Home
/// Assistant's status. A SUBSCRIBE holds one of the client's slots until
/// its SUBACK arrives, and they are all sent before anything is read.
pub const MAX_SUBSCRIPTIONS: usize = 3;

const SUBSCRIBE_MAXIMUM: usize = MAX_SUBSCRIPTIONS + 1;
const RECEIVE_MAXIMUM: usize = 1;
const SEND_MAXIMUM: usize = 1;

type Session<'a, 'c, 's> = Client<
    'a,
    'c,
    TcpSocket<'s>,
    AllocBuffer,
    SUBSCRIBE_MAXIMUM,
    RECEIVE_MAXIMUM,
    SEND_MAXIMUM,
    0,
    0,
    0,
    0,
>;
type ClientError<'c> = MqttError<'c, 0>;

static CONNECTED: AtomicBool = AtomicBool::new(false);

/// Whether the session is up: connected, `online` and discovery published.
/// For a status page, or for a board deciding whether something is worth
/// handing to [`Board::next`] at all.
pub fn connected() -> bool {
    CONNECTED.load(Ordering::Relaxed)
}

/// Where the broker is and what Home Assistant calls things: the checked
/// form of the `[mqtt]` table (`config::MqttSettings`, with `config`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct MqttConfig<'a> {
    /// The broker: a name DNS can resolve, or an IPv4 address written out.
    /// Not a `.local` name; nothing here speaks mDNS as a client.
    pub host: &'a str,
    /// A port the broker serves MQTT **5** on.
    pub port: u16,
    /// Home Assistant's discovery prefix.
    pub discovery_prefix: &'a str,
    /// The device's name in Home Assistant, overriding the board's default.
    pub device_name: Option<&'a str>,
}

impl<'a> MqttConfig<'a> {
    /// MQTT's registered port.
    pub const DEFAULT_PORT: u16 = 1883;
    /// Home Assistant's own default.
    pub const DEFAULT_DISCOVERY_PREFIX: &'static str = "homeassistant";

    /// A broker at `host`, with every other setting at its default.
    pub const fn new(host: &'a str) -> Self {
        MqttConfig {
            host,
            port: Self::DEFAULT_PORT,
            discovery_prefix: Self::DEFAULT_DISCOVERY_PREFIX,
            device_name: None,
        }
    }

    /// This configuration, copied somewhere that lasts as long as the
    /// program, which is how long [`run`] holds it. Leaks the strings: a
    /// few bytes, once, at boot.
    pub fn leak(&self) -> MqttConfig<'static> {
        MqttConfig {
            host: String::from(self.host).leak(),
            port: self.port,
            discovery_prefix: String::from(self.discovery_prefix).leak(),
            device_name: self.device_name.map(|name| &*String::from(name).leak()),
        }
    }
}

/// One message to publish.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Message {
    /// The topic. One MQTT refuses (empty, or with a wildcard) is logged
    /// and skipped rather than ending the session.
    pub topic: String,
    /// The payload, usually JSON.
    pub payload: String,
    /// Whether the broker keeps it for later subscribers.
    pub retain: bool,
}

impl Message {
    /// A message that is not retained.
    pub fn new(topic: impl Into<String>, payload: impl Into<String>) -> Self {
        Message {
            topic: topic.into(),
            payload: payload.into(),
            retain: false,
        }
    }

    /// A retained message.
    pub fn retained(topic: impl Into<String>, payload: impl Into<String>) -> Self {
        Message {
            retain: true,
            ..Message::new(topic, payload)
        }
    }
}

/// The device block of a discovery config: what Home Assistant shows on
/// the device's page.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Device<'a> {
    /// The device's name. Entity names are shown after it.
    pub name: &'a str,
    /// Who made it.
    pub manufacturer: &'a str,
    /// What it is.
    pub model: &'a str,
    /// The firmware's version, usually `env!("CARGO_PKG_VERSION")`.
    pub sw_version: &'a str,
    /// Whether to link the device page to `http://<hostname>.local/`.
    pub configuration_url: bool,
}

impl Device<'_> {
    /// An unnamed DIY device with a web page.
    pub const DEFAULT: Device<'static> = Device {
        name: "",
        manufacturer: "DIY",
        model: "",
        sw_version: "",
        configuration_url: true,
    };
}

/// Every topic a board's session uses, built once from its identity.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Topics {
    /// `<kind>-<mac>`: the client ID, and the device's identity in Home
    /// Assistant. The MAC rather than the hostname, so a rename keeps the
    /// device's history.
    pub id: String,
    /// The hostname, which object IDs (and so entity IDs) are built from.
    pub hostname: String,
    /// `<kind>/<hostname>`: the board's own topics live under it.
    pub root: String,
    /// `<root>/status`: `online`, or the will's `offline`.
    pub status: String,
    /// Home Assistant's discovery prefix.
    pub discovery_prefix: String,
    /// `<discovery_prefix>/status`, where Home Assistant says it started.
    pub home_assistant_status: String,
}

impl Topics {
    /// The topics for a board of `kind` (a short, lowercase word naming
    /// what it is: `epson`, `ir`) called `hostname`, with Ethernet address
    /// `mac`.
    pub fn new(kind: &str, hostname: &str, mac: [u8; 6], config: &MqttConfig<'_>) -> Self {
        let mut id = format!("{kind}-");
        for byte in mac {
            let _ = write!(id, "{byte:02x}");
        }
        let root = format!("{kind}/{hostname}");
        Topics {
            id,
            hostname: String::from(hostname),
            status: format!("{root}/status"),
            root,
            discovery_prefix: String::from(config.discovery_prefix),
            home_assistant_status: format!("{}/status", config.discovery_prefix),
        }
    }

    /// `<root>/<leaf>`.
    pub fn topic(&self, leaf: &str) -> String {
        format!("{}/{leaf}", self.root)
    }

    /// The retained discovery config for entity `key`, a Home Assistant
    /// `component` (`switch`, `sensor`, `event`, …).
    ///
    /// `fields` are the entity's own members, written as JSON without the
    /// braces: `"name":"Power","command_topic":"…"`. Around them go the
    /// ones every entity has: `unique_id` `<id>-<key>`, `object_id`
    /// `<hostname>_<key>`, the availability topic, and the device block.
    pub fn entity(&self, component: &str, key: &str, fields: &str, device: &Device<'_>) -> Message {
        let mut payload = format!(
            r#"{{"unique_id":{},"object_id":{},"#,
            Json(&format!("{}-{key}", self.id)),
            Json(&format!("{}_{key}", self.hostname)),
        );
        payload.push_str(fields);
        let _ = write!(
            payload,
            r#","availability_topic":{},"device":{{"identifiers":[{}],"name":{},"manufacturer":{},"model":{},"sw_version":{}"#,
            Json(&self.status),
            Json(&self.id),
            Json(device.name),
            Json(device.manufacturer),
            Json(device.model),
            Json(device.sw_version),
        );
        if device.configuration_url {
            let _ = write!(
                payload,
                r#","configuration_url":{}"#,
                Json(&format!("http://{}.local/", self.hostname))
            );
        }
        payload.push_str("}}");
        Message::retained(
            format!(
                "{}/{component}/{}/{key}/config",
                self.discovery_prefix, self.id
            ),
            payload,
        )
    }
}

/// A string as a JSON string literal, quoted and escaped:
/// `format!("\"name\":{}", Json(name))`.
pub struct Json<'a>(pub &'a str);

impl fmt::Display for Json<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_char('"')?;
        for c in self.0.chars() {
            match c {
                '"' => f.write_str("\\\"")?,
                '\\' => f.write_str("\\\\")?,
                '\n' => f.write_str("\\n")?,
                '\r' => f.write_str("\\r")?,
                '\t' => f.write_str("\\t")?,
                c if (c as u32) < 0x20 => write!(f, "\\u{:04x}", c as u32)?,
                c => f.write_char(c)?,
            }
        }
        f.write_char('"')
    }
}

/// What a board brings to the session.
pub trait Board {
    /// The retained discovery configs, usually built with
    /// [`Topics::entity`]. Published on every connect and every time Home
    /// Assistant restarts.
    fn discovery(&mut self, topics: &Topics) -> Vec<Message>;

    /// Topic filters to subscribe to, such as `<root>/+/set` for commands.
    /// At most [`MAX_SUBSCRIPTIONS`]; any more are logged and skipped.
    fn subscriptions(&self, topics: &Topics) -> Vec<String> {
        let _ = topics;
        Vec::new()
    }

    /// The session is up: `online` and discovery have gone out. Anything
    /// the board was holding from before the connection is now either
    /// worth publishing or worth dropping, and this is where to decide.
    fn on_connect(&mut self) {}

    /// The session has ended, for whatever reason.
    fn on_disconnect(&mut self) {}

    /// The next message the board wants published. Waited on alongside
    /// the network and the keep-alive timer, and dropped whenever either
    /// of those comes first, so it must be cancel-safe: dropping it before
    /// it completes must lose nothing. A channel's `receive`, or a timer
    /// followed by synchronous work, both are.
    fn next(&mut self) -> impl Future<Output = Message>;

    /// A message on one of [`subscriptions`](Self::subscriptions).
    /// `retained` is whether the broker had kept it: a retained command
    /// replays on every reconnect, and is usually best ignored.
    fn on_message(&mut self, topic: &str, payload: &[u8], retained: bool) {
        let _ = (topic, payload, retained);
    }
}

/// Runs the session for as long as the program does, reconnecting as
/// needed. See the module's documentation for what it does.
pub async fn run<B: Board>(
    stack: Stack<'_>,
    config: &MqttConfig<'_>,
    topics: &Topics,
    board: &mut B,
) -> ! {
    let mut retry = FIRST_RETRY;
    loop {
        stack.wait_config_up().await;
        let mut connected = false;
        let error = session(stack, config, topics, board, &mut connected).await;
        if CONNECTED.swap(false, Ordering::Relaxed) {
            board.on_disconnect();
        }
        if connected {
            retry = FIRST_RETRY;
            logln!(
                "mqtt: connection lost ({error}); reconnecting in {} s",
                retry.as_secs()
            );
        } else {
            logln!(
                "mqtt: could not connect to {}:{} ({error}); trying again in {} s",
                config.host,
                config.port,
                retry.as_secs()
            );
        }
        Timer::after(retry).await;
        if !connected {
            retry = (retry * 2).min(MAX_RETRY);
        }
    }
}

enum Error {
    Resolve(dns::Error),
    NoAddress,
    Connect(ConnectError),
    ConnectTimeout,
    Topic,
    Mqtt(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Resolve(e) => write!(f, "name did not resolve: {e:?}"),
            Error::NoAddress => f.write_str("name resolved to no IPv4 address"),
            Error::Connect(e) => write!(f, "TCP connect failed: {e:?}"),
            Error::ConnectTimeout => f.write_str("TCP connect timed out"),
            Error::Topic => f.write_str("a topic built from the settings is not valid"),
            Error::Mqtt(e) => write!(f, "{e}"),
        }
    }
}

async fn session<B: Board>(
    stack: Stack<'_>,
    config: &MqttConfig<'_>,
    topics: &Topics,
    board: &mut B,
    connected: &mut bool,
) -> Error {
    let Some(status) = topic(&topics.status) else {
        return Error::Topic;
    };
    let Ok(client_id) = MqttString::from_str(&topics.id) else {
        return Error::Topic;
    };
    let mut wanted = board.subscriptions(topics);
    if wanted.len() > MAX_SUBSCRIPTIONS {
        logln!(
            "mqtt: {} subscriptions asked for, {MAX_SUBSCRIPTIONS} allowed; the rest are skipped",
            wanted.len()
        );
        wanted.truncate(MAX_SUBSCRIPTIONS);
    }
    wanted.insert(0, topics.home_assistant_status.clone());
    let mut filters = Vec::with_capacity(wanted.len());
    for name in &wanted {
        match filter(name) {
            Some(f) => filters.push(f),
            None => return Error::Topic,
        }
    }

    let will = WillOptions::new(
        status.as_borrowed(),
        MqttBinary::from_slice_unchecked(b"offline"),
    )
    .retain();
    let options = ConnectOptions::new()
        .clean_start()
        .keep_alive(KeepAlive::Seconds(KEEP_ALIVE))
        .maximum_packet_size(MAX_PACKET)
        .will(will);

    let address = match stack.dns_query(config.host, DnsQueryType::A).await {
        Ok(addresses) => match addresses.first() {
            Some(&address) => address,
            None => return Error::NoAddress,
        },
        Err(e) => return Error::Resolve(e),
    };

    let mut rx = [0u8; SOCKET_BUFFER];
    let mut tx = [0u8; SOCKET_BUFFER];
    let mut socket = TcpSocket::new(stack, &mut rx, &mut tx);
    socket.set_timeout(Some(Duration::from_secs(
        u64::from(KEEP_ALIVE.get()) * 3 / 2,
    )));
    match with_timeout(CONNECT_TIMEOUT, socket.connect((address, config.port))).await {
        Ok(Ok(())) => {}
        Ok(Err(e)) => return Error::Connect(e),
        Err(_) => {
            socket.abort();
            return Error::ConnectTimeout;
        }
    }

    let mut buffer = AllocBuffer;
    let mut client = Session::new(&mut buffer);
    let Err(failure) = converse(
        &mut client,
        socket,
        &options,
        client_id,
        status.as_borrowed(),
        filters,
        config,
        topics,
        board,
        connected,
    )
    .await;

    let fatal = matches!(
        failure,
        MqttError::Network(_)
            | MqttError::Server
            | MqttError::Alloc
            | MqttError::Disconnect { .. }
            | MqttError::EnhancedAuthFailed(_)
            | MqttError::RecoveryRequired
    );
    let error = Error::Mqtt(format!("{failure:?}"));
    let socket = if fatal {
        client.abort().await.ok()
    } else {
        client.disconnect(&DisconnectOptions::new()).await.ok()
    };
    if let Some(mut socket) = socket {
        socket.abort();
        let _ = with_timeout(Duration::from_secs(1), socket.flush()).await;
    }
    error
}

#[allow(clippy::too_many_arguments)]
async fn converse<'c, 's, B: Board>(
    client: &mut Session<'_, 'c, 's>,
    socket: TcpSocket<'s>,
    options: &ConnectOptions<'_>,
    client_id: MqttString<'_>,
    status: TopicName<'_>,
    filters: Vec<TopicFilter<'_>>,
    config: &MqttConfig<'_>,
    topics: &Topics,
    board: &mut B,
    connected: &mut bool,
) -> Result<Infallible, ClientError<'c>> {
    client
        .connect(socket, options, Some(client_id.as_borrowed()))
        .await?;
    *connected = true;
    logln!(
        "mqtt: connected to {}:{} as {}",
        config.host,
        config.port,
        topics.id
    );

    for filter in filters {
        client
            .subscribe(filter, &SubscriptionOptions::new())
            .await?;
    }
    client
        .publish(
            &PublicationOptions::new(TopicReference::Name(status)).retain(),
            "online".into(),
        )
        .await?;
    announce(client, topics, board).await?;
    board.on_connect();
    CONNECTED.store(true, Ordering::Relaxed);

    let keep_alive = match client.shared_config().keep_alive {
        KeepAlive::Seconds(seconds) => Duration::from_secs(u64::from(seconds.get())),
        KeepAlive::Infinite => Duration::from_secs(u64::from(KEEP_ALIVE.get())),
    };
    let ping_every = keep_alive / 2;
    let mut next_ping = Instant::now() + ping_every;

    loop {
        // `poll_header` is cancel-safe, and `Board::next` is required to
        // be, so whichever of the three loses the race loses nothing.
        match select3(client.poll_header(), board.next(), Timer::at(next_ping)).await {
            Either3::First(header) => {
                let event = client.poll_body(header?).await?;
                if handle(event, topics, board) {
                    logln!("mqtt: Home Assistant started; announcing again");
                    announce(client, topics, board).await?;
                }
            }
            Either3::Second(message) => publish(client, &message).await?,
            Either3::Third(()) => {
                client.ping().await?;
                next_ping = Instant::now() + ping_every;
            }
        }
    }
}

async fn announce<'c, B: Board>(
    client: &mut Session<'_, 'c, '_>,
    topics: &Topics,
    board: &mut B,
) -> Result<(), ClientError<'c>> {
    for message in board.discovery(topics) {
        publish(client, &message).await?;
    }
    Ok(())
}

async fn publish<'c>(
    client: &mut Session<'_, 'c, '_>,
    message: &Message,
) -> Result<(), ClientError<'c>> {
    let Some(name) = topic(&message.topic) else {
        logln!("mqtt: not a topic MQTT allows: {}", message.topic);
        return Ok(());
    };
    let mut options = PublicationOptions::new(TopicReference::Name(name));
    if message.retain {
        options = options.retain();
    }
    client
        .publish(&options, message.payload.as_str().into())
        .await?;
    Ok(())
}

/// Passes an incoming message on. `true` when Home Assistant announced it
/// has (re)started, which is the cue to announce again.
fn handle<B: Board>(event: Event<'_, 0, 0>, topics: &Topics, board: &mut B) -> bool {
    match event {
        Event::Publish(publish) => {
            let Some(name) = publish.topic.name() else {
                return false;
            };
            let name: &MqttString<'_> = name.as_ref();
            let name = name.as_str();
            if name == topics.home_assistant_status {
                // The retained one arrives on every subscribe, right after
                // this session announced anyway.
                return &*publish.message == b"online" && !publish.retain;
            }
            board.on_message(name, &publish.message, publish.retain);
        }
        Event::Suback(suback) if suback.reason_code.is_erroneous() => {
            logln!(
                "mqtt: broker refused a subscription ({:?})",
                suback.reason_code
            );
        }
        _ => {}
    }
    false
}

fn topic(name: &str) -> Option<TopicName<'_>> {
    TopicName::new(MqttString::from_str(name).ok()?)
}

fn filter(name: &str) -> Option<TopicFilter<'_>> {
    TopicFilter::new(MqttString::from_str(name).ok()?)
}

#[cfg(test)]
mod tests {
    use alloc::string::ToString;

    use super::*;

    const MAC: [u8; 6] = [0xb8, 0x27, 0xeb, 0x01, 0x02, 0x03];

    fn topics() -> Topics {
        Topics::new("ir", "basement-ir", MAC, &MqttConfig::new("broker"))
    }

    #[test]
    fn topics_from_identity() {
        let t = topics();
        assert_eq!(t.id, "ir-b827eb010203");
        assert_eq!(t.root, "ir/basement-ir");
        assert_eq!(t.status, "ir/basement-ir/status");
        assert_eq!(t.home_assistant_status, "homeassistant/status");
        assert_eq!(t.topic("event"), "ir/basement-ir/event");
    }

    #[test]
    fn entity_config() {
        let device = Device {
            name: "Basement \"IR\" receiver",
            model: "Pi 3B+",
            sw_version: "0.2.0",
            ..Device::DEFAULT
        };
        let message = topics().entity("event", "remote", r#""name":"Remote""#, &device);
        assert!(message.retain);
        assert_eq!(
            message.topic,
            "homeassistant/event/ir-b827eb010203/remote/config"
        );
        assert_eq!(
            message.payload,
            concat!(
                r#"{"unique_id":"ir-b827eb010203-remote","object_id":"basement-ir_remote","name":"Remote","#,
                r#""availability_topic":"ir/basement-ir/status","device":{"identifiers":["ir-b827eb010203"],"#,
                r#""name":"Basement \"IR\" receiver","manufacturer":"DIY","model":"Pi 3B+","sw_version":"0.2.0","#,
                r#""configuration_url":"http://basement-ir.local/"}}"#,
            )
        );
    }

    #[test]
    fn json_escapes() {
        assert_eq!(Json("a\"b\\c\n\u{1}").to_string(), r#""a\"b\\c\n\u0001""#);
    }
}
