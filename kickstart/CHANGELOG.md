# Changelog

Notable changes to `rpi-kickstart`, in the format of
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/). This crate
follows [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- **`console::Level::Debug` and `debugln!`**, printed with a `debug: `
  prefix. Syslog leaves these lines out by default; `level = "debug"` in
  the `[syslog]` table sends them. Breaking for a `match` on `Level` with no
  wildcard arm.

## [0.6.0] - 2026-12-10

### Added

- **`syslog`**: the console sent over UDP syslog as well, RFC 5424, one
  line per datagram. The console hands every line to a 64 KiB queue
  (`syslog::QUEUE_CAPACITY`) inside the critical section it already holds,
  so `logln!` never waits on the network and is still safe from an
  interrupt handler. `syslog::run` sends the queue, from the lines logged
  at boot onward, each with its uptime and a per-boot sequence number;
  resolves the collector again every 10 minutes; and keeps lines queued
  while there is no route. A full queue drops new lines, a rate limit holds
  a board to 50 lines a second in bursts of 200, and a `syslog: dropped N
  line(s)` line marks each gap. `syslog::disable` is for a board with no
  `[syslog]` table, and `syslog::stats` gives the counts. Uses `clock` for
  timestamps and `entropy` for a boot ID when they are on. With `config`,
  `config::SyslogSettings` is the `[syslog]` table (`host`, `port`,
  `level`).
- **Severity on the console**: `warnln!`, `errln!` and `critln!` log at
  `console::Level::Warning`, `Error` and `Crit`, printed with a `warn: `,
  `error: ` or `crit: ` prefix; `logln!` is `Level::Info` and prints as
  before. `Level::severity()` gives the RFC 5424 number.
- **`mqtt`**: a Home Assistant session over MQTT 5, the one the Epson
  projector bridge and the IR receiver board each had a copy of.
  `mqtt::run` connects with a retained `offline` will, publishes a retained
  `online` and the board's discovery configs, announces again when Home
  Assistant restarts, pings every half keep-alive, and reconnects with
  backoff; `mqtt::connected()` reports it. A board implements
  `mqtt::Board` for its discovery configs, the messages it publishes and
  the commands it takes. `mqtt::Topics` builds the `<kind>-<mac>` identity
  and topics, and `Topics::entity` the boilerplate of a discovery config.
  With `config`, `config::MqttSettings` is the `[mqtt]` table (`host`,
  `port`, `discovery_prefix`, `device_name`), checked by the new
  `config::value::topic_prefix` and `config::value::display_name`.
- **`net::Hardware::other_usb`** hands every device on the USB bus that is
  not the Ethernet chip to the board, during the Ethernet walk. The walk
  owns the address allocator and hub topology a device needs to be brought
  up, and resetting the root port for a second walk would reset the
  Ethernet chip, so this is the only way a board running on Ethernet can
  also use a USB device such as a serial adapter. With it set, the walk
  visits every port instead of stopping at the chip.
- **`console-ring`**: `console::ring::Tee` wraps any console sink and also
  keeps the last 16 KiB written in RAM; `console::ring::contents()` reads it
  back. With `web`, `web::console_log` is a handler serving it as plain
  text. A board with nothing on its UART can show its boot log over HTTP.

### Changed

- **The console formats each message once**, into a fixed 1 KiB buffer
  (`console::LINE_CAPACITY`), before writing the stamped line to its sink.
  Output is byte-for-byte the same, except that a message longer than
  1 KiB is now cut at a character boundary and ends in `…`.
  `console::write_line` takes a `Level` first; it is the macros' backing
  function and not meant to be called directly.
- **`tls::TlsStream` is generic over its transport.** `TlsStream<'s>`,
  which could only wrap an `embassy-net` `TcpSocket<'s>`, is now
  `TlsStream<S>` over any `S: embedded_io_async::Read + Write`, so TLS can
  run through another `TlsStream` (an HTTPS proxy's tunnel) or any other
  byte stream. A `TcpSocket` caller's `connect` is unchanged; a named type
  becomes `TlsStream<TcpSocket<'_>>`. `into_socket` is renamed
  `into_inner`, and `Error::Socket` now reads "transport error".
- **`tls` no longer enables `embassy-net`.** Nothing in it names a socket
  any more; `https`, which does, now enables `embassy-net/tcp` itself. A
  board using `tls` over an `embassy-net` socket already depends on
  `embassy-net` to make one.
- **`picoserve` 0.19 → 0.21 and `heapless` 0.8 → 0.9.** A board using
  `web` or `auth` must move its own `picoserve` to 0.21 so its routes and
  kickstart's are the same crate. `auth::decoded_path` now returns a
  `heapless` 0.9 `String`.
- **`rpi-hal` 0.11 → 0.12 and `rpi-hal-embassy` 0.11 → 0.12.** A
  consumer's own `rpi-hal` and `rpi-hal-embassy` must move with them,
  since their types cross this crate's API.

## [0.5.0] - 2026-11-02

### Added

- **A `bcm2712` feature, and a heap over all of a Pi 5's RAM.** The
  feature names the chip, forwarding to `rpi-hal`'s like `bcm2711` does,
  and with it `heap::init` gives the allocator the board's RAM above the
  first gigabyte (`rpi_hal::mem::high_ram_region`) as well as the
  firmware's share below it: 8182 MiB on an 8 GB board, where it was 1014.

### Changed

- **`rpi-hal` 0.10 → 0.11 and `rpi-hal-embassy` 0.10 → 0.11.** A
  consumer's own `rpi-hal` and `rpi-hal-embassy` must move with them,
  since their types cross this crate's API. The `bcm2712` heap above
  needs 0.11's `mem::high_ram_region`.
- **The heap is `rlsf`'s TLSF driven directly**, in place of
  `embedded-alloc`'s wrapper of the same allocator, which takes one
  region where a Pi 5's heap is two. Same allocator, same `heap::init`
  and `heap::usage`; `embedded-alloc` is no longer a dependency.

### Fixed

- **`storage::mount` printed 512-byte clusters as "0 KiB".** The mount
  line gave the cluster size in whole KiB, and 512 bytes, which the small
  FAT32 boot partition of a Raspberry Pi OS card uses, rounded down to 0.
  Sizes under 1 KiB are now printed in bytes.

## [0.4.0] - 2026-10-17

### Changed

- **`rpi-hal` 0.9 → 0.10 and `rpi-hal-embassy` 0.9 → 0.10.** Breaking only
  in that a consumer's own `rpi-hal` and `rpi-hal-embassy` must move with
  them, since their types cross this crate's API. Nothing in this crate
  changed. `rpi-hal` 0.10's preliminary Pi 5 support has no `bcm2712`
  feature here yet; the chip features this crate forwards are unchanged.

## [0.3.0] - 2026-10-16

### Added

- **Heap and card series for `/metrics`.** `Exposition::heap(prefix)`, with
  `heap`, writes `<prefix>_heap_used_bytes` and `<prefix>_heap_free_bytes`
  from the new `heap::usage()`. `Exposition::card(prefix, &counters)`, with
  `storage`, writes `<prefix>_card_commands_total` and
  `<prefix>_card_blocks_total`, each split `op="read"` and `op="write"`,
  from the `resident_fat::counted::Counters` a board's card counts into —
  commands beside blocks, because a card charges per command.
- **Build identity on `/metrics`.** `<prefix>_build_info` now carries
  `git` (the commit), `dirty` (uncommitted changes to tracked files) and
  `lock` (the first eight hex digits of `Cargo.lock`'s SHA-256) beside
  `version`, so boards on one version but built after a `cargo update` are
  told apart. Captured on the host by the new `metrics-build` feature —
  `metrics::build::emit()` from the board's `build.rs` — and read on the
  device by `rpi_kickstart::build_info!()`; anything not found is
  `unknown`.

### Changed

- **Moved into [joeferner/rpi-hal](https://github.com/joeferner/rpi-hal)**,
  beside the crates it builds on; the old `rpi-kickstart` repository is
  archived. The manifest's `repository` points there and its new
  `homepage` at <https://joeferner.github.io/rpi-hal/crates/kickstart/>.
- **SNTP retries back off exponentially.** After a failed sync `sntp::run`
  waits 1 s, then 2 s, 4 s, … doubling up to `NtpConfig::retry_interval`
  (still 30 s by default), and starts over at 1 s after a success.
  `retry_interval` is now the cap rather than a fixed wait, so a pool server
  that does not answer at boot no longer leaves the clock unset for 30 s.
- **`Exposition::build_info` takes a `&metrics::BuildInfo`** rather than a
  version string. A board passes `&rpi_kickstart::build_info!()`, and adds
  `rpi-kickstart` with `metrics-build` as a build-dependency and a
  `build.rs` calling `metrics::build::emit()`.
- **`embedded-alloc` 0.6 → 0.7**, behind `heap`, for `used`/`free` on the
  TLSF heap. A board using `heap` names no `embedded-alloc` of its own, so
  nothing moves on its side.

## [0.2.0] - 2026-10-07

### Added

- **Outbound notifications**, behind a `notify` feature.
  `notify::Notification` is a title, a body, a `Priority` — ntfy's 1–5
  levels, chosen so a phone's own rules can tell an alarm from a
  heartbeat — and tags. `notify::Channel` is the transport, the plug
  point for a board's own; `Ntfy` (push to a topic, everything but the
  body in headers, the title made single-line first) and `Resend` (email,
  a hand-escaped JSON body) ship. Each send logs its outcome, a refusal
  with the start of the server's answer. Moved from the water sensor,
  which keeps which channels a message goes to, its per-channel report
  and failure counts, and the messages themselves.

- **Password login for a board's web interface**, behind an `auth`
  feature. `auth::store` makes a PBKDF2-HMAC-SHA256 verifier,
  `pbkdf2-sha256$<iterations>$<salt>$<hash>` in hex with the count stored
  in it, so raising `ITERATIONS` leaves an existing password verifying;
  `auth::verify` checks one in constant time, and a malformed one is a
  plain no. `auth::Sessions<N>` is the session table a board keeps in a
  `static`: absolute expiry (`LIFETIME`, twelve hours, which
  `set_cookie`'s `Max-Age` repeats), and a full table evicts the oldest
  login rather than refusing the new one. `auth::RequireLogin` is a
  `picoserve` layer over every route that asks the board whether a login
  is required and what its whitelist allows, against the percent-decoded
  path the router matches (`auth::decoded_path`), and answers anything
  else with a `401`. Salts and tokens come through `getrandom`, so the
  module needs nothing of `rpi-hal` and is tested on the host. Moved from
  the water sensor, which keeps where the verifier is stored, its login
  routes and its whitelist.

### Changed

- **`embassy-sync` 0.7 → 0.8**, behind `storage`, `auth` and `ota`.
  **Breaking** for a board that names `storage::Shared`'s or `ota::Reboot`'s
  mutex types against its own `embassy-sync` 0.7. 0.8 is what `embassy-net`
  0.9 and `rpi-hal-embassy` are built on, so a board taking `storage` no
  longer carries two copies of it, and of `embedded-io` with them.

## [0.1.0] - 2026-10-02

The first release.

### Added

- **A boot logo**, behind a `splash` feature. `splash::Image::new` is a
  `const fn` over the encoded bytes, so a `static` of a stale or foreign
  file is a compile error, and `Image::pixels` yields `0x00RRGGBB` for the
  board to blit. The encoder is behind `splash-build`, a host-only
  build-dependency feature: `splash::build::convert(png, out, Crop)`
  composites alpha over black, optionally crops the black margin, and
  writes a `RLE5` header plus `[count, lo, hi]` RGB565 runs. Moved from
  the weather station and rpi-nes, which each carried both halves.

- **A minimal HTTPS client**, behind an `https` feature: one request per
  connection over `tls`, DNS through the last byte under one timeout.
  `https::Client` carries what differs by board — `user_agent`,
  `timeout`, `response_max`, `tcp_buffer` — from `Client::DEFAULT`;
  `https::Request::get(host, path)` is the common case. The body comes back
  whatever the status, chunked framing reassembled (a chunked body cut
  short is refused, not shortened), and `Response::preview` is the
  excerpt made safe for a console. Moved from the weather station and the
  water sensor; the water sensor's had no chunked decoding.

- **Over-the-air updates**, behind an `ota` feature. `ota::OtaUpload` is
  the route a bundle is `POST`ed to: read whole (413 over the board's
  `max_bundle`, 400 for a short read, with whether the client hung up or
  the read ran out of time), installed onto a `storage::Shared` card while
  the connection is open, and answered in one JSON shape every board
  shares — `ok`, `kernel`, `written`, `skipped`, `elapsed_ms`,
  `kernel_timing { write_ms, verify_ms, write_kib_s, verify_kib_s }`
  (with card commands under `OtaUpload::counting`), `rebooting_in_seconds`,
  or `error` — absent fields left out rather than `null`. The install is
  timed with `rpi_loader_ota::measure`, one console line per entry.
  `ota::Reboot` is the handshake to the board's reboot task: `request`
  from the handler, `wait` in the task, which covers the drain. `ota::Hooks`
  is what a board adds around the transfer and the install. Moved from the
  water sensor and the weather station, whose routes did the same thing
  and answered in two shapes.

- **`resident-fat` 0.3.** `storage::mount` is `resident-fat`'s
  `mount_first_fat`, plus its console lines, and `storage::Error` is
  `resident-fat`'s own error. A board's own `resident-fat`, and the HAL
  whose block device it mounts, have to be on 0.3 as well.

- **`config::save` replaces the file without a window where it is half
  written.** It writes the settings beside the file
  (`config::STAGING_SUFFIX`, `weather.toml.new`), syncs, reads them back
  and compares, then renames the checked copy over the file and syncs
  again — so a reset at any point leaves the old settings or the new,
  never a truncated file that is valid TOML with its tail loading as
  defaults. `SaveError::Rename` is the new step; everything before it
  leaves the settings file untouched.

- **`storage::Shared`**, the mounted card behind an async mutex, for once
  several tasks want it: a settings save from one web task, an update
  from another. A board declares it as a `static` — a `static` cannot be
  generic, so this is a type rather than one of the crate's — and
  `install`s the volume at bring-up, then reaches it with `with(|volume|
  …)`. `Shared::new` is `unsafe`: the volume's block device is not `Send`,
  and the three conditions that make sharing it sound (one core, no
  interrupt handler on the card, nothing reaching it but this) are the
  board's to promise, once, where its code shows it. `storage` now takes
  `embassy-sync`. Moved from the water sensor and the weather station,
  whose copies were the same wrapper with the same safety argument.

- **Writing Prometheus's text exposition format**, behind a `metrics`
  feature: the writer, not the series. `metrics::Exposition` writes a
  family's `# HELP`/`# TYPE` preamble (`Kind::Counter` or `Kind::Gauge`,
  help escaped), `sample(name, labels, value)` with every label value
  escaped on the way out, and `sample_fixed` for an integer in a sub-unit
  as a decimal in the base unit — the sign kept between -1 and 0, and no
  float formatter. Values are any integer or a `bool`. `build_info` and
  `uptime` are the two families every board publishes word for word, and
  with `web`, `into_body()` is the response, with `metrics::CONTENT_TYPE`.
  Moved from the water sensor and the weather station, whose copies were
  the same functions; only the water sensor's escaped labels, by hand.

- **Serving HTTP**, behind a `web` feature. `web::serve(id, stack,
  &router, &config)` is the `picoserve` socket loop, run by a pool of the
  board's own tasks over the board's own router; `web::ServeConfig` carries
  the port, the three buffer sizes and `picoserve`'s settings, since boards
  disagree about the numbers, with `ServeConfig::DEFAULT` and
  `web::TIMEOUTS`. `web::TextBody` and `web::StaticFile` are bodies with a
  content type of their own, and with `site`, `web::SiteFiles(&site)`
  serves the card's `/WWW` as the router's fallback. Moved from the water
  sensor and the weather station, which had written all of it
  identically. The `site` example now serves what it loads.

- **The `[ntp]` and `[wifi]` tables, written once.** `config::NtpSettings`
  and `config::WifiSettings` are fields a board's own schema names, so
  every board's file spells them the same way and reports the same
  located errors. `WifiSettings::check` gives a `config::WifiNetwork`;
  with `sntp`, `NtpSettings::check` gives an `sntp::NtpConfig` over the
  defaults. Both checked forms have a `leak()` for the `'static` a radio
  or `sntp::run` holds them for, and neither `Debug` shows the
  passphrase. Also `config::unspanned` for building a schema to save, and
  `value::duration_text`, the inverse of `value::duration`. Moved from
  the weather station and the examples, which each had their own.

- **TLS client connections**, behind a `tls` feature: `rustls` in
  `no_std` + `alloc` with real certificate-chain verification, and
  `tls::TlsStream` driving its unbuffered state machine over an
  `embassy-net` TCP socket, as `embedded-io-async` `Read` and `Write`.
  `tls::client_config_with(roots)` builds a TLS 1.3-only configuration
  over the board's own trust anchors; with `webpki-roots`,
  `tls::client_config()` uses Mozilla's set, compiled in. Validity is
  checked against `clock` through `clock::rustls_time_provider()`, so
  every handshake fails closed until something has set the time.

  The crypto provider is `rustls-rustcrypto`, pre-release and
  unaudited — the only one that builds for a bare-metal target without a
  C toolchain. `tls` needs a `getrandom` backend and deliberately does
  not imply `entropy`, which is one; without it the image fails to link on
  `__getrandom_custom`. About 1.2 MB of image, most of it the trust
  anchors and the primitives.

  Moved from the water sensor and weather station, whose copies were
  identical; `TlsStream` gains `protocol_version`, `cipher_suite` and
  `into_socket`. `examples/ntp_tls.rs` runs a TLS check once the clock is
  set — `example.com` by its own name, which must verify and carry a
  request, and `www.google.com`'s front end asked for a name under the
  reserved `.example` domain, which must be refused by the client's name
  check — and seeds the stack from `entropy::fill` rather than an `Rng`
  of its own.

- **Setting the clock from an NTP server**, behind an `sntp` feature:
  `sntp::run(stack, NtpConfig)` waits for a lease, resolves the server
  (or takes an IPv4 address as written), syncs, calls `clock::set`, and
  repeats on the retry or re-sync interval — forever, logging every sync
  and every failure. `NtpConfig::DEFAULT` is `pool.ntp.org`, 30 s and
  6 h. A plain `async fn`, so the board wraps it in its own task.

  The weather station's hand-rolled client rather than the water
  sensor's three `sntpc` crates: a reply must come from the address asked
  and echo the request's transmit timestamp, which stops an off-path
  forgery. Host-tested — the request, every refusal (mode, leap 3,
  kiss-of-death, stratum 16, a foreign nonce, no timestamp), the 2036 era
  rollover and the round-trip correction. Fixed on the way: a server time
  in 1968–1970 underflowed the NTP-to-Unix subtraction, a panic in a
  debug build; it is now refused.

  Every datagram it sets aside is logged with its source and why —
  including a kiss of death's four-letter code — and a timeout says
  whether anything arrived ("no reply" against "2 replies, none usable"),
  and a failure names the address a pool name resolved to. Each request
  goes out from a dynamic source port, so an off-path forger has the port
  to guess as well as the nonce.

  `examples/ntp_tls.rs` runs it, with an optional `[ntp]` table in
  `kickstart.toml`.

- **The wall clock**, behind a `clock` feature: `clock::set(unix_millis)`
  is the sink every time source feeds — SNTP, an RTC, anything — and
  `now_unix_millis`, `now_unix` and `now` read it back, all `None` until
  something has set it, so anything needing a date fails closed rather
  than believing it is 1970. What is stored is the Unix time at
  `embassy-time`'s zero, so a read is one atomic load plus the monotonic
  counter and a re-sync just moves the datum. `DateTime` and
  `days_from_civil` are Hinnant's civil-date algorithms, host-tested over
  every day FAT can store.

  With `storage`, `mount` now installs a clock on the volume, so a file
  written after the time is set carries that time rather than 1980 —
  which the weather station's own `storage` never did.

  `tz` adds `LocalTime` and `utc_offset` over a `tz-rs` zone, separately,
  so a board with no zone file pays for no parser.

  Taken from the weather station's `clock.rs` — milliseconds, `epoch_day`,
  local time — rather than the water sensor's seconds-only one.

- **The board's web assets**, behind a `site` feature: `site::load`
  walks `/WWW` on the card (four levels deep at most), reads every file
  onto the heap and logs each with its size and modification time, and
  `Site::get` looks one up by request path — case-insensitively, with
  `/` and any path ending in `/` meaning that directory's `index.html`.
  `load_with` takes a board's own `(extension, type)` table ahead of the
  built-in one.

  Moved from the water sensor and weather station, whose copies differed
  only in the volume type. Two changes on the way: `load` returns an owned
  `Site` instead of filling a `static mut`, so where it lives is the
  board's choice; and a missing `/WWW` is still an empty site, but any
  other read failure is returned rather than swallowed. The extension is
  now taken from the file name rather than the whole path, so a directory
  with a dot in it no longer lends its files one.

  `examples/site.rs` loads and lists the site; nothing serves it yet.

- **Writing a settings file.** `config::render` serializes a schema to
  TOML and checks it round-trips — parse the text back as the schema,
  serialize again, require the same text — so a schema whose `Serialize`
  and `Deserialize` disagree is refused before anything is written. It is
  pure and host-tested, including a passphrase carrying every TOML
  escaping hazard. `config::save` (with `storage`) renders, writes, syncs
  and reads back, and `SaveError` names the step that failed: `Render`
  means the card was not touched. The file is regenerated whole, so
  comments and unknown keys do not survive a save. `toml`'s `display`
  feature is now on.

  `examples/site.rs` uses it: a `hostname` written as `name.local` is
  saved back as `name`.

- **Mounting the card**, behind a `storage` feature: `storage::mount`
  finds the first FAT partition, whichever slot it is in (or a bare
  volume with no table), mounts it with `resident-fat` and logs where it
  was and what its allocation table costs in RAM. Generic over
  `resident-fat`'s `BlockDevice`, so the controller is the board's; the
  feature forwards `rpi-hal?/resident-fat` so the HAL's `SdBlockDevice`
  is there when the HAL is.

  With `config` as well, `config::load` reads a settings file off the
  volume. A missing file parses as empty — `Loaded::text` is `None` so
  the caller can say so — and a file that does not parse is a
  `LoadError::Invalid` that prints as `kickstart.toml:3:12: …`.

- **`value::ssid` and `value::passphrase`**, for a `[wifi]` table.

- **`kickstart.toml.example`**, the settings the examples read, one file
  and one schema for all of them. `examples/wifi.rs` takes its Wi-Fi
  credentials from it (replacing `WIFI.CFG`) and reads the radio's
  firmware off the same mount — onto the heap, rather than into a 1 MiB
  static buffer. `embedded-sdmmc` is no longer a dependency.

- **A board using `net` answers ping whatever else it enables.**
  `auto-icmp-echo-reply` was on the crate's `embassy-net` line, which only
  `mdns`, `sntp` or `tls` pulled in — so a board using `net` for its
  interface and none of those took a lease, was reachable, and answered no
  ping. `net` now takes that line itself. The line carries only the floor
  (`proto-ipv4`, `medium-ethernet`, the echo reply), and each module adds
  the sockets it uses: `mdns` UDP and multicast, `sntp` UDP and DNS, `tls`
  TCP.

- **Four network examples instead of one.** `mdns` (Ethernet, answering
  to the settings' `hostname`), `site` (the settings file and
  `/WWW`), `ntp_tls` (SNTP, then the TLS check) and `wifi` (Ethernet with
  the radio as the fallback). Only `mdns` answers to a name; the others
  are reached at their leased address. The bring-up they share — console,
  heap, USB, `net::discover`, attaching the adapter, the stack, the
  executor, the card and the settings schema — is in `examples/common/`,
  which Cargo does not take for an example of its own.

- **Reading a settings file**, behind a `config` feature. The file is TOML
  and the schema is the board's own `#[derive(Deserialize)]` struct, so
  there is no key table and no trait to implement. `config::parse` takes
  the bytes off the card and returns the settings plus every key the
  schema did not name — skipped rather than refused, so older firmware
  still boots a card written for newer. `config::value` holds the checks
  TOML cannot make (`label`, `host`, `word`, `url`, `address`,
  `duration`, `degrees`), and `.at(&spanned)` locates a failed one at the
  setting it was run on. Syntax errors, type errors, bad UTF-8 and failed
  checks all come back as one `Problem`, which prints as
  `BOARD.TOML:12:18: …`.

  Pure, and implies nothing — not `console`, not storage — which is what
  makes it the first module here with tests. They run on the host under
  `make test`, which needed the examples' bare-metal dev-dependencies
  moved under `cfg(target_os = "none")`; nothing they link builds for an
  OS target.

- **`net`, which gets the board onto the network whichever way it can.**
  A board states what it is willing to use and in what order —
  `connection = ["ethernet", "wifi"]` — and `net::discover` takes the
  first that is actually there. Nothing above it learns which it got.

  Ethernet covers both chips: a Pi 2B/3B's LAN9514 and a 3B+'s LAN7800.
  Each driver declines a device that is not its own, so offering every
  enumerated device to both is how the board identifies itself.

  **"Ethernet is not available" is two questions, and both are
  deadlines.** *No chip* — which on a 3B+ cannot be decided quickly,
  because its LAN7800 sits behind two cascaded hubs and attaches seconds
  after power-on, so "absent" and "not here yet" are indistinguishable
  until `chip_timeout_ms` expires. *No cable* — auto-negotiation takes a
  second or three even when one is in, hence `link_timeout_ms`. They are
  separate settings because they fail differently: a short chip timeout
  misses a 3B+ entirely, a short link timeout loses to a slow switch port.

  Answering the second question costs a spare chip reset. The PHY reports
  nothing until it has been powered and released, so `discover` starts the
  chip to ask — and `rpi-hal-embassy`'s adapter, which owns bring-up for
  the network stack, then resets it and starts it its own way. A fraction
  of a second against having no way to ask at all.

  **Wi-Fi is the second interface**, behind a `wifi` feature as Ethernet is
  behind `ethernet`. A board that lists both gets Ethernet when a cable is
  in and the radio when it is not, from one image — which is what makes a
  Pi 3B, a 3B+ and a Zero W run the same binary.

  The radio's bring-up is a closure the board supplies
  (`Hardware::wifi`) rather than something this module does, because every
  step of it is a board's own decision: where the firmware image, the nvram
  and the regulatory blob live, and how the credentials are spelled.
  Handing the EMMC controller from the SD driver to the SDIO one gives up
  the card slot for the rest of the boot, which is not a thing to do on a
  board's behalf. What `net` does own is *when* — the closure runs at most
  once, and only if the walk got that far, so a board with a cable in never
  pays the several hundred kilobytes of card reading a radio costs.

  This is also why `Interface` carries its own MAC. The Ethernet chips are
  programmed with the address the firmware mailbox reports; the radio has
  one of its own. A stack built with the wrong one associates and then
  answers no ARP.

  **It picks once, at startup.** A cable pulled an hour later does not
  move the board to Wi-Fi; that needs swapping which runner is attached to
  a live queue pair, which is why `rpi-hal-embassy` now lets a board own
  that pair, and is not built.

  Enabling `net` without `ethernet` or `wifi` is refused at compile time.
  It would build a priority walk with nothing to find, and report that
  only at run time, one entry at a time.

- **`mdns`**, an mDNS responder for one name, and the `mdns` example that
  puts it on a real link.

- **The global heap**, behind a `heap` feature: `heap::init` sizes the
  region with `rpi_hal::mem::heap_region` and hands it to an
  `embedded-alloc` TLSF allocator declared here as the
  `#[global_allocator]`. The bounds come from the firmware rather than
  being hardcoded, so one image is correct whatever `gpu_mem` the board
  is set to.

  `init` is safe, which it could not be without the guard it carries:
  `TlsfHeap::init` is `unsafe` because a second call hands the allocator
  a region it has already given parts of away, and that is silent
  corruption rather than anything reported. A second call returns
  `Error::AlreadyInitialized`.

  Like `entropy`, this is a program-wide decision — a binary has exactly
  one allocator — so it is off by default and a board wanting its own
  leaves it alone.

  It also implies `rpi-hal/rt`, the one place this crate asks for a boot
  sequence. Not a convenience: `rpi_hal::mem` is behind `rt` because the
  region's lower bound is `__bss_end`, a symbol only `rt`'s linker script
  defines.

- **Built on `rpi-hal` 0.9** (`mem::heap_region`, `resident-fat` 0.3)
  and **`rpi-loader-ota` 0.3** (`measure`), with `rpi-hal-embassy` 0.9 for
  the examples.

- **Hardware entropy and the `getrandom` backend**, behind an `entropy`
  feature: `entropy::fill` for callers who want bytes, and
  `register_custom_getrandom!` so the RustCrypto primitives under
  `rustls` reach the same generator. The `rpi_hal::rng` instance is a
  lazily-built static behind a `critical-section` mutex — constructing
  one arms a warmup discard of 262,144 samples, so a fresh instance per
  call would pay that for every byte of a handshake.

  Enabling it is a program-wide decision, like a `#[global_allocator]`:
  the registration is a symbol the whole binary resolves against. Hence
  off by default, so a board with its own backend simply leaves it alone.

- **Chip features** `bcm2835`, `bcm2837` and `bcm2711`, forwarding to
  `rpi-hal`'s. None is a default, and most boards never name one — an
  application's own `rpi-hal` line already selects a chip and cargo
  unifies it. They are spelled `rpi-hal?/…` so that naming a chip does
  not drag the HAL into a build that only wants `console`.

  Nothing in this repository builds with `--all-features` as a result:
  the chip features are not a set to turn all of, since more than one
  resolves by `rpi-hal`'s precedence rather than failing. The `make`
  recipes and `[package.metadata.docs.rs]` name an explicit set.

- **The console sink and `logln!`**, behind a `console` feature:
  `console::init` installs one sink for the whole image, and `logln!`
  reaches it from anywhere, stamping each line with the uptime. The sink
  is behind a `critical-section` mutex, so a log from an interrupt
  handler cannot interleave with one from a task and shred a line.

  Two seams that the copies this was taken from did not have. The sink is
  a `&'static mut (dyn Write + Send)` rather than a `rpi_hal::uart::Uart`:
  that keeps the module clear of the PAC — and so of chip selection — for
  something whose whole job is `write_str`, and it lets a board that has
  given the PL011 to a Bluetooth controller log to the mini UART, or a
  board with no cable attached log to a RAM ring. The clock is passed in
  as a `fn() -> u64` rather than chosen, because choosing would make the
  most basic module here impose the heaviest dependency in the crate; a
  board on Embassy passes `|| Instant::now().as_micros()`.

  Logging before `init` is discarded rather than a fault — modules that
  run before bring-up reaches the console need that to be true, a fault
  reporter most of all.

  `examples/console.rs` demonstrates all three.

- **The repository skeleton**: manifest, both bare-metal targets, the
  `make` check set, CI and the release workflow.

  `examples/hello.rs` is a whole image that boots on `rpi-hal`'s `rt`,
  brings up the UART and prints a rising heartbeat. Nothing in the
  library yet, so what it proves is everything around one — the pinned
  toolchain, `armv7a-none-eabi` and `aarch64-unknown-none-softfloat`,
  `rpi-hal`'s `rpi-link.x` on the linker search path, and both load
  addresses. A count that keeps rising is the difference between a board
  that booted and a board that booted and then faulted.

[0.6.0]: https://github.com/joeferner/rpi-hal/releases/tag/kickstart-v0.6.0
[0.5.0]: https://github.com/joeferner/rpi-hal/releases/tag/kickstart-v0.5.0
[0.4.0]: https://github.com/joeferner/rpi-hal/releases/tag/kickstart-v0.4.0
[0.3.0]: https://github.com/joeferner/rpi-hal/releases/tag/kickstart-v0.3.0
[0.2.0]: https://github.com/joeferner/rpi-kickstart/releases/tag/v0.2.0
[0.1.0]: https://github.com/joeferner/rpi-kickstart/releases/tag/v0.1.0
