//! Inventory-only publisher; plugin scans run in disposable, timeout-bounded children.
use anyhow::{bail, ensure, Context, Result};
use pedalkernel_host_protocol::{ControlRequest, ControlResponse, HostCommand, HostResult};
use pedalkernel_studio_host::installed::{fingerprint, Entry, Fingerprint, Manifest};
use serde::Deserialize;
use std::{
    collections::BTreeMap,
    io::{BufRead, BufReader, Read, Write},
    net::{SocketAddr, TcpStream},
    path::PathBuf,
    process::{Command, Stdio},
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};
use unibus::{
    client::{Client, ClientConfig},
    Message,
};
use unibus_plugin::{
    Inventory, Plugin, DISCOVERY_CAPABILITY, INVENTORY_CONTRACT, MAX_PLUGINS, MAX_TTL_MS,
};

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Config {
    bus: ClientConfig,
    destination: String,
    host_label: String,
    host_binary: PathBuf,
    control_endpoint: SocketAddr,
    #[serde(default)]
    scan_paths: Vec<PathBuf>,
    interval_ms: u64,
    ttl_ms: u64,
    scan_interval_ms: u64,
    probe_timeout_ms: u64,
    #[serde(default)]
    resolution_manifest: Option<PathBuf>,
}
impl Config {
    fn validate(&self) -> Result<()> {
        ensure!(
            !self.host_label.trim().is_empty()
                && self.host_label.len() <= 256
                && !self.host_label.chars().any(char::is_control),
            "invalid host label"
        );
        ensure!(
            unibus_plugin::valid_id(&self.destination)
                && unibus_plugin::valid_id(&self.bus.producer_id),
            "invalid publisher/destination identity"
        );
        ensure!(
            self.control_endpoint.ip().is_loopback(),
            "discovery status endpoint must be loopback"
        );
        ensure!(self.host_binary.is_file(), "host_binary does not exist");
        ensure!(
            self.interval_ms >= 500 && self.interval_ms < self.ttl_ms && self.ttl_ms <= MAX_TTL_MS,
            "require 500 <= interval_ms < ttl_ms <= 30000"
        );
        ensure!(
            self.scan_interval_ms >= 10_000 && (100..=10_000).contains(&self.probe_timeout_ms),
            "invalid scan intervals"
        );
        ensure!(self.scan_paths.len() <= 32, "too many scan roots");
        if let Some(path) = &self.resolution_manifest {
            ensure!(path.is_absolute(), "resolution_manifest must be absolute");
            ensure!(
                self.scan_interval_ms <= 60_000,
                "resolution manifests require scans at least once per minute"
            );
        }
        ensure!(
            self.bus.schema_version == unibus::SCHEMA_VERSION_V2
                && self
                    .bus
                    .capabilities
                    .iter()
                    .any(|c| c == DISCOVERY_CAPABILITY),
            "require v2 and plugins.discovery capability"
        );
        Ok(())
    }
}

#[derive(Default)]
struct Scan {
    plugins: Vec<Plugin>,
    failures: u16,
    completed: Option<u64>,
}
struct CachedProbe {
    fingerprint: Fingerprint,
    plugins: Option<Vec<Plugin>>,
    attempted: Instant,
}
type Cache = BTreeMap<PathBuf, CachedProbe>;
struct ProbeChild(std::process::Child);
impl Drop for ProbeChild {
    fn drop(&mut self) {
        // Always reap the specific child owned by this probe, including early I/O errors.
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}
fn cached_probe(config: &Config, path: &std::path::Path, cache: &mut Cache) -> Result<Vec<Plugin>> {
    let fingerprint = fingerprint(path)?;
    if let Some(cached) = cache.get(path) {
        if cached.fingerprint == fingerprint {
            if let Some(plugins) = &cached.plugins {
                return Ok(plugins.clone());
            }
            ensure!(
                cached.attempted.elapsed() >= Duration::from_secs(300),
                "failed plugin probe in retry cooldown"
            );
        }
    }
    let result = probe(config, path);
    cache.insert(
        path.into(),
        CachedProbe {
            fingerprint,
            plugins: result.as_ref().ok().cloned(),
            attempted: Instant::now(),
        },
    );
    result
}
fn probe(config: &Config, path: &std::path::Path) -> Result<Vec<Plugin>> {
    let output = tempfile::NamedTempFile::new()?;
    let mut child = ProbeChild(
        Command::new(&config.host_binary)
            .arg("--inventory-probe")
            .arg(path)
            .arg(config.probe_timeout_ms.to_string())
            .arg(output.path())
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()?,
    );
    let deadline = Instant::now() + Duration::from_millis(config.probe_timeout_ms);
    let status = loop {
        if let Some(status) = child.0.try_wait()? {
            break status;
        }
        if Instant::now() >= deadline || output.as_file().metadata()?.len() > 512 * 1024 {
            child.0.kill()?;
            child.0.wait()?;
            bail!("plugin probe timed out or exceeded output budget");
        }
        thread::sleep(Duration::from_millis(20));
    };
    ensure!(status.success(), "plugin probe exited unsuccessfully");
    ensure!(
        output.as_file().metadata()?.len() <= 512 * 1024,
        "plugin probe output too large"
    );
    use std::io::{Seek, SeekFrom};
    let mut file = output.reopen()?;
    file.seek(SeekFrom::Start(0))?;
    let plugins: Vec<Plugin> = serde_json::from_reader(file.take(512 * 1024))?;
    ensure!(plugins.len() <= 64, "too many plugin classes");
    for plugin in &plugins {
        plugin.validate()?;
    }
    Ok(plugins)
}
fn scan(config: &Config, cache: &mut Cache) -> Result<Scan> {
    let mut roots = vst3_host::discovery::scan_standard_paths();
    roots.extend(config.scan_paths.iter().cloned());
    let mut paths = vst3_host::discovery::scan_directories(&roots)?;
    paths.sort();
    paths.dedup();
    ensure!(paths.len() <= MAX_PLUGINS, "too many plugin bundles");
    cache.retain(|path, _| paths.binary_search(path).is_ok());
    let mut grouped = BTreeMap::<String, Plugin>::new();
    let mut failures: u16 = 0;
    let manifest_paths = paths.clone();
    for path in paths {
        match cached_probe(config, &path, cache) {
            Ok(plugins) => {
                for plugin in plugins {
                    if let Some(previous) = grouped.get_mut(&plugin.class_id) {
                        previous.matching_installations = previous
                            .matching_installations
                            .checked_add(1)
                            .context("installation count overflow")?;
                    } else {
                        grouped.insert(plugin.class_id.clone(), plugin);
                    }
                    ensure!(grouped.len() <= MAX_PLUGINS, "too many plugin classes");
                }
            }
            Err(error) => {
                failures += 1;
                eprintln!("plugin scan failed for {}: {error:#}", path.display());
            }
        }
    }
    let completed = unibus::envelope::now_ms();
    if let Some(path) = &config.resolution_manifest {
        Manifest {
            schema_version: 1,
            scanned_at_unix_ms: completed,
            roots,
            entries: manifest_paths
                .into_iter()
                .map(|bundle| {
                    let entry = cache.get(&bundle);
                    Entry {
                        bundle,
                        fingerprint: entry.map(|entry| entry.fingerprint.clone()),
                        plugins: entry
                            .and_then(|entry| entry.plugins.clone())
                            .unwrap_or_default(),
                    }
                })
                .collect(),
        }
        .write(path)?;
    }
    Ok(Scan {
        plugins: grouped.into_values().collect(),
        failures,
        completed: Some(completed),
    })
}
fn host_status(endpoint: SocketAddr) -> Result<Option<String>> {
    let mut stream = TcpStream::connect_timeout(&endpoint, Duration::from_millis(200))?;
    stream.set_read_timeout(Some(Duration::from_millis(200)))?;
    stream.set_write_timeout(Some(Duration::from_millis(200)))?;
    serde_json::to_writer(
        &mut stream,
        &ControlRequest {
            request_id: "plugin-discovery-status".into(),
            command: HostCommand::Status,
        },
    )?;
    stream.write_all(b"\n")?;
    let mut reader = BufReader::new(stream).take(16 * 1024);
    let mut line = String::new();
    reader.read_line(&mut line)?;
    let response: ControlResponse = serde_json::from_str(&line)?;
    ensure!(
        response.request_id == "plugin-discovery-status",
        "status response identity mismatch"
    );
    match response.result {
        HostResult::Status { instance, .. } => Ok(instance),
        _ => bail!("unexpected host status response"),
    }
}
fn snapshot(config: &Config, scan: &Scan, pending: bool) -> Result<Inventory> {
    let status = host_status(config.control_endpoint);
    let now = unibus::envelope::now_ms();
    let inventory = Inventory {
        schema_version: 1,
        producer_id: config.bus.producer_id.clone(),
        host_label: config.host_label.clone(),
        os: std::env::consts::OS.into(),
        architecture: std::env::consts::ARCH.into(),
        observed_at_unix_ms: now,
        valid_until_unix_ms: now.checked_add(config.ttl_ms).context("lease overflow")?,
        scanned_at_unix_ms: scan.completed,
        scan_pending: pending,
        scan_failures: scan.failures,
        host_reachable: status.is_ok(),
        active_instance: status.ok().flatten(),
        plugins: scan.plugins.clone(),
    };
    inventory.validate()?;
    Ok(inventory)
}
fn main() -> Result<()> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    ensure!(
        args.len() == 1 || (args.len() == 2 && args[0] == "--once"),
        "usage: pedalkernel-plugin-discovery [--once] <config.json>"
    );
    let bytes = std::fs::read(args.last().unwrap())?;
    ensure!(bytes.len() <= 64 * 1024, "discovery config too large");
    let mut config: Config = serde_json::from_slice(&bytes)?;
    config.validate()?;
    if args.len() == 2 {
        let scan = scan(&config, &mut Cache::default())?;
        println!(
            "{}",
            serde_json::to_string(&snapshot(&config, &scan, false)?)?
        );
        return Ok(());
    }
    config.bus.read_timeout_ms = 25;
    let client = Client::connect(config.bus.clone())?;
    let mut last_scan = Scan::default();
    let mut cache = Cache::default();
    let mut worker = None;
    let mut next_scan = Instant::now();
    let mut next_publish = Instant::now();
    loop {
        if worker.is_none() && Instant::now() >= next_scan {
            let (tx, rx) = mpsc::sync_channel(1);
            let config = config.clone();
            let mut scan_cache = std::mem::take(&mut cache);
            thread::Builder::new()
                .name("plugin-inventory-scan".into())
                .spawn(move || {
                    let result = scan(&config, &mut scan_cache).map(|scan| (scan, scan_cache));
                    let _ = tx.send(result);
                })?;
            worker = Some(rx);
        }
        if let Some(rx) = &worker {
            match rx.try_recv() {
                Ok(result) => {
                    let result = result?;
                    last_scan = result.0;
                    cache = result.1;
                    worker = None;
                    next_scan = Instant::now() + Duration::from_millis(config.scan_interval_ms);
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    bail!("plugin scanner terminated without a result")
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
        if Instant::now() >= next_publish {
            let inventory = snapshot(&config, &last_scan, worker.is_some())?;
            let mut envelope = client.envelope(
                Some(&config.destination),
                Message::new(INVENTORY_CONTRACT, serde_json::to_value(inventory)?),
            )?;
            envelope.ttl_ms = Some(config.ttl_ms);
            client.send(&envelope, &[])?;
            next_publish = Instant::now() + Duration::from_millis(config.interval_ms);
        }
        if let Some((envelope, _)) = client.try_read()? {
            if envelope.message.kind == unibus::kinds::V1_REPLY
                && envelope
                    .message
                    .body
                    .get("success")
                    .and_then(serde_json::Value::as_bool)
                    == Some(false)
            {
                bail!(
                    "Unibus rejected plugin inventory: {:?}",
                    envelope.message.body
                );
            }
        }
        thread::sleep(Duration::from_millis(25));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn config(endpoint: SocketAddr) -> Config {
        serde_json::from_value(serde_json::json!({
            "bus":{"installation_id":"test","producer_id":"studio","hub_endpoint":"127.0.0.1:1",
                "token_env":"PLUGIN_TEST_TOKEN","zones":["default"],"capabilities":["plugins.discovery"],"schema_version":2},
            "destination":"console","host_label":"Studio","host_binary":std::env::current_exe().unwrap(),
            "control_endpoint":endpoint,"interval_ms":1000,"ttl_ms":5000,"scan_interval_ms":60000,"probe_timeout_ms":1000
        })).unwrap()
    }
    #[test]
    fn configuration_rejects_unsafe_endpoints_and_unbounded_leases() {
        let mut config = config("127.0.0.1:1".parse().unwrap());
        config.validate().unwrap();
        config.control_endpoint = "192.0.2.1:1".parse().unwrap();
        assert!(config.validate().is_err());
        config.control_endpoint = "127.0.0.1:1".parse().unwrap();
        config.ttl_ms = MAX_TTL_MS + 1;
        assert!(config.validate().is_err());
        config.ttl_ms = 5000;
        config.bus.capabilities.clear();
        assert!(config.validate().is_err());
    }
    #[test]
    fn snapshots_distinguish_live_host_from_scanning_and_offline_status() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap();
        let thread = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut line = String::new();
            BufReader::new(stream.try_clone().unwrap())
                .read_line(&mut line)
                .unwrap();
            let request: ControlRequest = serde_json::from_str(&line).unwrap();
            assert_eq!(request.command, HostCommand::Status);
            serde_json::to_writer(
                &mut stream,
                &ControlResponse {
                    request_id: request.request_id,
                    result: HostResult::Status {
                        configured: true,
                        instance: Some("dexed".into()),
                        output_gain: 0.5,
                        output_muted: false,
                    },
                },
            )
            .unwrap();
            stream.write_all(b"\n").unwrap();
        });
        let config = config(address);
        let result = snapshot(&config, &Scan::default(), true).unwrap();
        assert!(result.host_reachable && result.scan_pending);
        assert_eq!(result.active_instance.as_deref(), Some("dexed"));
        assert!(result.scanned_at_unix_ms.is_none());
        thread.join().unwrap();
        let offline = snapshot(&config, &Scan::default(), true).unwrap();
        assert!(!offline.host_reachable);
        assert!(offline.active_instance.is_none());
    }
    #[test]
    fn resolution_manifest_requires_absolute_path_and_fresh_scan_cadence() {
        let mut config = config("127.0.0.1:1".parse().unwrap());
        config.resolution_manifest = Some("relative.json".into());
        assert!(config.validate().is_err());
        config.resolution_manifest = Some(std::env::temp_dir().join("installed-plugins.json"));
        config.validate().unwrap();
        config.scan_interval_ms = 60_001;
        assert!(config.validate().is_err());
    }
    #[test]
    fn failed_probe_is_reported_without_hanging_the_publisher() {
        // The Rust test harness rejects this host-only flag and exits; no installed plugin is loaded.
        let config = config("127.0.0.1:1".parse().unwrap());
        assert!(probe(&config, std::path::Path::new("missing.vst3")).is_err());
    }
}
