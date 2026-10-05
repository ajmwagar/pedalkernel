//! Private host-owned resolution data. Never publish bundle paths over discovery.
use anyhow::{ensure, Context, Result};
use serde::{Deserialize, Serialize};
use std::{
    io::Read,
    path::{Path, PathBuf},
};
use unibus_plugin::{Plugin, MAX_PLUGINS};

#[derive(Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fingerprint {
    pub binary_path: PathBuf,
    pub binary_modified: std::time::SystemTime,
    pub binary_bytes: u64,
    pub metadata: Option<(std::time::SystemTime, u64)>,
}
pub fn fingerprint(path: &Path) -> Result<Fingerprint> {
    let binary_path = vst3_host::discovery::get_vst3_binary_path(path)?;
    let binary = std::fs::metadata(&binary_path)?;
    let metadata = match std::fs::metadata(path.join("Contents/Resources/moduleinfo.json")) {
        Ok(value) => Some((value.modified()?, value.len())),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => None,
        Err(error) => return Err(error.into()),
    };
    Ok(Fingerprint {
        binary_path,
        binary_modified: binary.modified()?,
        binary_bytes: binary.len(),
        metadata,
    })
}
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Entry {
    pub bundle: PathBuf,
    pub fingerprint: Option<Fingerprint>,
    pub plugins: Vec<Plugin>,
}
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Manifest {
    pub schema_version: u32,
    pub scanned_at_unix_ms: u64,
    pub roots: Vec<PathBuf>,
    pub entries: Vec<Entry>,
}
impl Manifest {
    const MAX_BYTES: u64 = 8 * 1024 * 1024;
    pub fn write(&self, path: &Path) -> Result<()> {
        let parent = path.parent().context("manifest path has no parent")?;
        let mut output = tempfile::NamedTempFile::new_in(parent)?;
        serde_json::to_writer(output.as_file_mut(), self)?;
        ensure!(
            output.as_file().metadata()?.len() <= Self::MAX_BYTES,
            "manifest too large"
        );
        output.as_file().sync_all()?;
        output.persist(path).map_err(|error| error.error)?;
        Ok(())
    }
    pub fn read(path: &Path) -> Result<Self> {
        let file = std::fs::File::open(path)?;
        let metadata = file.metadata()?;
        ensure!(metadata.len() <= Self::MAX_BYTES, "manifest too large");
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            ensure!(
                metadata.permissions().mode() & 0o077 == 0,
                "manifest must be private (0600)"
            );
        }
        Ok(serde_json::from_reader(file.take(Self::MAX_BYTES))?)
    }
    pub fn resolve(&self, class_id: &str, now: u64) -> Result<(PathBuf, Plugin)> {
        ensure!(
            self.schema_version == 1 && self.roots.len() <= 64 && self.entries.len() <= MAX_PLUGINS,
            "invalid manifest bounds"
        );
        ensure!(
            unibus::envelope::lease_is_fresh(
                self.scanned_at_unix_ms,
                self.scanned_at_unix_ms
                    .checked_add(120_000)
                    .context("manifest timestamp overflow")?,
                now
            ),
            "installed scan is stale; wait for discovery"
        );
        let mut current = vst3_host::discovery::scan_directories(&self.roots)?;
        current.sort();
        current.dedup();
        let mut expected = self
            .entries
            .iter()
            .map(|entry| entry.bundle.clone())
            .collect::<Vec<_>>();
        expected.sort();
        ensure!(
            expected.windows(2).all(|pair| pair[0] != pair[1]) && current == expected,
            "installed bundles changed; wait for rescan"
        );
        let mut matches = Vec::new();
        for entry in &self.entries {
            let current = fingerprint(&entry.bundle).ok();
            ensure!(
                current == entry.fingerprint,
                "installed file changed; wait for rescan"
            );
            if current.is_some() {
                ensure!(
                    !entry.plugins.is_empty(),
                    "installed scan is incomplete; unresolved bundle"
                );
            }
            ensure!(entry.plugins.len() <= 64, "too many classes in bundle");
            for plugin in &entry.plugins {
                plugin.validate()?;
                if plugin.class_id == class_id {
                    matches.push((entry.bundle.clone(), plugin.clone()));
                }
            }
        }
        ensure!(
            matches.len() == 1,
            "class is missing or ambiguously installed"
        );
        let result = matches.pop().unwrap();
        ensure!(result.1.selectable(), "class is ambiguously installed");
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn bundle(root: &Path, name: &str) -> PathBuf {
        let bundle = root.join(format!("{name}.vst3"));
        #[cfg(target_os = "macos")]
        let binary = bundle.join("Contents/MacOS/Fake");
        #[cfg(target_os = "linux")]
        let binary = bundle.join("Contents/x86_64-linux/Fake.so");
        #[cfg(target_os = "windows")]
        let binary = bundle.join("Contents/x86_64-win/Fake.vst3");
        std::fs::create_dir_all(binary.parent().unwrap()).unwrap();
        std::fs::write(&binary, b"fake native binary").unwrap();
        bundle
    }
    fn plugin() -> Plugin {
        Plugin {
            class_id: "ABCDEF019182FAEB566D624153675854".into(),
            name: "Test synth".into(),
            vendor: "Test".into(),
            version: "1".into(),
            role: unibus_plugin::PluginRole::Instrument,
            audio_inputs: 0,
            audio_outputs: 2,
            midi_input: true,
            midi_output: false,
            editor: false,
            matching_installations: 1,
        }
    }
    #[test]
    fn resolution_rechecks_files_and_rejects_ambiguous_or_unresolved_installs() {
        let dir = tempfile::tempdir().unwrap();
        let first = bundle(dir.path(), "First");
        let mut manifest = Manifest {
            schema_version: 1,
            scanned_at_unix_ms: 100,
            roots: vec![dir.path().into()],
            entries: vec![Entry {
                fingerprint: Some(fingerprint(&first).unwrap()),
                bundle: first.clone(),
                plugins: vec![plugin()],
            }],
        };
        assert_eq!(manifest.resolve(&plugin().class_id, 100).unwrap().0, first);
        let second = bundle(dir.path(), "Second");
        assert!(manifest.resolve(&plugin().class_id, 100).is_err());
        manifest.entries.push(Entry {
            fingerprint: Some(fingerprint(&second).unwrap()),
            bundle: second.clone(),
            plugins: vec![plugin()],
        });
        assert!(manifest
            .resolve(&plugin().class_id, 100)
            .unwrap_err()
            .to_string()
            .contains("ambiguous"));
        manifest.entries[1].plugins.clear();
        assert!(manifest
            .resolve(&plugin().class_id, 100)
            .unwrap_err()
            .to_string()
            .contains("incomplete"));
        manifest.entries[1].plugins = vec![plugin()];
        std::fs::write(fingerprint(&first).unwrap().binary_path, b"changed binary").unwrap();
        assert!(manifest
            .resolve(&plugin().class_id, 100)
            .unwrap_err()
            .to_string()
            .contains("changed"));
    }
    #[test]
    fn private_manifest_roundtrip_and_staleness() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("installed.json");
        let manifest = Manifest {
            schema_version: 1,
            scanned_at_unix_ms: 100,
            roots: vec![dir.path().into()],
            entries: vec![],
        };
        manifest.write(&path).unwrap();
        let loaded = Manifest::read(&path).unwrap();
        assert!(loaded
            .resolve("ABCDEF019182FAEB566D624153675854", 120100)
            .unwrap_err()
            .to_string()
            .contains("stale"));
        assert!(loaded
            .resolve("ABCDEF019182FAEB566D624153675854", 100)
            .unwrap_err()
            .to_string()
            .contains("missing"));
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o644)).unwrap();
            assert!(Manifest::read(&path).is_err());
        }
    }
}
