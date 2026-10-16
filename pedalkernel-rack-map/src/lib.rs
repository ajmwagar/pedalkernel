//! Load a declarative Lua profile on a control thread, then pass the validated
//! Rust value to a Rack/VST3 adapter. No Lua VM is retained for audio processing.

use std::{cell::Cell, collections::HashSet};

use mlua::{HookTriggers, Lua, LuaOptions, LuaSerdeExt, StdLib, Value, VmState};
use pedalkernel_host_protocol::ParameterInfo;
use serde::Deserialize;

pub const MAX_AUDIO_JACKS: u8 = 8;
pub const MAX_CV_JACKS: u8 = 16;
const MAX_PROFILE_BYTES: usize = 64 * 1024;
const MAX_VM_BYTES: usize = 1024 * 1024;
const MAX_VM_INSTRUCTIONS: usize = 100_000;

#[derive(Clone, Debug, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Profile {
    pub version: u8,
    pub name: String,
    pub plugin: Plugin,
    #[serde(default)]
    pub audio_inputs: Vec<AudioRoute>,
    #[serde(default)]
    pub audio_outputs: Vec<AudioRoute>,
    #[serde(default)]
    pub cv_inputs: Vec<CvRoute>,
}

#[derive(Clone, Debug, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Plugin {
    /// Absolute VST3 bundle path; resolved on the control thread.
    pub bundle: String,
    /// VST3 class UID, as 32 hexadecimal characters.
    pub class_id: String,
}

#[derive(Clone, Debug, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AudioRoute {
    /// One-based physical Rack jack number.
    pub jack: u8,
    /// One-based channel on the VST3 main audio bus.
    pub channel: u8,
    pub label: String,
}

#[derive(Clone, Debug, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct CvRoute {
    /// One-based physical Rack CV jack number.
    pub jack: u8,
    /// VST3 parameter ID from host enumeration; resolved at plugin load.
    pub parameter_id: u32,
    pub label: String,
    /// Rack voltage range mapped linearly to normalized VST3 0..=1.
    pub volts_min: f32,
    pub volts_max: f32,
}

impl CvRoute {
    pub fn normalized(&self, volts: f32) -> f64 {
        if !volts.is_finite() {
            return 0.0;
        }
        (f64::from((volts - self.volts_min) / (self.volts_max - self.volts_min))).clamp(0.0, 1.0)
    }
}

pub fn load(source: &str) -> Result<Profile, String> {
    if source.len() > MAX_PROFILE_BYTES {
        return Err("Lua profile exceeds 64 KiB".into());
    }
    let lua = Lua::new_with(StdLib::NONE, LuaOptions::default())
        .map_err(|e| format!("create Lua VM: {e}"))?;
    lua.set_memory_limit(MAX_VM_BYTES)
        .map_err(|e| format!("limit Lua VM: {e}"))?;
    let instructions = Cell::new(0usize);
    lua.set_hook(
        HookTriggers::new().every_nth_instruction(1000),
        move |_, _| {
            instructions.set(instructions.get() + 1000);
            if instructions.get() > MAX_VM_INSTRUCTIONS {
                Err(mlua::Error::RuntimeError(
                    "profile instruction limit exceeded".into(),
                ))
            } else {
                Ok(VmState::Continue)
            }
        },
    );
    let value: Value = lua
        .load(source)
        .eval()
        .map_err(|e| format!("evaluate profile: {e}"))?;
    let profile: Profile = lua
        .from_value(value)
        .map_err(|e| format!("decode profile: {e}"))?;
    profile.validate()?;
    Ok(profile)
}

impl Profile {
    /// Call after VST3 discovery, before publishing a profile to the audio engine.
    pub fn validate_against_plugin(
        &self,
        parameters: &[ParameterInfo],
        input_channels: u8,
        output_channels: u8,
    ) -> Result<(), String> {
        self.validate()?;
        for route in &self.audio_inputs {
            if route.channel > input_channels {
                return Err(format!("missing VST3 input channel {}", route.channel));
            }
        }
        for route in &self.audio_outputs {
            if route.channel > output_channels {
                return Err(format!("missing VST3 output channel {}", route.channel));
            }
        }
        for route in &self.cv_inputs {
            let parameter = parameters
                .iter()
                .find(|p| p.id == route.parameter_id)
                .ok_or_else(|| format!("missing VST3 parameter {}", route.parameter_id))?;
            if !parameter.can_automate || parameter.read_only {
                return Err(format!(
                    "VST3 parameter {} is not writable automation",
                    route.parameter_id
                ));
            }
        }
        Ok(())
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.version != 1 {
            return Err("unsupported profile version".into());
        }
        label(&self.name)?;
        if !self.plugin.bundle.starts_with('/') || self.plugin.bundle.contains('\0') {
            return Err("plugin bundle must be an absolute path".into());
        }
        if self.plugin.class_id.len() != 32
            || !self.plugin.class_id.bytes().all(|b| b.is_ascii_hexdigit())
        {
            return Err("plugin class_id must be 32 hexadecimal characters".into());
        }
        validate_audio(&self.audio_inputs)?;
        validate_audio(&self.audio_outputs)?;
        let mut jacks = HashSet::new();
        let mut parameters = HashSet::new();
        for route in &self.cv_inputs {
            label(&route.label)?;
            if !(1..=MAX_CV_JACKS).contains(&route.jack) || !jacks.insert(route.jack) {
                return Err("CV jack out of range or mapped twice".into());
            }
            if !parameters.insert(route.parameter_id) {
                return Err("VST3 parameter mapped twice".into());
            }
            if !route.volts_min.is_finite()
                || !route.volts_max.is_finite()
                || route.volts_min >= route.volts_max
            {
                return Err("invalid CV voltage range".into());
            }
        }
        Ok(())
    }
}

fn label(value: &str) -> Result<(), String> {
    if value.trim().is_empty() || value.len() > 64 || value.contains('\0') {
        Err("label must contain 1..=64 bytes and no NUL".into())
    } else {
        Ok(())
    }
}

fn validate_audio(routes: &[AudioRoute]) -> Result<(), String> {
    let mut jacks = HashSet::new();
    let mut channels = HashSet::new();
    for route in routes {
        label(&route.label)?;
        if !(1..=MAX_AUDIO_JACKS).contains(&route.jack) || !jacks.insert(route.jack) {
            return Err("audio jack out of range or mapped twice".into());
        }
        if route.channel == 0 || route.channel > MAX_AUDIO_JACKS || !channels.insert(route.channel)
        {
            return Err("VST3 audio channel out of range or mapped twice".into());
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const PROFILE: &str = r#"return {
        version = 1,
        name = 'Stereo effect',
        plugin = { bundle = '/tmp/Example.vst3', class_id = 'ABCDEF019182FAEB566D624153675854' },
        audio_inputs = {{jack = 1, channel = 1, label = 'Left'}, {jack = 2, channel = 2, label = 'Right'}},
        audio_outputs = {{jack = 1, channel = 1, label = 'Left'}, {jack = 2, channel = 2, label = 'Right'}},
        cv_inputs = {{jack = 1, parameter_id = 42, label = 'Mix', volts_min = 0, volts_max = 10}},
    }"#;

    #[test]
    fn stereo_effect_profile_and_cv_clamping() {
        let profile = load(PROFILE).unwrap();
        assert_eq!(profile.audio_inputs.len(), 2);
        assert_eq!(profile.cv_inputs[0].normalized(5.0), 0.5);
        assert_eq!(profile.cv_inputs[0].normalized(100.0), 1.0);
        assert_eq!(profile.cv_inputs[0].normalized(f32::NAN), 0.0);
    }

    #[test]
    fn rejects_duplicate_cv_and_unknown_fields() {
        let duplicate = PROFILE.replace("cv_inputs = {{jack = 1, parameter_id = 42, label = 'Mix', volts_min = 0, volts_max = 10}}", "cv_inputs = {{jack = 1, parameter_id = 42, label = 'Mix', volts_min = 0, volts_max = 10}, {jack = 1, parameter_id = 43, label = 'Cutoff', volts_min = 0, volts_max = 10}}");
        assert!(load(&duplicate).unwrap_err().contains("mapped twice"));
        assert!(load(&PROFILE.replace("version = 1,", "version = 1, surprise = true,")).is_err());
    }

    #[test]
    fn no_io_or_unbounded_execution() {
        assert!(load("return io.open('/tmp/x')").is_err());
        assert!(load("while true do end")
            .unwrap_err()
            .contains("instruction limit"));
    }

    #[test]
    fn binds_only_existing_writable_parameters_and_channels() {
        let profile = load(PROFILE).unwrap();
        let mut parameter = ParameterInfo {
            id: 42,
            name: "Mix".into(),
            normalized: 0.5,
            default_normalized: 0.5,
            unit: String::new(),
            step_count: 0,
            can_automate: true,
            read_only: false,
            bypass: false,
        };
        assert!(profile
            .validate_against_plugin(&[parameter.clone()], 2, 2)
            .is_ok());
        assert!(profile
            .validate_against_plugin(&[parameter.clone()], 1, 2)
            .unwrap_err()
            .contains("input channel"));
        parameter.read_only = true;
        assert!(profile
            .validate_against_plugin(&[parameter], 2, 2)
            .unwrap_err()
            .contains("not writable"));
    }
}
