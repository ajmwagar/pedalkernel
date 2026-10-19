//! Integration gate for the private 1073 preamp assembly.
//!
//! The BA283 block and full BA284→BA283 assembly have independent SPICE goldens.

use pedalkernel::compiler::{compile_pedal, compile_pedal_with_options, CompileOptions};
use pedalkernel::dsl::Pin;
use pedalkernel::dsl_expand::parse_and_expand_pedal_file;
use pedalkernel::PedalProcessor;
use pedalkernel_validate::metrics;
use pedalkernel_validate::spice::{SpiceConfig, SpiceRunner};
use std::path::{Path, PathBuf};
use std::process::Command;

const PRO_PATH: &str = "../../pedalkernel-pro/pedals/500/1073/mic_pre.pedal";
const BA284_PATH: &str = "../../pedalkernel-pro/pedals/500/1073/sub/ba284_mic.pedal";
const OUTPUT_IRON_SPICE: &str = ".subckt OUTPUT_IRON pri sec
RPO pri po 120
LPO po pc 20m
LMO pc 0 1.98
RCO pc 0 500k
CPO pc sc 180p
ETO sc 0 pc 0 0.5
FTO pc 0 ETO -0.5
LSO sc so 5m
RSO so sec 30
.ends OUTPUT_IRON";

fn assembled_spice_deck() -> Option<String> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let mic = std::fs::read_to_string(root.join("spice-circuits/active/neve1073_ba284_mic.spice"))
        .ok()?;
    let amp =
        std::fs::read_to_string(root.join("spice-circuits/active/neve1073_ba283.spice")).ok()?;
    // E/F pairs implement lossless electrical coupling (Vp = n*Vs,
    // n*Ip + Is = 0); the surrounding branches mirror the linear T model
    // stamped by the compiler from transformers.model. This keeps winding
    // loading in the independent ngspice reference.
    Some(format!(
        "* Neve 1073 BA284 -> BA283 with modeled input/output iron\n\
         .subckt BA284 v_in v_out\n{mic}\n.ends BA284\n\
         .subckt BA283 v_in v_out\n{amp}\n.ends BA283\n\
         .subckt INPUT_IRON pri sec\n\
         RPI pri pi 30\nLPI pi pc 0.3m\nLMI pc 0 0.2\nRCI pc 0 200k\n\
         CPI pc sc 220p\nETI sc 0 pc 0 2\nFTI pc 0 ETI -2\n\
         LSI sc si 1.2m\nRSI si sec 2k\n.ends INPUT_IRON\n\
         {OUTPUT_IRON_SPICE}\n\
         XTI v_in mic_in INPUT_IRON\n\
         XMIC mic_in link BA284\n\
         XAMP link amp_out BA283\n\
         XTO amp_out v_out OUTPUT_IRON\n"
    ))
}

fn spice_ac_output(body: &str) -> f64 {
    let fixture = tempfile::tempdir().expect("SPICE deck tempdir");
    let deck = fixture.path().join("reference.spice");
    let source = format!(
        "{body}\nVIN v_in 0 DC 0 AC 0.001\n.ac lin 1 1000 1000\n.control\nrun\nprint vm(v_out)\nquit\n.endc\n.end\n"
    );
    std::fs::write(&deck, source).expect("write SPICE deck");
    let output = Command::new("ngspice")
        .arg("-b")
        .arg(&deck)
        .output()
        .expect("run ngspice");
    assert!(
        output.status.success(),
        "ngspice failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    String::from_utf8_lossy(&output.stdout)
        .lines()
        .find_map(|line| line.trim().strip_prefix("vm(v_out) = "))
        .expect("ngspice output voltage")
        .trim()
        .parse()
        .expect("ngspice output voltage number")
}

#[test]
fn ba283_with_output_iron_matches_spice_level() {
    let full = Path::new(env!("CARGO_MANIFEST_DIR")).join(PRO_PATH);
    if !full.exists() {
        return;
    }
    let source = std::fs::read_to_string(&full).unwrap();
    let source = source
        .replace("T_in: transformer(1:2, NEVE-1073-INPUT)", "")
        .replace("micamp: use(\"sub/ba284_mic.pedal\")", "")
        .replace("in  -> T_in.a", "in  -> amp.in")
        .replace("gnd -> T_in.b", "")
        .replace("T_in.c -> micamp.in", "")
        .replace("T_in.d -> gnd", "")
        .replace("micamp.out -> amp.in", "");
    let raw = pedalkernel::dsl::parse_pedal_file(&source).unwrap();
    let pedal = pedalkernel::dsl_expand::expand_uses(&raw, full.parent().unwrap()).unwrap();
    let mut proc = compile_pedal(&pedal, 48_000.0).expect("compile BA283 with output iron");
    proc.set_control("Gain", 0.5);
    let output: Vec<_> = (0..52_800)
        .map(|i| {
            let x = 0.001 * (std::f64::consts::TAU * 1_000.0 * i as f64 / 48_000.0).sin();
            proc.process(x)
        })
        .collect();
    let wdf = metrics::single_bin_amplitude(&output[48_000..], 1_000.0, 48_000.0);
    let amp = std::fs::read_to_string(
        Path::new(env!("CARGO_MANIFEST_DIR")).join("spice-circuits/active/neve1073_ba283.spice"),
    )
    .expect("BA283 SPICE deck");
    let spice = spice_ac_output(&format!(
        "* BA283 with output iron\n.subckt BA283 v_in v_out\n{amp}\n.ends BA283\n{OUTPUT_IRON_SPICE}\nXAMP v_in amp_out BA283\nXTO amp_out v_out OUTPUT_IRON"
    ));
    eprintln!("BA283 + output iron, settled 1 kHz: WDF={wdf:.9} V SPICE={spice:.9} V");
    assert!(
        (0.8..=1.25).contains(&(wdf / spice)),
        "BA283+iron ratio {} outside ±2 dB",
        wdf / spice
    );
}

#[test]
fn assembled_1073_matches_spice_level() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(PRO_PATH);
    if !path.exists() {
        eprintln!("SKIP: private 1073 preamp fixture absent");
        return;
    }
    let pedal = parse_and_expand_pedal_file(&path).expect("expand 1073 preamp");
    let mut processor = compile_pedal(&pedal, 48_000.0).expect("compile 1073 preamp");
    processor.set_control("Gain", 0.5);
    let mut first_stage = Vec::with_capacity(52_800);
    let render_started = std::time::Instant::now();
    let wdf_output: Vec<_> = (0..52_800)
        .map(|i| {
            let x = 0.001 * (std::f64::consts::TAU * 1_000.0 * i as f64 / 48_000.0).sin();
            let output = processor.process(x);
            first_stage.push(processor.node_signals.first().map_or(0.0, |(_, value)| *value));
            output
        })
        .collect();
    let render_time = render_started.elapsed();
    eprintln!("1073 assembly rendered 1.1 s in {:.3} s ({:.2}× realtime)", render_time.as_secs_f64(), 1.1 / render_time.as_secs_f64());
    let startup_peak = first_stage[..8_192].iter().fold(0.0_f64, |peak, &x| peak.max(x.abs()));
    assert!(startup_peak < 0.2, "BA284 startup pulse {startup_peak:.6} V reached BA283");
    let wdf_amp = metrics::single_bin_amplitude(&wdf_output[48_000..], 1_000.0, 48_000.0);
    let spice_amp = spice_ac_output(&assembled_spice_deck().expect("stage SPICE decks"));
    eprintln!("1073 assembled WDF={wdf_amp:.9} V SPICE={spice_amp:.9} V");
    assert!(
        (0.8..=1.25).contains(&(wdf_amp / spice_amp)),
        "assembled 1073 level ratio {} outside ±2 dB",
        wdf_amp / spice_amp
    );
    processor.reset();
    let after_reset: Vec<_> = (0..4_800)
        .map(|i| {
            let x = 0.001 * (std::f64::consts::TAU * 1_000.0 * i as f64 / 48_000.0).sin();
            processor.process(x)
        })
        .collect();
    let reset_amp = metrics::single_bin_amplitude(&after_reset[2_400..], 1_000.0, 48_000.0);
    assert!(
        (0.8..=1.25).contains(&(reset_amp / wdf_amp)),
        "reset changed assembled level: before={wdf_amp:.9} V after={reset_amp:.9} V"
    );
}

fn assembly_sine_amplitude(processor: &mut dyn PedalProcessor) -> f64 {
    let output: Vec<_> = (0..4_800)
        .map(|i| {
            let x = 0.001 * (std::f64::consts::TAU * 1_000.0 * i as f64 / 48_000.0).sin();
            processor.process(x)
        })
        .collect();
    assert!(
        output.iter().all(|x| x.is_finite()),
        "non-finite preamp output"
    );
    metrics::single_bin_amplitude(&output[2_400..], 1_000.0, 48_000.0)
}

#[test]
fn preamp_assembly_compiles_and_passes_finite_audio() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(PRO_PATH);
    if !path.exists() {
        eprintln!("SKIP: private 1073 preamp fixture absent");
        return;
    }
    let pedal = parse_and_expand_pedal_file(&path).expect("expand 1073 preamp");
    assert!(pedal.uses.is_empty(), "all subcircuits must be resolved");
    assert!(
        pedal.nets.iter().all(|net| {
            !matches!(net.from, Pin::SubcircuitPort { .. })
                && net
                    .to
                    .iter()
                    .all(|pin| !matches!(pin, Pin::SubcircuitPort { .. }))
        }),
        "file-use expansion left unresolved ports"
    );
    for id in [
        "micamp.T1",
        "micamp.T2",
        "micamp.T3",
        "amp.Q3",
        "amp.Q1",
        "amp.Q2",
    ] {
        assert!(
            pedal.components.iter().any(|component| component.id == id),
            "missing gain device {id}"
        );
    }
    let mut processor = compile_pedal(&pedal, 48_000.0).expect("compile 1073 preamp");
    let amplitude = assembly_sine_amplitude(&mut processor);
    eprintln!("1073 preamp assembly 1 kHz amplitude: {amplitude:.9} V");
    assert!(amplitude > 1e-8, "preamp assembly produced no AC signal");
}

#[test]
fn ba284_first_stage_changes_preamp_transfer() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let full = root.join(PRO_PATH);
    if !full.exists() {
        eprintln!("SKIP: private 1073 preamp fixture absent");
        return;
    }
    let with_mic = parse_and_expand_pedal_file(&full).expect("expand BA284 preamp");
    let mut with_proc = compile_pedal(&with_mic, 48_000.0).expect("compile BA284 preamp");
    let source = std::fs::read_to_string(&full).expect("read BA284 preamp");
    let without_source = source
        .replace("micamp: use(\"sub/ba284_mic.pedal\")", "")
        .replace("T_in.c -> micamp.in", "T_in.c -> amp.in")
        .replace("micamp.out -> amp.in", "");
    let old =
        pedalkernel::dsl::parse_pedal_file(&without_source).expect("parse BA283-only variant");
    let without = pedalkernel::dsl_expand::expand_uses(&old, full.parent().unwrap())
        .expect("expand BA283-only variant");
    let mut without_proc = compile_pedal(&without, 48_000.0).expect("compile BA283-only variant");
    let with_amp = assembly_sine_amplitude(&mut with_proc);
    let without_amp = assembly_sine_amplitude(&mut without_proc);
    eprintln!("full BA284+BA283: {with_amp:.9} V; BA283-only: {without_amp:.9} V");
    assert!(
        (with_amp - without_amp).abs() > 1e-5,
        "BA284 insertion had no measurable effect"
    );
}

#[test]
fn transformer_turns_ratios_affect_preamp_level() {
    let full = Path::new(env!("CARGO_MANIFEST_DIR")).join(PRO_PATH);
    if !full.exists() {
        eprintln!("SKIP: private 1073 preamp fixture absent");
        return;
    }
    let source = std::fs::read_to_string(&full).expect("read preamp");
    let alternate = source.replace(
        "transformer(1:2, NEVE-1073-INPUT)",
        "transformer(1:8, NEVE-1073-INPUT)",
    );
    assert_ne!(source, alternate, "input transformer fixture changed");
    let base = full.parent().unwrap();
    let parse = |text: &str| {
        let raw = pedalkernel::dsl::parse_pedal_file(text).expect("parse preamp");
        pedalkernel::dsl_expand::expand_uses(&raw, base).expect("expand preamp")
    };
    let mut normal = compile_pedal(&parse(&source), 48_000.0).expect("compile 1:2 preamp");
    let mut high = compile_pedal(&parse(&alternate), 48_000.0).expect("compile 1:8 preamp");
    let stage_kinds = |processor: &pedalkernel_rt::processor::CompiledPedal| {
        processor
            .stages
            .iter()
            .map(|stage| match stage {
                pedalkernel_rt::processor::Stage::Wdf(_) => "wdf",
                pedalkernel_rt::processor::Stage::MultiNl(_) => "mna",
                pedalkernel_rt::processor::Stage::Blockwise(_) => "blockwise",
                _ => "other",
            })
            .collect::<Vec<_>>()
    };
    assert_eq!(stage_kinds(&normal), ["wdf", "mna", "mna", "wdf"]);
    assert_eq!(stage_kinds(&high), ["wdf", "mna", "mna", "wdf"]);
    let transformer_amplitude = |processor: &mut pedalkernel_rt::processor::CompiledPedal| {
        let pedalkernel_rt::processor::Stage::Wdf(wdf) = &mut processor.stages[0] else {
            unreachable!("input transformer must be first")
        };
        let output: Vec<_> = (0..4_800)
            .map(|i| {
                let x = 0.001 * (std::f64::consts::TAU * 1_000.0 * i as f64 / 48_000.0).sin();
                wdf.process(x)
            })
            .collect();
        let amplitude = metrics::single_bin_amplitude(&output[2_400..], 1_000.0, 48_000.0);
        wdf.reset();
        amplitude
    };
    let normal_transformer = transformer_amplitude(&mut normal);
    let high_transformer = transformer_amplitude(&mut high);
    assert!(
        high_transformer > normal_transformer * 3.8,
        "input transformer secondary level did not follow turns ratio: {normal_transformer} vs {high_transformer}"
    );
    let normal_amp = assembly_sine_amplitude(&mut normal);
    let high_amp = assembly_sine_amplitude(&mut high);
    let alternate_output = source.replace(
        "transformer(2:1, NEVE-1073-OUTPUT)",
        "transformer(4:1, NEVE-1073-OUTPUT)",
    );
    assert_ne!(source, alternate_output);
    let mut output_ratio =
        compile_pedal(&parse(&alternate_output), 48_000.0).expect("compile 4:1 output transformer");
    let output_ratio_amp = assembly_sine_amplitude(&mut output_ratio);
    eprintln!("output turns 2:1 -> {normal_amp:.9} V; 4:1 -> {output_ratio_amp:.9} V");
    eprintln!("input turns 1:2 -> {normal_amp:.9} V; 1:8 -> {high_amp:.9} V");
    assert!(
        (high_amp - normal_amp).abs() > normal_amp * 0.02,
        "input turns ratio has no measurable effect on assembled preamp"
    );
    assert!(
        (1.9..=2.1).contains(&(normal_amp / output_ratio_amp)),
        "output transformer did not step down according to its turns ratio"
    );
}

#[test]
fn ba284_mic_stage_matches_spice_level() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(BA284_PATH);
    if !path.exists() {
        eprintln!("SKIP: private BA284 fixture absent");
        return;
    }
    let pedal = parse_and_expand_pedal_file(&path).expect("parse BA284 mic stage");
    let mut processor = compile_pedal(&pedal, 48_000.0).expect("compile coupled BA284 mic stage");
    assert!(matches!(
        processor.stages.as_slice(),
        [pedalkernel_rt::processor::Stage::MultiNl(_)]
    ));
    let sample_count = 14_400;
    let input =
        |i: usize, rate: f64| 0.001 * (std::f64::consts::TAU * 1_000.0 * i as f64 / rate).sin();
    let wdf: Vec<_> = (0..sample_count)
        .map(|i| processor.process(input(i, 48_000.0)))
        .collect();
    let runner = SpiceRunner::new(SpiceConfig {
        sample_rate: 48_000,
        oversample: 4,
    });
    let spice_input: Vec<_> = (0..sample_count * 4).map(|i| input(i, 192_000.0)).collect();
    let deck = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("spice-circuits/active/neve1073_ba284_mic.spice");
    let spice = runner
        .simulate_from_operating_point(&deck, &spice_input, "v_out")
        .expect("ngspice BA284 run");
    let wdf_amp = metrics::single_bin_amplitude(&wdf[12_000..], 1_000.0, 48_000.0);
    let spice = runner.decimate_to_base(&spice);
    let spice_amp = metrics::single_bin_amplitude(&spice[spice.len() - 2_400..], 1_000.0, 48_000.0);
    eprintln!("BA284 1 kHz amplitude: WDF {wdf_amp:.9} V, SPICE {spice_amp:.9} V");
    assert!(wdf_amp.is_finite() && spice_amp.is_finite());
    assert!(spice_amp > 1e-8, "ngspice reference produced no AC signal");
    let relative_level = wdf_amp / spice_amp;
    assert!(
        (0.8..=1.25).contains(&relative_level),
        "BA284 WDF/SPICE 1 kHz level ratio {relative_level:.6} is outside ±2 dB"
    );
}

#[test]
#[ignore = "diagnostic: monolithic three-BJT solve is too slow for routine tests"]
fn ba284_monolithic_probe() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(BA284_PATH);
    let pedal = parse_and_expand_pedal_file(&path).expect("parse BA284");
    let mut options = CompileOptions::default().force_monolithic();
    options.skip_k_tables = true;
    let mut processor =
        compile_pedal_with_options(&pedal, 48_000.0, options).expect("compile monolithic BA284");
    let mut peak = 0.0_f64;
    for i in 0..2_400 {
        let input = 0.001 * (std::f64::consts::TAU * 1_000.0 * i as f64 / 48_000.0).sin();
        peak = peak.max(processor.process(input).abs());
    }
    eprintln!("BA284 monolithic peak over 50 ms: {peak:.9} V");
    assert!(peak > 1e-8);
}
