//! Compatibility checks for independently built roles. Optional ROS-Z topics do
//! not participate in this digest. Twix discovers those on the selected instance.
#[cfg(feature = "physics")]
use crate::parameters::SimulatorParameters;
use crate::{Configuration, assets, robot_io::JOINTS};
use color_eyre::eyre::{Result, WrapErr, ensure, eyre};
use ros_z::Message;
use serde_json::Value;
#[cfg(feature = "robot")]
use serde_json::json;
use sha2::{Digest, Sha256};
use simulator_protocol::{Build, STEP_NS, VERSION};
use std::{collections::BTreeMap, fs, io, path::Path};

fn sha(value: impl AsRef<[u8]>) -> String {
    format!("{:x}", Sha256::digest(value.as_ref()))
}

pub(super) fn file_digest(path: &Path) -> Result<String> {
    let mut hash = Sha256::new();
    let mut file =
        fs::File::open(path).wrap_err_with(|| format!("Cannot open {}", path.display()))?;
    io::copy(&mut file, &mut hash)?;
    Ok(format!("{:x}", hash.finalize()))
}

pub(super) fn contract() -> String {
    use hsl_network_messages::{
        GameControllerReturnMessage, GameControllerStateMessage, HulkMessage,
    };
    let mut hash = Sha256::new();
    hash.update(
        b"K1/step/2;failure-receipt/1;little-endian;fixed;xyz-m;xyzw;world-z-up;camera-rdf;rad;ns;HSL-20-return-4",
    );
    hash.update(VERSION.to_le_bytes());
    hash.update(STEP_NS.to_le_bytes());
    hash.update(JOINTS.join(","));
    for schema in [
        booster::LowState::schema_hash(),
        booster::LowCommand::schema_hash(),
        types::primary_state::PrimaryState::schema_hash(),
        types::field_dimensions::FieldDimensions::schema_hash(),
        types::support_foot::SupportFootState::schema_hash(),
        kinematics::robot_kinematics::RobotKinematics::schema_hash(),
        projection::camera_matrix::CameraMatrix::schema_hash(),
        types::object_detection::Object::<types::object_detection::RobocupObjectLabel>::schema_hash(
        ),
        GameControllerStateMessage::schema_hash(),
        GameControllerReturnMessage::schema_hash(),
        HulkMessage::schema_hash(),
    ] {
        hash.update(schema.0);
    }
    format!("{:x}", hash.finalize())
}

#[cfg(feature = "physics")]
pub(super) fn validate_build(build: &Build, field_digest: &str) -> Result<()> {
    use super::manifest::valid_hash;
    ensure!(
        build.contract == contract(),
        "Incompatible joint, timing or match protocol"
    );
    ensure!(build.field == field_digest, "Incompatible field geometry");
    ensure!(
        valid_hash(&build.binary)
            && valid_hash(&build.parameters)
            && !build.model_digests.is_empty()
            && build.model_digests.values().all(|d| valid_hash(d))
            && !build.revision.is_empty()
            && build.revision.len() <= 128,
        "Missing or invalid build information"
    );
    ensure!(
        build.models == sha(serde_json::to_vec(&build.model_digests)?),
        "Inconsistent model digests"
    );
    Ok(())
}

pub(super) fn field(configuration: &Configuration) -> Result<String> {
    Ok(sha(serde_json::to_vec(&configuration.field_configuration)?))
}

fn overlay(base: &mut Value, value: Value) {
    match (base, value) {
        (Value::Object(left), Value::Object(right)) => {
            for (name, value) in right {
                overlay(left.entry(name).or_insert(Value::Null), value);
            }
        }
        (base, value) => *base = value,
    }
}

/// Merge by parameter key, in exactly the same order used to create each
/// context. Host-local paths and UDP ports do not identify a build.
fn parameters(configuration: &Configuration, all: bool) -> Result<BTreeMap<String, Value>> {
    let mut values = BTreeMap::new();
    for layer in [
        configuration.parameter_root.join("base"),
        assets::simulator_root().join("parameters"),
        configuration
            .parameter_root
            .join("location")
            .join(configuration.location.as_deref().unwrap()),
    ] {
        for entry in
            fs::read_dir(&layer).wrap_err_with(|| format!("Parameter layer {}", layer.display()))?
        {
            let path = entry?.path();
            if !path.extension().is_some_and(|s| s == "json5") {
                continue;
            }
            let name = path
                .file_stem()
                .and_then(|n| n.to_str())
                .ok_or_else(|| eyre!("Invalid parameter name"))?;
            if !all && name != "simulator" {
                continue;
            }
            let value: Value = json5::from_str(&fs::read_to_string(&path)?)
                .wrap_err_with(|| format!("Invalid parameter file {}", path.display()))?;
            overlay(values.entry(name.to_owned()).or_insert(Value::Null), value);
        }
    }
    Ok(values)
}

#[cfg(feature = "physics")]
pub(super) fn world_parameters(configuration: &Configuration) -> Result<SimulatorParameters> {
    let mut values = parameters(configuration, false)?;
    let parameters = serde_json::from_value(
        values
            .remove("simulator")
            .ok_or_else(|| eyre!("Missing simulator parameters"))?,
    )?;
    SimulatorParameters::validate(&parameters).map_err(|error| eyre!(error))?;
    Ok(parameters)
}

#[cfg(feature = "robot")]
pub(super) fn build(configuration: &Configuration) -> Result<Build> {
    let mut values = parameters(configuration, true)?;
    let policies = values
        .get("motion_inference")
        .and_then(|settings| settings["policies"].as_object())
        .filter(|policies| !policies.is_empty())
        .ok_or_else(|| eyre!("No motion inference policies"))?;
    let mut models = BTreeMap::new();
    for (name, policy) in policies {
        let file = policy["model_file"]
            .as_str()
            .ok_or_else(|| eyre!("Missing model file for {name}"))?;
        ensure!(
            Path::new(file)
                .components()
                .all(|c| matches!(c, std::path::Component::Normal(_))),
            "Invalid motion model name"
        );
        let path = configuration.model_directory.join(file);
        let digest = file_digest(&path)?;
        ensure!(
            fs::metadata(&path)?.len() > 256,
            "Missing ONNX model or Git LFS pointer at {}",
            path.display()
        );
        models.insert(name.clone(), digest);
    }
    values.get_mut("motion_inference").unwrap()["neural_networks_folder"] = json!("<local>");
    // These are assigned by the server, stored in the assignment and may be
    // edited during a match. Exclude private worker defaults from the hash.
    values.entry("simulator".into()).or_default()["ball"] = json!("<match>");
    values.entry("global".into()).or_default()["field_dimensions"] = json!(
        configuration
            .field_configuration
            .as_ref()
            .unwrap()
            .dimensions
    );
    values.entry("simulator_recording".into()).or_default()["mcap_enabled"] =
        json!(configuration.mcap_enabled);
    values.entry("behavior_node".into()).or_default()["control"]["injected_motion_command"] =
        Value::Null;
    let parameters = sha(serde_json::to_vec(&(values, configuration.profile))?);
    Ok(Build {
        revision: env!("SIMULATOR_REVISION").into(),
        dirty: env!("SIMULATOR_DIRTY") == "true",
        binary: file_digest(&std::env::current_exe()?)?,
        models: sha(serde_json::to_vec(&models)?),
        model_digests: models,
        parameters,
        contract: contract(),
        field: field(configuration)?,
    })
}
