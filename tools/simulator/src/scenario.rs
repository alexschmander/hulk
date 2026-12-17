//! Presets are server manifests extended with optional launch and scene settings.
use eyre::{Result, WrapErr, ensure, eyre};
use serde::{Deserialize, Serialize};
use simulator_protocol::{SPEEDS, VERSION, robot_id};
use std::{
    collections::BTreeMap,
    fs::{self, File},
    io::Write,
    net::Ipv4Addr,
    path::Path,
};

pub const PROFILES: &[&str] = &[
    "motion_behavior",
    "filtering",
    "body_state_odometry",
    "localization",
];
pub const ESTIMATORS: [&str; 3] = ["filtering", "body_state", "localization"];
pub const COMPETITIONS: &[&str] = &[
    "small",
    "middle",
    "large",
    "small_foundation",
    "middle_foundation",
    "large_foundation",
];
pub const BALLS: &[&str] = &["location", "mini", "size3", "size4", "size5"];

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    pub version: u32,
    #[serde(rename = "match")]
    pub settings: Settings,
    pub placement: BTreeMap<String, Vec<String>>,
    #[serde(default)]
    pub build: BTreeMap<String, String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference: Option<Pins>,
    #[serde(default)]
    pub server: Server,
    #[serde(default)]
    pub scene: Scene,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct Pins {
    pub binary: String,
    pub models: String,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields, default)]
pub struct Settings {
    pub location: String,
    pub competition: String,
    pub referee: String,
    pub profile: Profile,
    pub speed: f64,
    pub ball: String,
    pub record_mcap: bool,
}
impl Default for Settings {
    fn default() -> Self {
        Self {
            location: "hsl_middle".into(),
            competition: "middle".into(),
            referee: "automatic".into(),
            profile: Profile::Preset("motion_behavior".into()),
            speed: 1.,
            ball: "location".into(),
            record_mcap: false,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(untagged, deny_unknown_fields)]
pub enum Profile {
    Preset(String),
    Custom { custom: BTreeMap<String, bool> },
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields, default)]
pub struct Server {
    pub listen: String,
    pub router_port: u16,
    pub relay_port: u16,
    pub threads: usize,
}

impl Default for Server {
    fn default() -> Self {
        Self {
            listen: "auto:7600".into(),
            router_port: 0,
            relay_port: 0,
            threads: 1,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, Default, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Scene {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ball: Option<[f64; 2]>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub robots: BTreeMap<String, [f64; 3]>,
}

pub(crate) fn label(value: &str) -> bool {
    (1..=64).contains(&value.len())
        && value
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'.' | b'-' | b'_'))
        && !matches!(value, "." | "..")
}

impl Scenario {
    pub fn load(root: &Path, name: &str) -> Result<Self> {
        let preset = root
            .join("tools/simulate/distributed")
            .join(format!("{name}.toml"));
        let path = if label(name) && preset.is_file() {
            preset
        } else {
            root.join(name)
        };
        let data =
            fs::read_to_string(&path).wrap_err_with(|| format!("Opening {}", path.display()))?;
        ensure!(data.len() <= 65536, "Scenario exceeds 64 KiB");
        let mut scenario: Self = toml::from_str(&data)?;
        scenario.normalize()?;
        Ok(scenario)
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        self.validate()?;
        let data = toml::to_string_pretty(self)?;
        File::create_new(path)
            .wrap_err_with(|| format!("Creating {}", path.display()))?
            .write_all(data.as_bytes())?;
        Ok(())
    }

    pub(crate) fn manifest(&self) -> Result<String> {
        self.validate()?;
        let mut table = toml::Table::try_from(self)?;
        table.remove("scene");
        table.remove("server");
        Ok(toml::to_string(&table)?)
    }

    pub fn has_home_player(&self) -> bool {
        self.placement
            .values()
            .flatten()
            .any(|slot| slot.starts_with("hulks/"))
    }

    pub fn players(&self) -> BTreeMap<String, String> {
        self.placement
            .iter()
            .flat_map(|(host, slots)| slots.iter().map(|name| (name.clone(), host.clone())))
            .collect()
    }

    pub fn set_players(&mut self, players: &BTreeMap<String, String>) {
        self.placement.clear();
        for (slot, host) in players {
            self.placement
                .entry(host.clone())
                .or_default()
                .push(slot.clone());
        }
        self.scene
            .robots
            .retain(|name, _| players.contains_key(name));
        self.build
            .retain(|name, _| name == "default" || players.contains_key(name));
    }

    pub fn normalize(&mut self) -> Result<()> {
        self.build
            .entry("default".into())
            .or_insert_with(|| "reference".into());
        self.validate()?;
        for slots in self.placement.values_mut() {
            slots.sort();
        }
        Ok(())
    }

    pub fn validate(&self) -> Result<()> {
        ensure!(
            self.version == VERSION,
            "Expected scenario version {VERSION}"
        );
        ensure!(self.has_home_player(), "At least one HULK is required");
        let slots = self.players();
        ensure!(
            slots.len() == self.placement.values().map(Vec::len).sum::<usize>(),
            "Duplicate player"
        );
        for (host, names) in &self.placement {
            ensure!(label(host) && !names.is_empty(), "Invalid placement {host}");
            for name in names {
                ensure!(
                    robot_id(name).is_some_and(|id| id.to_string() == *name),
                    "Invalid player {name}"
                );
            }
        }
        for (name, policy) in &self.build {
            ensure!(
                (name == "default" || slots.contains_key(name))
                    && matches!(policy.as_str(), "reference" | "workspace"),
                "Invalid build policy for {name}"
            );
        }
        ensure!(
            slots
                .keys()
                .filter(|name| self
                    .build
                    .get(*name)
                    .or_else(|| self.build.get("default"))
                    .is_some_and(|s| s == "workspace"))
                .count()
                <= 1,
            "Only one workspace player is supported"
        );
        if let Some(pins) = &self.reference {
            for digest in [&pins.binary, &pins.models] {
                ensure!(
                    digest.len() == 64
                        && digest
                            .bytes()
                            .all(|c| c.is_ascii_hexdigit() && !c.is_ascii_uppercase()),
                    "Invalid reference digest"
                );
            }
        }
        let m = &self.settings;
        ensure!(label(&m.location), "Invalid location");
        ensure!(
            COMPETITIONS.contains(&m.competition.as_str()) && BALLS.contains(&m.ball.as_str()),
            "Invalid competition or ball"
        );
        ensure!(
            matches!(m.referee.as_str(), "automatic" | "external"),
            "Invalid referee"
        );
        ensure!(SPEEDS.contains(&m.speed), "Invalid speed");
        match &m.profile {
            Profile::Preset(p) => ensure!(PROFILES.contains(&p.as_str()), "Invalid profile {p}"),
            Profile::Custom { custom } => ensure!(
                custom.len() == ESTIMATORS.len()
                    && ESTIMATORS.iter().all(|key| custom.contains_key(*key)),
                "Invalid custom profile"
            ),
        }
        ensure!(self.server.threads > 0, "Expected a positive thread count");
        let (host, port) = self
            .server
            .listen
            .split_once(':')
            .ok_or_else(|| eyre!("Expected IPv4:port or auto:port"))?;
        if host != "auto" {
            let addr = host.parse::<Ipv4Addr>()?;
            ensure!(
                !addr.is_unspecified() && !addr.is_multicast(),
                "Use a specific IPv4 address"
            );
        }
        let port = port.parse::<u16>()?;
        ensure!(
            port == 0 || port != self.server.router_port,
            "Server and router need distinct TCP ports"
        );
        for (id, pose) in &self.scene.robots {
            ensure!(slots.contains_key(id), "Unknown scene player {id}");
            ensure!(
                pose.iter().all(|n| (*n as f32).is_finite()),
                "Invalid position for {id}"
            );
        }
        if let Some(ball) = self.scene.ball {
            ensure!(
                ball.iter().all(|n| (*n as f32).is_finite()),
                "Invalid ball position"
            );
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn checkout() -> &'static Path {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap()
    }

    #[test]
    fn all_presets_round_trip_without_leaking_editor_fields_to_the_server() {
        let folder = tempfile::tempdir().unwrap();
        for name in ["colocated", "local", "match", "developer"] {
            let mut scenario = Scenario::load(checkout(), name).unwrap();
            scenario.scene.ball = Some([0.75, -1.]);
            scenario.server.listen = "auto:0".into();
            let path = folder.path().join(format!("{name}.toml"));
            scenario.save(&path).unwrap();
            assert!(scenario.save(&path).is_err());
            assert_eq!(
                Scenario::load(folder.path(), path.to_str().unwrap()).unwrap(),
                scenario
            );
            let manifest = scenario.manifest().unwrap();
            let table = manifest.parse::<toml::Table>().unwrap();
            assert!(!table.contains_key("server") && !table.contains_key("scene"));
            assert!(table.contains_key("match") && table.contains_key("placement"));
        }
    }

    #[test]
    fn invalid_rosters_and_positions_fail_before_a_save_or_remote_launch() {
        let mut scenario = Scenario::load(checkout(), "local").unwrap();
        scenario
            .placement
            .insert("away".into(), vec!["hulks/1".into()]);
        assert!(scenario.normalize().is_err());
        scenario.placement.remove("away");
        scenario.scene.robots.insert("hulks/2".into(), [0.; 3]);
        assert!(scenario.validate().is_err());
        scenario.scene.robots.clear();
        scenario.scene.ball = Some([f64::INFINITY, 0.]);
        assert!(scenario.validate().is_err());
        scenario.scene.ball = None;
        scenario.server.router_port = 7600;
        assert!(scenario.validate().is_err());
    }
}
