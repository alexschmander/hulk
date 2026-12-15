use crate::{
    BallSize, Competition, Configuration, FieldConfiguration, Profile, RefereeMode, RobotId,
    TeamId, assets,
};
use color_eyre::eyre::{Result, WrapErr, ensure, eyre};
use serde::{Deserialize, Serialize};
use simulator_protocol::{Build, SPEEDS, VERSION, robot_id};
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Manifest {
    pub version: u32,
    #[serde(rename = "match")]
    pub settings: Settings,
    pub placement: BTreeMap<String, Vec<String>>,
    #[serde(default)]
    pub build: BTreeMap<String, Policy>,
    #[serde(default)]
    pub reference: Option<Pins>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Settings {
    pub location: String,
    #[serde(default)]
    pub profile: Profile,
    pub referee: RefereeMode,
    #[serde(default)]
    pub competition: Competition,
    #[serde(default)]
    pub ball: BallSize,
    #[serde(default = "normal")]
    pub speed: f64,
    #[serde(default)]
    pub record_mcap: bool,
}

fn normal() -> f64 {
    1.0
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum Policy {
    #[default]
    Reference,
    Workspace,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Pins {
    pub binary: String,
    pub models: String,
}

impl From<&Build> for Pins {
    fn from(build: &Build) -> Self {
        Self {
            binary: build.binary.clone(),
            models: build.models.clone(),
        }
    }
}

pub(super) fn valid_hash(hash: &str) -> bool {
    hash.len() == 64
        && hash
            .bytes()
            .all(|c| c.is_ascii_hexdigit() && !c.is_ascii_uppercase())
}

pub(super) fn valid_host(host: &str) -> bool {
    (1..=64).contains(&host.len())
        && host
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'-' | b'_' | b'.'))
        && !matches!(host, "." | "..")
}

impl Manifest {
    pub fn load(path: &Path) -> Result<Self> {
        let bytes =
            fs::read_to_string(path).wrap_err_with(|| format!("Manifest {}", path.display()))?;
        ensure!(bytes.len() <= 64 * 1024, "Manifest exceeds 64 KiB");
        let value: Self = toml::from_str(&bytes).wrap_err("Invalid match manifest")?;
        value.roster()?;
        Ok(value)
    }

    /// Parse each role's own copy, including the copy received from the server.
    pub fn roster(&self) -> Result<BTreeMap<RobotId, String>> {
        ensure!(
            self.version == VERSION,
            "Expected manifest version {VERSION}"
        );
        ensure!(
            SPEEDS.contains(&self.settings.speed),
            "Speed must be one of {SPEEDS:?}"
        );
        ensure!(
            valid_host(&self.settings.location),
            "Invalid field location"
        );
        let mut roster = BTreeMap::new();
        for (host, names) in &self.placement {
            ensure!(
                valid_host(host) && !names.is_empty(),
                "Invalid or empty placement {host:?}"
            );
            for name in names {
                let id = robot_id(name).ok_or_else(|| eyre!("Invalid player {name:?}"))?;
                ensure!(
                    name == &id.to_string(),
                    "Use the canonical player name {id}"
                );
                ensure!(
                    roster.insert(id, host.clone()).is_none(),
                    "Duplicate player {id}"
                );
            }
        }
        ensure!(
            roster.keys().any(|id| id.team == TeamId::Hulks),
            "At least one HULK is required"
        );
        for name in self.build.keys().filter(|n| n.as_str() != "default") {
            ensure!(
                roster.keys().any(|id| &id.to_string() == name),
                "Unknown build slot {name}"
            );
        }
        ensure!(
            roster.keys().filter(|&&id| self.workspace(id)).count() <= 1,
            "Only one workspace slot may be reserved"
        );
        if let Some(pins) = &self.reference {
            ensure!(
                valid_hash(&pins.binary) && valid_hash(&pins.models),
                "Expected lowercase SHA-256 reference digests"
            );
        }
        Ok(roster)
    }

    pub fn workspace(&self, id: RobotId) -> bool {
        self.build
            .get(&id.to_string())
            .or_else(|| self.build.get("default"))
            .copied()
            .unwrap_or_default()
            == Policy::Workspace
    }

    pub fn configuration(
        &self,
        parameter_root: Option<PathBuf>,
        model_directory: Option<PathBuf>,
    ) -> Result<Configuration> {
        let roster = self.roster()?;
        let parameter_root =
            parameter_root.unwrap_or_else(|| assets::data_root().join("parameters"));
        let field = FieldConfiguration::load(&parameter_root, &self.settings.location)?
            .with_ball(self.settings.ball);
        field.validate().map_err(|error| eyre!(error))?;
        let count = |team| roster.keys().filter(|id| id.team == team).count() as u8;
        Ok(Configuration {
            referee: self.settings.referee,
            competition: self.settings.competition,
            parameter_root,
            model_directory: model_directory
                .unwrap_or_else(|| assets::data_root().join("neural_networks")),
            router: None,
            namespace: "/".into(),
            location: Some(self.settings.location.clone()),
            robot_count: count(TeamId::Hulks),
            opponent_count: count(TeamId::Opponents),
            field_configuration: Some(field),
            profile: self.settings.profile,
            mcap_enabled: Some(self.settings.record_mcap),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const BASE: &str = r#"
version = 1
[match]
location = "hsl_middle"
profile = { custom = { filtering = false, body_state = true, localization = true } }
referee = "automatic"
speed = 16
[placement]
lab = ["hulks/1", "opponents/1"]
laptop = ["hulks/3"]
[build]
default = "reference"
"hulks/3" = "workspace"
"#;

    #[test]
    fn shipped_manifests_reserve_the_documented_players() {
        for (contents, players, hosts, workspace) in [
            (include_str!("../../distributed/local.toml"), 3, 1, true),
            (
                include_str!("../../distributed/colocated.toml"),
                10,
                1,
                false,
            ),
            (include_str!("../../distributed/match.toml"), 10, 2, false),
            (
                include_str!("../../distributed/developer.toml"),
                10,
                3,
                true,
            ),
        ] {
            let manifest: Manifest = toml::from_str(contents).unwrap();
            let roster = manifest.roster().unwrap();
            assert_eq!(roster.len(), players);
            assert_eq!(manifest.placement.len(), hosts);
            for id in roster.keys() {
                assert_eq!(
                    manifest.workspace(*id),
                    workspace && id.to_string() == "hulks/3"
                );
            }
        }
    }

    #[test]
    fn assignment_is_unique_and_uses_both_parts_of_player_identity() {
        let m: Manifest = toml::from_str(BASE).unwrap();
        let roster = m.roster().unwrap();
        assert_eq!(roster.len(), 3);
        assert!(m.workspace(robot_id("/hulks/3").unwrap()));
        assert!(!m.workspace(RobotId::FIRST));
        assert!(m.settings.profile.estimators().localization);
        assert!(!m.settings.profile.estimators().filtering);
        for bad in [
            BASE.replace("hulks/3", "hulks/1"),
            BASE.replace("hulks/3", "hulks/6"),
            BASE.replace("hulks/3", "/hulks/3"),
            BASE.replace("16", "3"),
            BASE.replace("hsl_middle", "../etc"),
            BASE.replace("reference", "workspace"),
            BASE.replace("version = 1", "version = 0"),
        ] {
            assert!(
                toml::from_str::<Manifest>(&bad).unwrap().roster().is_err(),
                "{bad}"
            );
        }
    }
}
