/// A team keeps its wire identity separate from its readable transport namespace.
#[derive(
    Clone,
    Copy,
    Debug,
    Default,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    Hash,
    serde::Serialize,
    serde::Deserialize,
)]
#[serde(rename_all = "snake_case")]
pub enum TeamId {
    #[default]
    Hulks,
    Opponents,
}
impl TeamId {
    pub const ALL: [Self; 2] = [Self::Hulks, Self::Opponents];
    pub fn name(self) -> &'static str {
        match self {
            Self::Hulks => "hulks",
            Self::Opponents => "opponents",
        }
    }
    pub fn wire_number(self) -> u8 {
        match self {
            Self::Hulks => 24,
            Self::Opponents => 5,
        }
    }
    pub fn default_away(self) -> bool {
        self == Self::Opponents
    }
}
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub struct RobotId {
    pub team: TeamId,
    #[serde(deserialize_with = "player_number")]
    pub number: u8,
}

fn player_number<'de, D: serde::Deserializer<'de>>(input: D) -> Result<u8, D::Error> {
    let number = <u8 as serde::Deserialize>::deserialize(input)?;
    if !(1..=5).contains(&number) {
        return Err(serde::de::Error::custom(
            "Player number must be 1 through 5",
        ));
    }
    Ok(number)
}
impl RobotId {
    pub const FIRST: Self = Self {
        team: TeamId::Hulks,
        number: 1,
    };
}
impl std::fmt::Display for RobotId {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}/{}", self.team.name(), self.number)
    }
}
pub fn robot_namespace(id: RobotId) -> String {
    format!("/{id}")
}
pub fn robot_id(namespace: &str) -> Option<RobotId> {
    let (team, number) = namespace.trim_start_matches('/').split_once('/')?;
    let team = TeamId::ALL
        .into_iter()
        .find(|candidate| candidate.name() == team)?;
    let number = number
        .parse::<u8>()
        .ok()
        .filter(|number| (1..=5).contains(number))?;
    Some(RobotId { team, number })
}
