use std::{num::NonZeroU32, path::Path, time::Duration};

use clap::Parser;
use color_eyre::Result;
use simulator::{Configuration, FieldConfiguration, Profile, RefereeMode};

/// Run a local, headless match with the automatic referee.
#[derive(Parser)]
struct Arguments {
    /// Duration in simulation seconds.
    #[arg(long, default_value = "10")]
    seconds: NonZeroU32,
    #[arg(long, default_value_t = 1)]
    robots: u8,
    #[arg(long, default_value_t = 0)]
    opponents: u8,
    #[arg(long, default_value = "hsl_middle")]
    location: String,
    #[arg(long, default_value = "motion_behavior", value_parser = parse_profile)]
    profile: Profile,
    /// Capture each player's ROS-Z topics in a separate MCAP file.
    #[arg(long)]
    record: bool,
}

fn parse_profile(name: &str) -> serde_json::Result<Profile> {
    serde_json::from_value(serde_json::Value::String(name.into()))
}

fn main() -> Result<()> {
    color_eyre::install()?;
    let args = Arguments::parse();
    let etc = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../etc");
    let parameter_root = etc.join("parameters");
    let configuration = Configuration {
        referee: RefereeMode::Automatic,
        competition: Default::default(),
        field: FieldConfiguration::load(&parameter_root, &args.location)?,
        parameter_root,
        model_directory: etc.join("neural_networks"),
        router: None,
        location: args.location,
        robot_count: args.robots,
        opponent_count: args.opponents,
        profile: args.profile,
        mcap_enabled: Some(args.record),
    };
    let directory = simulator::run_headless(
        configuration,
        Duration::from_secs(args.seconds.get().into()),
    )?;
    println!("Session saved in {}", directory.display());
    Ok(())
}
