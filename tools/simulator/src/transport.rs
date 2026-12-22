use color_eyre::{
    Result,
    eyre::{ensure, eyre},
};
use ros_z::config::isolated_config;
use ros_z::context::{Context, ContextBuilder};
use zenoh::Config;

/// Connect only to the specified router, without scouting or opening a listener.
pub fn isolated_client_config(router: &str) -> zenoh::Result<Config> {
    let mut config = isolated_config();
    config.insert_json5("mode", "'client'")?;
    config.insert_json5("listen/endpoints", "[]")?;
    config.insert_json5(
        "connect/endpoints",
        &serde_json::json!([router]).to_string(),
    )?;
    Ok(config)
}

/// A router that accepts connections on an ephemeral loopback port only.
pub fn loopback_router_config() -> Config {
    let mut config = isolated_config();
    config
        .insert_json5("mode", "'router'")
        .expect("valid router mode");
    config
}

/// Restrict the entire session, including raw Booster SDK traffic.
pub fn scoped_context(mut config: Config, scope: &str) -> Result<ContextBuilder> {
    config
        .insert_json5("namespace", &serde_json::to_string(scope)?)
        .map_err(|error| eyre!("{error}"))?;
    Ok(ContextBuilder::default().with_zenoh_config(config))
}

pub fn verify_scope(context: &Context, scope: &str) -> Result<()> {
    ensure!(
        context
            .session()
            .config()
            .get("namespace")
            .is_ok_and(
                |value| serde_json::from_str::<String>(&value).ok().as_deref() == Some(scope)
            ),
        "unexpected simulator transport namespace"
    );
    Ok(())
}
