use zenoh::Config;

/// A peer bound to an ephemeral loopback port with no configured connections or discovery.
/// Use this as a starting point for tests that need specific Zenoh settings.
pub fn isolated_config() -> Config {
    Config::from_json5(
        "{
            mode: 'peer',
            connect: { endpoints: [] },
            listen: { endpoints: ['tcp/127.0.0.1:0'] },
            scouting: { multicast: { enabled: false }, gossip: { enabled: false } },
        }",
    )
    .expect("valid static loopback config")
}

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
