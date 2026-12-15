//! Exercise the public JSON envelopes, including the field names used by the
//! independent Python qualification client.
use simulator_protocol::{
    Command, Hello, Input, Request, RobotId, Role, TeamId, VERSION,
    framing::{self, MAX_COMMAND, MAX_HELLO},
    scene::{ObjectId, Pose, RefereeCall, SceneEdit},
};

fn round_trip(request: Request) {
    let mut bytes = vec![];
    framing::send(&mut bytes, &request, MAX_COMMAND).unwrap();
    let mut reader = bytes.as_slice();
    let restored: Request = framing::receive(&mut reader, MAX_COMMAND).unwrap();
    assert!(reader.is_empty());
    assert_eq!(
        serde_json::to_value(restored).unwrap(),
        serde_json::to_value(request).unwrap()
    );
}

#[test]
fn viewer_commands_and_inputs_have_bounded_frames() {
    let player = RobotId {
        team: TeamId::Opponents,
        number: 5,
    };
    let pose = Pose {
        position_m: [2.0, 0.25, 0.11],
        ..Pose::default()
    };
    round_trip(Request::Poll);
    for command in [
        Command::Acquire,
        Command::Release,
        Command::Pause,
        Command::Resume,
        Command::Advance(15_000),
        Command::SetSpeed(0.25),
        Command::Stop,
        Command::Button(player, Input::Press(2)),
        Command::Button(player, Input::Release(2)),
        Command::Button(player, Input::Cancel),
        Command::Button(player, Input::Whistle),
        Command::Whistle,
        Command::Edit(SceneEdit::ResetRobot { id: player }),
        Command::Referee(RefereeCall::Release(player)),
        Command::Begin(ObjectId::Goal(1)),
        Command::Update(pose),
        Command::Commit(pose),
        Command::Cancel,
        Command::PrepareReplacement(player),
        Command::Reposition(true),
        Command::CommitReplacement,
        Command::CancelReplacement,
        Command::ResetMetrics,
    ] {
        round_trip(Request::Apply {
            session: "match".into(),
            request: "request".into(),
            revision: command.needs_revision().then_some(4),
            command,
        });
    }
}

#[test]
fn version_one_envelope_and_player_identity() {
    let mut bytes = vec![];
    framing::send(
        &mut bytes,
        &Hello {
            version: VERSION,
            role: Role::Manifest,
        },
        MAX_HELLO,
    )
    .unwrap();
    assert_eq!(&bytes[4..], br#"{"version":1,"role":"Manifest"}"#);

    let body = r#"{"Apply":{"session":"s","request":"r","revision":23,"command":{"PrepareReplacement":{"team":"hulks","number":3}}}}"#;
    let request: Request = serde_json::from_str(body).unwrap();
    assert_eq!(serde_json::to_string(&request).unwrap(), body);
    for malformed in [
        body.replace(":3}", ":0}"),
        body.replace(":3}", ":6}"),
        body.replace(":3}", ":-1}"),
        body.replace("hulks", "unknown"),
        body.replace(":3}", r#":3,"index":1}"#),
        body.replace("request", "other"),
        body.replace("PrepareReplacement", "Unknown"),
    ] {
        assert!(
            serde_json::from_str::<Request>(&malformed).is_err(),
            "{malformed}"
        );
    }
}
