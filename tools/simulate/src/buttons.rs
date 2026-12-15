//! K1 body buttons enter through the same raw transport as real hardware.
use std::time::{Duration, Instant};

use booster::{ButtonEventMsg, ButtonEventType};
use color_eyre::{
    Result,
    eyre::{ensure, eyre},
};
#[cfg(feature = "local")]
use eframe::egui;
use types::primary_state::PrimaryState;

use crate::robotics::Robotics;

pub async fn publish(session: &zenoh::Session, button: i32, event: ButtonEventType) -> Result<()> {
    let bytes =
        cdr::serialize::<_, _, cdr::CdrLe>(&ButtonEventMsg { button, event }, cdr::Infinite)?;
    session
        .put("rt/button_event", bytes)
        .await
        .map_err(|error| eyre!("{error}"))
}

// One second is the simulator's hold threshold, not a firmware timing guarantee.
const HOLD: Duration = Duration::from_secs(1);
pub(crate) const STARTUP_TIMEOUT: Duration = Duration::from_secs(10);

#[derive(Default)]
pub struct BodyButtons {
    held: Option<(i32, Instant, bool)>,
}
impl BodyButtons {
    pub fn cancel(&mut self, io: &Robotics) -> Result<()> {
        if let Some((button, _, long)) = self.held.take() {
            if long {
                io.button_event(button, ButtonEventType::LongPressEnd)?;
            }
            io.button_event(button, ButtonEventType::PressUp)?;
        }
        Ok(())
    }

    /// Advance the wall-clock hold while the logical match clock may be paused.
    pub(crate) fn poll(&mut self, io: &Robotics) -> Result<()> {
        if let Some((button, started, long)) = &mut self.held
            && !*long
            && started.elapsed() >= HOLD
        {
            io.button_event(*button, ButtonEventType::LongPressStart)?;
            io.button_event(*button, ButtonEventType::LongPressHold)?;
            *long = true;
        }
        Ok(())
    }

    pub(crate) fn down(&mut self, io: &Robotics, button: i32) -> Result<()> {
        ensure!((0..=2).contains(&button), "Unknown K1 button {button}");
        ensure!(self.held.is_none(), "A K1 button is already held");
        io.button_event(button, ButtonEventType::PressDown)?;
        self.held = Some((button, Instant::now(), false));
        Ok(())
    }

    pub(crate) fn up(&mut self, io: &Robotics, button: i32) -> Result<()> {
        self.poll(io)?;
        let Some((held, _, long)) = self.held else {
            return Err(eyre!("No K1 button is held"));
        };
        ensure!(held == button, "Released button {button}, expected {held}");
        release(io, button, long)?;
        self.held = None;
        Ok(())
    }

    #[cfg(feature = "local")]
    pub fn ui(&mut self, ui: &mut egui::Ui, io: &Robotics) -> Result<()> {
        let mut rects = [egui::Rect::NOTHING; 3];
        ui.spacing_mut().item_spacing.x = 2.0;
        for (button, label, help) in [
            (0, "F1", "Tap to enter Damping"),
            (
                1,
                "Stand",
                "Tap for Prepare; hold 1 second and release for Initial",
            ),
            (
                2,
                "Walk",
                "Hold 1 second and release to enter Playing from Initial",
            ),
        ] {
            let response = ui
                .add(egui::Button::new(label).min_size(egui::vec2(36.0, 0.0)))
                .on_hover_text(help);
            rects[button as usize] = response.rect;
            if self.held.is_none() {
                if response.is_pointer_button_down_on() {
                    self.down(io, button)?;
                } else if response.clicked() {
                    press(io, button, false)?;
                }
            }
        }
        ui.spacing_mut().item_spacing.x = ui.style().spacing.item_spacing.x;
        self.poll(io)?;
        if let Some((button, started, long)) = self.held {
            // Fills while the press counts toward the long-press threshold.
            let rect = rects[button as usize].shrink2(egui::vec2(3.0, 2.0));
            let progress = (started.elapsed().as_secs_f32() / HOLD.as_secs_f32()).min(1.0);
            let bar = egui::Rect::from_min_max(
                egui::pos2(rect.left(), rect.bottom() - 2.0),
                egui::pos2(rect.left() + rect.width() * progress, rect.bottom()),
            );
            let visuals = ui.visuals();
            let color = if long {
                visuals.selection.stroke.color
            } else {
                visuals.selection.bg_fill
            };
            ui.painter().rect_filled(bar, 1.0, color);
            ui.ctx().request_repaint();
            if ui.input(|input| !input.pointer.primary_down() || !input.focused) {
                self.up(io, button)?;
            }
        }
        Ok(())
    }
}
fn release(io: &Robotics, button: i32, long: bool) -> Result<()> {
    if long {
        io.button_event(button, ButtonEventType::LongPressEnd)?;
    }
    io.button_event(button, ButtonEventType::PressUp)?;
    if !long {
        io.button_event(button, ButtonEventType::SingleClick)?;
    }
    Ok(())
}
fn press(io: &Robotics, button: i32, long: bool) -> Result<()> {
    io.button_event(button, ButtonEventType::PressDown)?;
    if long {
        io.button_event(button, ButtonEventType::LongPressStart)?;
        io.button_event(button, ButtonEventType::LongPressHold)?;
    }
    release(io, button, long)
}

/// Boot through the real button handler and safe-pose check. No primary-state override
/// survives startup, so subsequent buttons and Game Controller packets own the state.
#[derive(Default)]
pub struct Startup {
    started: Option<Instant>,
    last_press: Option<Instant>,
}
impl Startup {
    pub fn advance(&mut self, io: &Robotics) -> Result<bool, String> {
        let started = self.started.get_or_insert_with(Instant::now);
        let primary = io.primary.get_latest().map(|state| *state);
        let active = primary
            .is_some_and(|state| !matches!(state, PrimaryState::Damping | PrimaryState::Prepare));
        // Team bootstrap polls again while catching up to the match clock.
        // Once the legs are under control, only the overall bootstrap deadline applies.
        if active && io.actuator_control().supports_standing() {
            return Ok(true);
        }
        if started.elapsed() > STARTUP_TIMEOUT {
            return Err(format!(
                "Startup could not acquire joint control: primary={primary:?}, sdk_mode={:?}, safe_pose={:?}",
                io.actuator_control().mode,
                io.safe_pose.get_latest()
            ));
        }
        if active {
            return Ok(false);
        }
        if io.safe_pose.get_latest().is_none()
            || (primary == Some(PrimaryState::Prepare)
                && (io.safe_pose.get_latest().is_none_or(|safe| !*safe)
                    || io.actuator_control().mode != booster::RobotMode::Prepare
                    || io.posture.get_latest().is_none_or(|posture| {
                        !posture.is_valid(io.now())
                            || posture.posture != types::fall_detection::Posture::Upright
                    })))
            || self
                .last_press
                .is_some_and(|last| last.elapsed() < Duration::from_millis(250))
        {
            return Ok(false);
        }
        if let Some(primary) = primary {
            press(io, 1, primary == PrimaryState::Prepare)
                .map_err(|error| format!("Startup button: {error:#}"))?;
            self.last_press = Some(Instant::now());
        }
        Ok(false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{path::PathBuf, sync::Arc};
    use types::buttons::{ButtonPressType, Buttons};

    #[tokio::test(flavor = "multi_thread")]
    async fn raw_body_events_reach_the_real_handler_and_primary_state_filter() {
        let context = Arc::new(
            crate::robotics::scoped_transport(None, crate::ZENOH_NAMESPACE)
                .unwrap()
                .with_namespace("/button_test")
                .with_parameter_layers([
                    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../etc/parameters/base")
                ])
                .build()
                .await
                .unwrap(),
        );
        let node = context.create_node("test").build().await.unwrap();
        let buttons = node
            .subscriber::<Buttons<Option<ButtonPressType>>>("buttons")
            .build()
            .await
            .unwrap();
        let primary = node
            .subscriber::<PrimaryState>("primary_state")
            .build()
            .await
            .unwrap();
        let safe = node
            .publisher::<bool>("is_safe_pose")
            .build()
            .await
            .unwrap();
        let mut tasks = tokio::task::JoinSet::new();
        tasks.spawn(button_event_bridge::run_boxed(
            context.clone(),
            context.session().clone(),
        ));
        tasks.spawn(button_event_handler::run_boxed(context.clone()));
        let (_control, sdk) =
            crate::simulated_sdk::start(&tokio::runtime::Handle::current(), &context)
                .await
                .unwrap();
        let _sdk = tokio_util::task::AbortOnDropHandle::new(sdk);
        tasks.spawn(primary_state_filter::run_boxed(
            context.clone(),
            context.session().clone(),
        ));
        tokio::time::timeout(Duration::from_secs(10), async {
            assert_eq!(primary.recv().await.unwrap(), PrimaryState::Damping);
            // Acknowledge discovery through the real bridge/handler, then start assertions.
            loop {
                safe.publish(context.clock().now(), &true).await.unwrap();
                publish(context.session(), 0, ButtonEventType::PressDown)
                    .await
                    .unwrap();
                if tokio::time::timeout(Duration::from_millis(50), buttons.recv())
                    .await
                    .is_ok()
                {
                    break;
                }
            }
            // Prove PressDown alone does not change primary state; this also acknowledges
            // the safe-pose cache before sending Stand.
            loop {
                safe.publish(context.clock().now(), &true).await.unwrap();
                publish(context.session(), 0, ButtonEventType::PressDown)
                    .await
                    .unwrap();
                if let Ok(Ok(state)) =
                    tokio::time::timeout(Duration::from_millis(50), primary.recv()).await
                {
                    assert_eq!(state, PrimaryState::Damping);
                    break;
                }
            }
            for (button, long, expected) in [
                (1, false, PrimaryState::Prepare),
                (1, true, PrimaryState::Initial),
                (2, true, PrimaryState::Playing),
                (0, false, PrimaryState::Damping),
            ] {
                publish(context.session(), button, ButtonEventType::PressDown)
                    .await
                    .unwrap();
                if long {
                    publish(context.session(), button, ButtonEventType::LongPressStart)
                        .await
                        .unwrap();
                    publish(context.session(), button, ButtonEventType::LongPressHold)
                        .await
                        .unwrap();
                    publish(context.session(), button, ButtonEventType::LongPressEnd)
                        .await
                        .unwrap();
                }
                publish(context.session(), button, ButtonEventType::PressUp)
                    .await
                    .unwrap();
                loop {
                    let event = buttons.recv().await.unwrap();
                    if let Some(press) = event[button] {
                        assert!(matches!(
                            (press, long),
                            (ButtonPressType::Long, true) | (ButtonPressType::Short, false)
                        ));
                        break;
                    }
                }
                loop {
                    if primary.recv().await.unwrap() == expected {
                        break;
                    }
                }
            }
        })
        .await
        .unwrap();
        tasks.abort_all();
        while tasks.join_next().await.is_some() {}
        context.shutdown().unwrap();
    }
}
