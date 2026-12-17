use std::{collections::HashMap, sync::Arc};

use eframe::egui::{Context, Id, Ui};
use egui_tiles::{TileId, Tree};

use crate::{SelectablePanel, backend::RobotBackend};

use self::behavior::LayoutBehavior;

mod behavior;
mod focus;
mod pane;
mod persistence;
mod preset_ui;
mod tab_bar;
mod tree;

pub use focus::FocusDirection;

fn tree_id() -> Id {
    Id::unique(uuid::Uuid::new_v4())
}

pub struct TwixLayout {
    tree: Tree<SelectablePanel>,
    names: HashMap<TileId, String>,
    preset_ui: preset_ui::PresetUi,
    recovery: Option<String>,
    focused: Option<TileId>,
    selector_to_open: Option<TileId>,
    tab_to_reveal: Option<TileId>,
    focus_dirty: bool,
}

impl TwixLayout {
    #[cfg(feature = "simulator")]
    pub fn select_simulator_robot(&mut self, number: Option<simulate::RobotId>) {
        for (_, tile) in self.tree.tiles.iter_mut() {
            if let egui_tiles::Tile::Pane(SelectablePanel::SimulatorPanel(panel)) = tile {
                panel.select_robot(number);
            }
        }
    }

    #[cfg(any(feature = "simulator", feature = "remote-simulator"))]
    pub fn reconnect(&mut self, backend: &Arc<RobotBackend>, context: &Context) {
        for (_, tile) in self.tree.tiles.iter_mut() {
            if let egui_tiles::Tile::Pane(panel) = tile {
                if matches!(panel, SelectablePanel::SimulatorPanel(_)) {
                    continue;
                }
                let saved = panel.save();
                match SelectablePanel::new(crate::panel::PanelCreationContext {
                    backend: backend.clone(),
                    value: Some(&saved),
                    egui_context: context.clone(),
                }) {
                    Ok(replacement) => *panel = replacement,
                    Err(error) => log::error!("Reconnecting panel: {error:#}"),
                }
            }
        }
    }

    #[cfg(feature = "remote-simulator")]
    pub fn hide_match(&mut self) {
        for (_, tile) in self.tree.tiles.iter_mut() {
            if let egui_tiles::Tile::Pane(SelectablePanel::SimulatorPanel(panel)) = tile {
                panel.on_hidden();
            }
        }
    }

    #[cfg(feature = "remote-simulator")]
    pub fn detach_match(&mut self) {
        for (_, tile) in self.tree.tiles.iter_mut() {
            if let egui_tiles::Tile::Pane(SelectablePanel::SimulatorPanel(panel)) = tile {
                panel.detach();
            }
        }
    }

    /// Only explicit attachment brings up the viewer. Restoring a saved panel
    /// without an attachment must leave it idle.
    #[cfg(feature = "remote-simulator")]
    pub fn show_match(&mut self, backend: &Arc<RobotBackend>, context: &Context) {
        let existing = self.tree.tiles.iter().find_map(|(id, tile)| {
            matches!(
                tile,
                egui_tiles::Tile::Pane(SelectablePanel::SimulatorPanel(_))
            )
            .then_some(*id)
        });
        if let Some(id) = existing {
            self.tree.make_active(|tile, _| tile == id);
            self.focused = Some(id);
            self.tab_to_reveal = Some(id);
        } else if let Some(root) = self.tree.root {
            let tabs = if matches!(
                self.tree.tiles.get(root),
                Some(egui_tiles::Tile::Container(egui_tiles::Container::Tabs(_)))
            ) {
                root
            } else {
                let tabs = self.tree.tiles.insert_tab_tile(vec![root]);
                self.tree.root = Some(tabs);
                tabs
            };
            let preset = include_str!("../../presets/Simulator.json");
            let result = persistence::LoadedLayout::parse(preset).and_then(|preset| {
                self.insert_layout(tabs, preset, "Simulator".into(), backend, context)
            });
            if let Err(error) = result {
                self.preset_ui.error = Some(format!("Opening simulator preset failed. {error:#}"));
            }
        }
        self.activate(context);
    }

    pub fn dialog_open(&self) -> bool {
        self.preset_ui.dialog_open()
    }

    pub fn dialogs(&mut self, context: &Context) {
        self.preset_ui.dialogs(context);
    }

    pub fn activate(&mut self, context: &Context) {
        eframe::egui::Popup::close_all(context);
        self.repair_focus(context);
        if let Some(focused) = self.focused {
            focus::request_pane_focus(context, self.tree.id(), focused);
        }
    }

    pub fn ui(&mut self, ui: &mut Ui, backend: &Arc<RobotBackend>) {
        let mut behavior = LayoutBehavior {
            tree_id: self.tree.id(),
            root: self.tree.root,
            names: &mut self.names,
            preset_ui: &mut self.preset_ui,
            backend,
            egui_context: ui.ctx().clone(),
            focused: &mut self.focused,
            tab_to_reveal: &mut self.tab_to_reveal,
            selector_to_open: &mut self.selector_to_open,
            focus_dirty: &mut self.focus_dirty,
            dropped: false,
            requests: Vec::new(),
        };
        self.tree.ui(&mut behavior, ui);
        #[cfg(feature = "remote-simulator")]
        {
            let active = self.tree.active_tiles();
            for (id, tile) in self.tree.tiles.iter_mut() {
                if !active.contains(id)
                    && let egui_tiles::Tile::Pane(SelectablePanel::SimulatorPanel(panel)) = tile
                {
                    panel.on_hidden();
                }
            }
        }
        let dragging_tile = self.tree.dragged_id(ui.ctx()).is_some();
        if behavior.dropped {
            self.tree.gc(&mut behavior);
        }
        let dropped = behavior.dropped;
        let requests = behavior.requests;
        if dropped {
            // A drop can empty a container after Tree::ui's initial cleanup.
            self.simplify();
        }

        for request in requests {
            self.apply_request(request, backend, ui.ctx());
            ui.ctx().request_repaint();
        }
        self.names
            .retain(|id, _| self.tree.tiles.get(*id).is_some());
        if self.tree.root.is_none() {
            self.reset(backend, ui.ctx());
        }
        if self.focus_dirty && !dragging_tile {
            self.focus_dirty = false;
            let previous_focus = self.focused;
            self.repair_focus(ui.ctx());
            if self.focused != previous_focus {
                ui.request_repaint();
            }
        }
        if self.selector_to_open.is_some_and(|target| {
            !matches!(self.tree.tiles.get(target), Some(egui_tiles::Tile::Pane(_)))
        }) {
            self.selector_to_open = self.focused;
            ui.request_repaint();
        }
    }
}
