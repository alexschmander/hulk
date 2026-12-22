#[macro_export]
macro_rules! impl_selectable_panel {
    ($($(#[$attr:meta])* $name:ident),* $(,)?) => {
        #[allow(clippy::large_enum_variant)]
        pub enum SelectablePanel {
            $(
                $(#[$attr])*
                $name(Box<$name>),
            )*
        }

        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub enum PanelKind {
            $(
                $(#[$attr])*
                $name,
            )*
        }

        impl PanelKind {
            pub fn from_storage_id(storage_id: &str) -> color_eyre::Result<Self> {
                match storage_id {
                    $(
                        $(#[$attr])*
                        <$name as $crate::panel::Panel>::STORAGE_ID => Ok(Self::$name),
                    )*
                    _ => color_eyre::eyre::bail!("unknown panel storage id: {storage_id}"),
                }
            }

            pub const fn display_name(self) -> &'static str {
                match self {
                    $(
                        $(#[$attr])*
                        Self::$name => <$name as $crate::panel::Panel>::DISPLAY_NAME,
                    )*
                }
            }

            pub const fn icon(self) -> &'static str {
                match self {
                    $(
                        $(#[$attr])*
                        Self::$name => <$name as $crate::panel::Panel>::ICON,
                    )*
                }
            }

            pub const fn full_bleed(self) -> bool {
                match self {
                    $(
                        $(#[$attr])*
                        Self::$name => <$name as $crate::panel::Panel>::FULL_BLEED,
                    )*
                }
            }

            pub fn label(self) -> String {
                format!("{}  {}", self.icon(), self.display_name())
            }

            pub fn create(
                self,
                context: $crate::panel::PanelCreationContext<'_>,
            ) -> SelectablePanel {
                match self {
                    $(
                        $(#[$attr])*
                        Self::$name => SelectablePanel::$name(
                            Box::new(<$name as $crate::panel::Panel>::new(context))
                        ),
                    )*
                }
            }

            pub fn registered() -> &'static [Self] {
                const PANELS: &[PanelKind] = &[
                    $(
                        $(#[$attr])*
                        PanelKind::$name,
                    )*
                ];
                PANELS
            }
        }

        impl SelectablePanel {
            pub fn toggle_pause(&mut self) {
                match self {
                    $( $(#[$attr])* Self::$name(panel) => <$name as $crate::panel::Panel>::toggle_pause(panel),)*
                }
            }

            pub fn focus_topic(&mut self) {
                match self {
                    $( $(#[$attr])* Self::$name(panel) => <$name as $crate::panel::Panel>::focus_topic(panel),)*
                }
            }

            pub fn new(context: $crate::panel::PanelCreationContext<'_>) -> color_eyre::Result<Self> {
                let saved: $crate::panel::SavedPanel = serde_json::from_value(
                    context
                        .value
                        .cloned()
                        .ok_or_else(|| color_eyre::eyre::eyre!("missing saved panel state"))?,
                )?;
                let kind = PanelKind::from_storage_id(&saved.kind)?;
                Ok(kind.create($crate::panel::PanelCreationContext {
                    backend: context.backend,
                    value: Some(&saved.state),
                    egui_context: context.egui_context,
                }))
            }

            pub fn kind(&self) -> PanelKind {
                match self {
                    $(
                        $(#[$attr])*
                        Self::$name(_) => PanelKind::$name,
                    )*
                }
            }

            pub fn save(&self) -> serde_json::Value {
                let saved = match self {
                    $(
                        $(#[$attr])*
                        Self::$name(panel) => $crate::panel::SavedPanel {
                            kind: <$name as $crate::panel::Panel>::STORAGE_ID.to_string(),
                            state: <$name as $crate::panel::Panel>::save(panel),
                        },
                    )*
                };
                serde_json::to_value(saved).expect("saved panel should serialize")
            }
        }

        impl SelectablePanel {
            pub fn header_ui(
                &mut self,
                ui: &mut eframe::egui::Ui,
                context: $crate::panel::PanelUiContext<'_>,
            ) {
                match self {
                    $(
                        $(#[$attr])*
                        SelectablePanel::$name(panel) => {
                            <$name as $crate::panel::Panel>::header_ui(panel, ui, context)
                        },
                    )*
                }
            }

            pub fn ui(
                &mut self,
                ui: &mut eframe::egui::Ui,
                context: $crate::panel::PanelUiContext<'_>,
            ) {
                match self {
                    $(
                        $(#[$attr])*
                        SelectablePanel::$name(panel) => {
                            <$name as $crate::panel::Panel>::ui(panel, ui, context)
                        },
                    )*
                }
            }
        }
    };
}
