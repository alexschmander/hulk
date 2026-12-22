//! Raw UDP fan-out for the unchanged production message nodes.

#[derive(Clone, Copy)]
pub(crate) struct Ports {
    pub state: u16,
    pub returns: u16,
    pub team: u16,
}
