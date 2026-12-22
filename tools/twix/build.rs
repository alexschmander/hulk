#[cfg(not(feature = "simulator"))]
fn main() {}

#[cfg(feature = "simulator")]
include!("../simulator/build.rs");
