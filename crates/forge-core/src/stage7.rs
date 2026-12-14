//! Stage 7 contracts: call validate() at input boundaries before allocation,
//! compilation, scene mutation, or interpreting observations as evidence.
mod physics;
mod report;
mod shader;
mod sync;
use crate::{ForgeError, Result};
pub use physics::*;
pub use report::*;
pub use shader::*;
pub use sync::*;

fn unit(x: f32) -> bool {
    (0.0..=1.0).contains(&x)
}
fn check(ok: bool, message: &str) -> Result<()> {
    if ok {
        Ok(())
    } else {
        Err(ForgeError(message.to_owned()))
    }
}
#[cfg(test)]
mod tests;
