//! Driver modes, shared by the peripheral drivers.

pub(crate) mod sealed {
    pub trait SealedMode {}
}

/// Driver mode: [`Blocking`] or [`Async`].
#[allow(private_bounds)]
pub trait Mode: sealed::SealedMode {}

/// Blocking driver: busy-waits on the controller.
pub struct Blocking;
/// Async driver: waits on the controller's interrupt. Async drivers can also
/// do blocking transfers.
pub struct Async;

impl sealed::SealedMode for Blocking {}
impl sealed::SealedMode for Async {}
impl Mode for Blocking {}
impl Mode for Async {}
