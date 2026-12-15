pub use forge_core::KernelDiagnostic;
pub(crate) type Forecast<T> = std::result::Result<T, KernelDiagnostic>;
