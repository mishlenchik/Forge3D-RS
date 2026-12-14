# Contributing

Keep each change focused. Explain the visible behavior or contract it changes. For a bug, include a small redistributable fixture and a regression test. Check [crate responsibilities](PLAN.md) before changing a shared type.

```sh
cargo fmt --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

Report ignored tests separately. For graphics changes include before/after views with the same camera, adapter and backend. For an exported GLB include its Khronos validation result. Do not commit build products, local paths, credentials or private assets.

Contribute only work you may distribute under [MIT OR Apache-2.0](LICENSE). Document third-party provenance and license exceptions in [NOTICE](NOTICE). Handle vulnerabilities [privately](SECURITY.md).
