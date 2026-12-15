# Vendored: riscv-tests (subset)

- Upstream: https://github.com/riscv-software-src/riscv-tests
- Commit: `3df703cd52d5f0d8224e3c50bf03c6cb70efff98` (2026-10-19)
- License: BSD-3-Clause, see `LICENSE` (unchanged from upstream).

Copied unmodified: `isa/rv64ui/*.S`, `isa/rv64um/*.S`, `isa/macros/scalar/test_macros.h`, and,
for the PRIV=1 hart (ADR 0018, 0019), `isa/rv64ua`, `isa/rv64uc`, `isa/rv64uf`, `isa/rv64ud`,
`isa/rv64si`, `isa/rv64mi` (`*.S`) and the upstream environment `env/`
(https://github.com/riscv/riscv-test-env, the submodule commit
`6de71edb142be36319e380ce782c3d1830c65d68`: `encoding.h`, `p/`, `v/`, its `LICENSE`).

Two environments are used: Vortex-V's own CSR-free one in `verif/conformance/rvtest_env/`
(rv64ui/rv64um on the M-mode cores, `test_conformance.py`), and the upstream `env/p` and
`env/v` (every suite on the PRIV=1 hart, `test_conformance_priv.py`). `env/v` includes
`<string.h>`, `<stdio.h>` and `<ctype.h>`; the bare-metal CI toolchain has no libc, so
`verif/conformance/rvtest_env_v/` supplies minimal headers (declarations only; the functions
are upstream's `env/v/string.c`).

Vendored rather than fetched so CI never depends on the network and the exact test
sources are pinned and reviewable. Updating them is a reviewed change: bump the
commit above and re-copy.
