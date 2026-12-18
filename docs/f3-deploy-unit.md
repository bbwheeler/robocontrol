# F3 — systemd unit example + wfb-ng docs correction

Spec: `basetation` repo `docs/troubleshooting.md` (branch `docs/link-troubleshooting`),
"Planned repository fixes" F3, defects D2/D4.

## Changes

1. `scripts/systemd/robocontrol.service` — example unit:
   - `WorkingDirectory=/etc/robocontrol`: `config::File::with_name("config")`
     resolves `config.toml` relative to the process CWD; there is no built-in
     /etc lookup and no CLI option, so the unit pins the directory and the
     README documents copying `config.toml` to `/etc/robocontrol/`.
   - `Environment=RUST_LOG=info` (env_logger default is `error`).
   - `Restart=on-failure`, `RestartSec=3s`.
   - `SupplementaryGroups=i2c` for `/dev/i2c-1` access (README step 3).
   - Default `KillSignal`/`KillMode` kept: SIGTERM → clean shutdown →
     `Output::drop` writes neutral (README "Clean shutdown").
   - `After=network.target`, `Wants=network.target`, `WantedBy=multi-user.target`.
   - Header comments carry install steps.
2. `src/main.rs` — inline test asserting the unit carries the required
   directives (guards drift, same spirit as `shipped_config_is_valid`).
3. `README.md`:
   - WFB-NG section: drone-side `[drone_mavlink]` peer must be
     `connect://127.0.0.1:14550`, not the upstream `listen://0.0.0.0:14560`
     default; reference `wheeli-ng` repo `configs/wifibroadcast-drone.cfg`
     (repo, not branch) and cross-link `basetation` `docs/troubleshooting.md`.
   - New "Deployment (systemd)" section with install steps.
   - Limitations bullet "No systemd unit is shipped" replaced.
4. `DESIGN.md` — "Not built" list: systemd unit no longer missing.
5. `AGENTS.md` — note the scripts/systemd example unit.

## Verification

`cargo test`, `cargo clippy --all-targets -- -D warnings`, `cargo fmt --check`,
`cargo build --release`.