# AGENTS.md — Root (ifr-ros2)

Multi-workspace ROS2 Foxy monorepo for DreamTeam robot competition code.

## Workspace Map

| Workspace | Role | Build entry | Build tool |
|-----------|------|-------------|------------|
| `ws-cv/src` | Game-agnostic CV base libs | `cd ws-cv/src && ./build.bash` | `tools/builder.py` |
| `ws-rm/src` | RoboMaster (manual + sentry) | `cd ws-rm/src && ./build.bash [--aim\|--sentry]` | `tools/builder.py` |
| `ws-rc/src` | RoboCon 2024 (inactive) | `cd ws-rc/src && ./build.bash` | `tools/builder.py` |
| `ws-sentry-lib/src` | Third-party sentry deps | `cd ws-sentry-lib/src && ./build.bash` | **Raw colcon** (not builder.py) |
| `ws-zed/src` | ZED camera SDK wrapper | `cd ws-zed/src && ./build.bash` | `tools/builder.py` |
| `deploy` | Deployment tools (submodule, legacy) | — | — |
| `ws-buff/src` | **Deprecated**; ignore | — | — |
| `old_rm_buff/` | **Deprecated**; ignore | — | — |

All `ws-*/src` and `deploy` are **Git submodules** with relative URLs.

## Prerequisites

- ROS2 Foxy (`/opt/ros/foxy/setup.bash`)
- GCC 14 (`gcc-14` / `g++-14`)
- CMake 3.31.6 at custom path (`/mnt/d4a55102-58d6-412e-8145-76200a791aac/yuanlu.li/pkg/cmake-3.31.6/...`)
- Python `colorama` (`pip3 install colorama`)

## Before You Build

```bash
source source.bash        # chains ROS2 + all ws-*/install/local_setup.bash in order:
                          # ws-sentry-lib → ws-zed → ws-cv → ws-rc → ws-rm
source source.bash --quiet
```
Missing `install/local_setup.bash` are silently skipped (first build).

## Build System

**Do not run raw `colcon build`** directly. Use `./build.bash` wrappers.

Builder enforces: custom CMake, GCC 14, Release `-O3 -flto={workers} -march=native`, Debug `-O0 -g -DDEBUG=1`, `--symlink-install`, `--cmake-export-compile-commands`.

```bash
./build.bash --clear           # rm build/, install/, log/
./build.bash --DEBUG           # debug build
./build.bash --workers 8       # default 16
./build.bash --pSelect pkg1,pkg2
./build.bash --pSkip   pkg1,pkg2
./build.bash --pStart pkg_name
./build.bash --pEnd   pkg_name
./build.bash --test            # colcon test + test-result --verbose
./build.bash --graph           # pkg-topo-graph.png
```

## Cross-Workspace Dependencies

Rebuild upstream → downstream when interfaces change:
1. `ws-cv/src` (`ifr_interface`, `ifr_common`, ...)
2. `ws-rm/src` or `ws-rc/src`

**Gotcha:** `ifr_common` depends on `rm_referee_interface` (from `ws-rm`), creating a circular workspace ref. Both workspaces must be sourced together.

## Tooling

| Script | Purpose |
|--------|---------|
| `tools/builder.py` | Unified colcon wrapper |
| `tools/init.py` | Apt deps (`tools/data/aptpkgs.list`), git origin switch, submodule pull |
| `tools/task.py` | systemd service manager for `tasks/*.service` |
| `tools/log_head.bash` | Timestamp markers for log files |
| `tools/timekeeper.bash` | Persist/restore system time across reboots |
| `task.bash` | Shortcut to `tools/task.py` (passes args) |
| `init.bash` | Shortcut to `tools/init.py` (no args) |
| `port.bash` | udev rules `0666` for `ttyUSB*`, `ttyTHS*`, `ttyACM*` |
| `records/convert.bash` | ROS2 bag `.db3` → `.mcap` |

## Runtime / Deploy

- `tasks/*.service` — systemd auto-start units.
- Services get prefixed `ifr-auto-` (e.g., `ifr-auto-ros2-rm-aim`).
- Service templates use `{{ROOT_DIR}}` and `{{SRV_NAME}}` replaced by `task.py`.
- `ROS_LOCALHOST_ONLY=1` hardcoded in all ROS2 services.
- `task.bash` supports comma-separated non-interactive args.
- `uploads/tmp/` — large runtime temp; do not commit.

## VSCode

- Terminal profile `bash-ros2` auto-runs `source source.bash`.
- `editor.formatOnSave: false`, Python formatter `autopep8` (max-line-length 120).
- Single `.vscode/` at repo root serves all workspaces.

## Git Conventions

- See `.ai-commit-prompt` for commit message conventions.
- Prefixes: `$feat(...)`, `$refactor(...)`, `$chore(...)`, etc.
- `.gitmodules` uses relative URLs; `init.py` origin-switch only applies at root level (recursive commented out).
- **Gotcha:** `ws-rc/src` in `.gitmodules` but `.git/config` shows `ws-rc24/src` (legacy rename). Use `git submodule update --init ws-rc/src`.

## Rules for Agents

- Do **not** modify `ws-buff/` or `old_rm_buff/`.
- Do **not** commit submodule version bumps unless explicitly asked.
- When changing interface messages (`ifr_interface`, `rm_interface`, `rm_referee_interface`), rebuild downstream workspaces before testing.
- No CI/pre-commit hooks.
- Prefer `tasks/` + `task.bash` over legacy `deploy/systemd/*.bash` scripts.
