# aliengo-excitation

Records joint position, velocity and torque of excitation runs (`chirp`, `step_thigh_calf`, `step_hip`) on a hung-up
Unitree Aliengo for PACE ([pace-mjlab](../pace-mjlab)). An FTXUI TUI, run over ssh on the robot, drives
`unitree_legged_sdk` low-level control at 500 Hz.

## Run

```sh
sudo ./aliengo_excitation        # on the robot (the SDK needs root for real-time priority and locked memory)
./aliengo_excitation --fake      # simulated robot, to try the TUI anywhere
```

Options: `--config config/excitations.toml`, `--hotkeys config/tui.toml`, `--write-default-config PATH`.

A run ramps to the first pose, waits for every joint to settle, excites for `duration`, holds, damps, frees the legs
and saves `data/<excitation>_<YYYYmmdd_HHMMSS>.csv` with a `.toml` sidecar. An abort (hotkey, limit, speed, torque,
comm loss, quit, ssh hangup) damps and frees the legs; its rows so far go to `data/.partial/<stem>.aborted.csv`, the
reason in `<stem>.aborted.toml`, never into `data/`.

While a run records, its rows are streamed to `data/.partial/<stem>.csv.part` (synced every 0.1 s). If the program
dies (the SDK's `PowerProtect` calls `exit()` when it trips, a crash, `kill -9`, power loss) that file stays, and the
TUI lists it at the next start; an `exit()` also restores the terminal and names the reason. Files written under
`sudo` belong to the invoking user.

Target = center + amplitude · signal(t), t = k · 0.002 s, with `chirp` / `steps` from pace-mjlab's `excitation.py`.

## Data

CSV: `time`, `wall_time`, then `dof_pos/`, `des_dof_pos/`, `dof_vel/`, `tau_est/<joint>` in pace-mjlab's (and the
SDK's) joint order. Row k holds the state read on tick k and the target sent on it, as pace-sim2real's data
collection (position before `env.step`, target of that step). The sidecar holds `excitation`, `joint_order`, `kp`,
`kd`, `imu_rpy` (IMU roll, pitch, yaw [rad] at the run start, mean of the last second before it) and the config.
Read with pace-mjlab's `fit.py --data <file>.csv`; its loader also reads `.csv.part` files.

## Build

The robot's own compiler is too old for C++20, so build on a laptop with [pixi](https://pixi.sh) (cross-compiler in
`pixi.toml`), plus the lcm and boost headers and `qemu-user-static` on the host:

```sh
just build-arm64   # build-arm64/: arm64 binary (glibc >= 2.17, libstdc++ built in), tests run in qemu
just deploy        # build-arm64, then rsync binary + SDK library + config/ to aliengo-tx2:aliengo_excitation/
just deploy unitree@192.168.123.12 excitation   # other host / directory
just build         # native build in build/ (-DALIENGO_WITH_SDK=OFF without lcm: --fake only)
```

`deploy` keeps files in `config/` that are newer on the robot. FTXUI, toml++ and doctest are fetched by CMake.
