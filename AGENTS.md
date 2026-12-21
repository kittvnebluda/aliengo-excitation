# AGENTS.md

## Development Workflow

```sh
# 1. Make changes.

# 2. Build and run the tests (native, laptop).
just build && ./build/tests
./build/tests -tc="<test case name>"   # a single doctest case

# 3. Check that the robot binary still cross-compiles and its tests pass under qemu.
just build-arm64

# 4. Format before committing.
just fmt
```

- `just build` uses the cached `ALIENGO_WITH_SDK` in `build/`; on a machine without lcm configure with
  `-DALIENGO_WITH_SDK=OFF` (`--fake` only).
- The robot's compiler is too old for C++20: never build on the robot, deploy with `just deploy`.
- Never run the binary without `--fake` unless asked: it drives the real robot.

Do not commit code that fails to build, has warnings (`-Wall -Wextra`) or fails the tests.

## Commits

- Line length limit is 120 columns. This applies to code and comments (`.clang-format`).
- Headers go in `include/`, sources in `src/`. Code that needs neither the SDK nor FTXUI goes in `excitation_core`,
  so the tests can use it.
- Tests (doctest, `tests/`):
  - Use plain `TEST_CASE`s and `SUBCASE`s; no fixture classes.
  - Favor targeted, efficient tests over exhaustive edge-case coverage.
  - Prefer running individual test cases rather than the full suite to improve iteration speed.

Follow **Conventional Commits** (`type(scope): subject`).

- **Types:** `feat`, `fix`, `chore`, `docs`, `refactor`, `style`, `build`
- **Scopes:** Area name (e.g., `tui`, `controller`, `recorder`, `config`, `cmake`)

**Rules:**

1. **Atomic commits:** One logical change per commit; build/pass tests before committing.
2. **Isolate changes:** Separate mechanical edits (format/rename) and `docs`/`chore` from behavioral `feat`/`fix`.
3. **Selective staging:** Always stage specific files (`git add <file>` or `-p`); never `git add -A`.
4. **On-demand only:** Only commit when explicitly asked; never bundle extra unrequested edits.
