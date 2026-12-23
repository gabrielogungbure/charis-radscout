# Contributing to Charis RadScout

## Development workflow

- Start from `main` and make a focused feature or fix branch.
- Keep each change within the active milestone, with a stated objective and exit criteria.
- Review changes and run the relevant checks before merging. Do not merge known failures or add unverified claims.
- Use clear commit messages describing one engineering change. Preserve history and do not rewrite public branch history.
- Keep the archived prototype branch unchanged; refer to its commit when reusing code, and verify that code against the current acceptance gate.

## Engineering standards

- Python: readable names, PEP 8 style, type hints for public pure functions where practical, deterministic unit tests.
- ROS 2: explicit message types, dependencies in manifests, remappable interfaces, documented parameters, units and frame conventions.
- Robot descriptions: explicit joint limits, masses, inertia and collision geometry; validate before spawning.
- Record package, simulator and OS versions with test results.
- No secrets, site maps, employer-owned assets or real radiation data in this repository. Keep build outputs and logs out of commits unless deliberately included as sanitised evidence.
- Simulation only. Do not add a physical actuator interface or claim operational nuclear suitability.

## Acceptance

For every feature, state what tests passed, what remains untested and how to reproduce the tests. Discuss changes to milestone scope in issues or pull requests. See [verification](docs/VERIFICATION.md) and [roadmap](docs/ROADMAP.md).
