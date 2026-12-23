# Verification and validation plan

## Evidence rules

- A green foundation workflow means repository/documentation checks passed, not robot validation.
- Unit, package build, model import, runtime integration and locomotion tests are distinct gates.
- Actual simulation evidence must identify commit, Ubuntu/ROS/Gazebo versions, robot/world configuration, exact command, numeric result, log or screenshot, and pass/fail.
- Never suppress failed checks to achieve green CI. Record the failure, fix the cause, rerun and preserve the original evidence.
- Human observation complements telemetry for standing and locomotion. Do not equate commanded velocity with measured motion.
- All tests are simulation-only. Do not use project commands against physical equipment.

## Foundation acceptance

1. README, MIT licence and project charter present.
2. Architecture, environment baseline, roadmap and verification instructions present.
3. Internal relative Markdown links resolve.
4. Foundation CI passes on the default branch.
5. Earlier implementation remains accessible at the archive branch.
6. No ROS/Gazebo functionality claimed on the foundation baseline.

Run the checks:

```bash
python3 -m unittest discover -s tests -v
```

Foundation tests require only Python's standard library.

## Later verification

For each milestone, define unit cases, an integration procedure, expected results and a failure handling procedure before implementing changes. Use the acceptance criteria in the [roadmap](ROADMAP.md) to decide whether the next milestone can begin. Add ROS and Gazebo CI only after validating the minimal model and dependencies.

## Test record template

| Field | Record |
|---|---|
| Test ID and milestone | |
| Date / operator | |
| Commit and environment | |
| Configuration / input | |
| Procedure | |
| Expected result and tolerance | |
| Observed result | |
| Evidence link | |
| Pass / fail / blocked | |
| Corrective action and retest | |
