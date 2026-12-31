# Contributing to FOC Actuator Bench

Thank you for helping improve FOC Actuator Bench.

## Contributor License Agreement

**All contributions are governed by the [Island Machines Contributor License Agreement (CLA)](CLA.md).** By opening a pull request or submitting changes to this repository, you confirm that you have read and agree to [CLA.md](CLA.md), including Island Machines' right to distribute and dual-license contributions under both open-source ([AGPL-3.0-only](LICENSE)) and [commercial](COMMERCIAL-LICENSE.md) terms.

## Submitting Changes

1. Make focused changes with tests covering new behavior or bug fixes.
2. Run the test suite locally before opening a pull request:
   ```sh
   python -m pytest
   ```
3. Note whether hardware changes were verified on a physical controller or in `--sim` mode.
