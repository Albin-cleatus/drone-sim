# Contributing

This project is a reference for offline telemetry analysis and ArduPilot software-in-the-loop simulation. Reproducible defect reports, focused fixes, independent reproduction and documentation improvements are welcome.

## Verification

Use Python 3.11 or 3.12, preferably in an isolated environment. From the repository root:

```sh
# Offline checks use the Python standard library; simulator use has additional documented dependencies.
python -m unittest discover -s tests -v
python tools/summarize_telemetry.py logs/verify_loiter.csv
bash -n tools/start_sitl.sh tools/provision_ardupilot.sh
```

Open a focused issue or pull request with the affected revision, expected and actual behavior, exact reproduction steps, tool/dependency versions and actual test results. Add a regression case for behavioral fixes. Do not commit credentials, private data or generated local build artifacts. Submit only material you have permission to contribute under the [MIT License](LICENSE).

Simulation and offline recorded traces only. Do not use as a real-aircraft controller. Do not claim live SITL mission validation from the offline tests.

The primary maintainer is [Albin Cleatus](https://github.com/Albin-cleatus). Changes receive best-effort review; commercial support is not provided. See [maintenance scope](ROADMAP.md).
