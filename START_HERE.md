# ODrive M0 offline PSO research copy

Extract the entire folder on your Ubuntu/Linux research computer. Run the commands from the extracted folder.

## Python environment

Use the lab's compatible Python environment if it is already set up. For a fresh environment, use Python 3.10 or newer with venv support. The desktop GUI also requires Python Tk. With access to the Python package index, install the dependencies as follows.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install 'odrive==0.5.1' numpy matplotlib
.venv/bin/python -m pso.pso_m0 --help
```

The project targets an ODrive 0.5.1-compatible interface. To open the desktop GUI from the extracted folder, run `.venv/bin/python -m ui`.

## Offline analysis

Copy your recorded M0 CSVs to a `logs` folder here, or use the recordings folder where they already live. Use the configuration and saved baseline gains that match the recorded setup. This package contains the synthetic workbook example. Measured trials come from the lab.

```bash
.venv/bin/python -m pso.pso_m0 velocity
.venv/bin/python -m pso.pso_m0 torque
.venv/bin/python -m pso.pso_m0 velocity --logs-dir "/path/to/recordings"
```

These analysis commands read the CSVs without commanding motor motion. Start with Velocity. See the M0 gain tuning section in README.md for reference capture, model qualification and supervised validation.

Open the technical guide in `docs` for equations and flow diagrams. The workbook in that folder provides a blank results format and a worked Velocity example.
