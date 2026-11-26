# ODrive Bench (Hall)

## Install

On Ubuntu, run these commands from the `odrive_test-hall` directory.

```bash
sudo apt update
sudo apt install python3-venv python3-tk libusb-1.0-0
python3 -m venv .venv
.venv/bin/python -m pip install 'odrive==0.5.1.post0' numpy matplotlib
```

For USB access on a fresh setup, install the included udev rule, then reconnect the ODrive.

```bash
sudo install -m 644 91-odrive.rules /etc/udev/rules.d/91-odrive.rules
sudo udevadm control --reload-rules
```

## Launch the GUI

Run the GUI from the `odrive_test-hall` directory.

```bash
.venv/bin/python -m ui
```

If you already have the dependencies in the main worktree's virtual environment,
run `../odrive_test/.venv/bin/python -m ui` from the Hall worktree.
