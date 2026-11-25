# M0 Position recorder firmware

This patch targets the upstream ODrive v3.x tag `fw-v0.5.1`
(`7831d795235e5ef8535e4b46621a0721b458ec8f`). The board in this workspace
reports unversioned firmware. Confirm its manufacturer, firmware source,
and board variant before preparing any hardware deployment.

## Prepare a reference build

From the root of a clean upstream tag checkout, apply the patch and copy
the buffer header. Set `KENNY_REPO` to the Kenny checkout.

```sh
git apply "$KENNY_REPO/firmware/odrive-fw-v0.5.1-position-recorder.patch"
cp "$KENNY_REPO/firmware/position_recorder.hpp" Firmware/MotorControl/
```

Follow the upstream build procedure for the verified board variant and
check the link map. The buffer needs 72,000 bytes of ordinary RAM and
replaces the upstream single-channel debug oscilloscope to fit. Use
the vendor's equivalent integration points for a different firmware
tree. The recorder clock follows M0 current-measurement interrupts. The
M0 control thread saves the encoder and q-axis current fields together
after the update for a selected tick. A skipped selected tick terminates
the capture and sets the missed flag. The reported current registers
can retain their last value while idle. The idle check validates
transport and timestamps. Validate startup and shutdown continuity on
the bench before relying on the recorder for PSO. USB reads the frozen buffer.

## Check the capture

Once compatible firmware is installed, run the read-only capability probe
from Kenny with both axes idle.

```sh
.venv/bin/python -m pso.position_recorder --probe
```

The v1 protocol uses an unsigned 32-bit device tick. USB arm and freeze
return clock anchors. Encoder count and both float32 currents are read
back as three 32-bit words per frame. Kenny rejects incomplete, overflowed,
or poorly aligned captures. Position PSO still requires passing holdouts.
