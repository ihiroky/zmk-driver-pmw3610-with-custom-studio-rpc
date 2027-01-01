# zmk-driver-pmw3610-with-custom-studio-rpc

![ZMK Version](https://img.shields.io/badge/ZMK-master-blue)
[![Test](https://github.com/cormoran/zmk-module-template/actions/workflows/zmk-module.yml/badge.svg?branch=main)](https://github.com/cormoran/zmk-module-template/actions/workflows/zmk-module.yml) [![Devcontainer](https://github.com/cormoran/zmk-module-template/actions/workflows/devcontainer.yml/badge.svg?branch=main)](https://github.com/cormoran/zmk-module-template/actions/workflows/devcontainer.yml)

ROKIBO's fork of the PMW3610 optical sensor driver for ZMK. A dedicated
sensor workqueue serializes motion reads, setting writes, and read-only
diagnostics. The system workqueue remains available for key scanning.

Use the `cormoran,pmw3610` devicetree compatible with this module. Replace
any other module that provides the same compatible.

The `cormoran__pmw3610` Studio subsystem exposes `GetInfo`,
`ReadDiagnostics`, and `ReadRegister`. Bind `&studio_unlock` in your keymap
when Studio locking is enabled. Older clients can still send frame capture,
streaming, and raw register write requests, which receive an error.

See the [upstream design notes](https://github.com/cormoran/zmk-driver-pmw3610-with-custom-studio-rpc/blob/main/DESIGN.md)
for the original design.

## More Info

For more info on modules, you can read through through the [Zephyr modules page](https://docs.zephyrproject.org/3.5.0/develop/modules.html) and [ZMK's page on using modules](https://zmk.dev/docs/features/modules). [Zephyr's west manifest page](https://docs.zephyrproject.org/3.5.0/develop/west/manifest.html#west-manifests) may also be of use.

## Module User Guide

1. Add dependency to your `config/west.yml`. Note: this module requires a patched ZMK with custom Studio RPC support.

   ```yml
   manifest:
     remotes:
       - name: ihiroky
         url-base: https://github.com/ihiroky
       - name: cormoran
         url-base: https://github.com/cormoran
     projects:
       - name: zmk-driver-pmw3610-with-custom-studio-rpc
         remote: ihiroky
         revision: main
         import: true
       - name: zmk
         remote: cormoran
         revision: main+custom-studio-protocol
         import:
           file: app/west.yml
   ```

2. Add the sensor to your board/shield overlay (see
   `tests/zmk-config/snippets/pmw3610-trackball/pmw3610-trackball.overlay` for
   a full example) and enable the driver in your `config/<shield>.conf`:

   Leave `disable-burst-read` unset (the default) unless your SPI bus has no
   NCS/`cs-gpios` under the controller's control -- burst read needs chip
   select held low across the whole multi-byte motion-burst transfer, so it
   only needs disabling on wiring that can't do that. This module's own test
   config builds and validates both: `pmw3610-trackball` (burst read ON,
   recommended) and `pmw3610-trackball-no-burst` (OFF) under
   `tests/zmk-config/snippets/`.

   ```conf
   CONFIG_PMW3610=y
   CONFIG_INPUT=y
   CONFIG_ZMK_POINTING=y

   # Optionally enable custom Studio RPC (sensor info/diagnostics/raw
   # register reads)
   CONFIG_ZMK_STUDIO=y
   CONFIG_ZMK_PMW3610_STUDIO_RPC=y

   # Optionally enable runtime settings (requires zmk-feature-custom-settings;
   # see its README for adding it to west.yml)
   CONFIG_ZMK_CUSTOM_SETTINGS=y
   CONFIG_ZMK_CUSTOM_SETTINGS_STUDIO_RPC=y
   CONFIG_ZMK_PMW3610_CUSTOM_SETTINGS=y

   # Studio RPC buffers for diagnostics and custom settings.
   CONFIG_ZMK_STUDIO_RPC_TX_BUF_SIZE=256
   CONFIG_ZMK_STUDIO_RPC_RX_BUF_SIZE=128
   ```

3. Explore the protocol / firmware handler / web UI:
   - `proto/cormoran/pmw3610/pmw3610.proto` — message types
   - `src/studio/pmw3610_handler.c` — firmware RPC handler
   - `src/settings/pmw3610_settings.c` — runtime settings integration
   - `web/src/App.tsx` — web UI

### Runtime sensor settings

Enable `CONFIG_ZMK_PMW3610_CUSTOM_SETTINGS` to change these settings in
Studio. Each sensor has its own `cormoran__pmw3610/<name>@<settings-id>` keys:

| Name | Range | Default |
| --- | --- | --- |
| `cpi` | 200 – 3200 | `cpi` devicetree property (600) |
| `report_interval_min_ms` | 0 – 1000 | `CONFIG_PMW3610_REPORT_INTERVAL_MIN` |
| `run_downshift_ms` | 32 – 8160 | `CONFIG_PMW3610_RUN_DOWNSHIFT_TIME_MS` |
| `rest1_downshift_ms` | 16 – 4080 × default `rest1_sample_ms` | `CONFIG_PMW3610_REST1_DOWNSHIFT_TIME_MS` |
| `rest2_downshift_ms` | 128 – 32640 × default `rest2_sample_ms` | `CONFIG_PMW3610_REST2_DOWNSHIFT_TIME_MS` |
| `rest1_sample_ms` | 10 – 2550 | `CONFIG_PMW3610_REST1_SAMPLE_TIME_MS` |
| `rest2_sample_ms` | 10 – 2550 | `CONFIG_PMW3610_REST2_SAMPLE_TIME_MS` |
| `rest3_sample_ms` | 10 – 2550 | `CONFIG_PMW3610_REST3_SAMPLE_TIME_MS` |
| `force_awake` | on / off | `force-awake` devicetree property (off) |

The sensor's real `rest1`/`rest2` downshift limits follow the current sample
time. A value outside them is clamped, and `GetInfo` reports the value in use.

Use Kconfig and devicetree for axis orientation and the other sensor options.

Clients can change these settings with one request instead of writing each one
through the custom settings RPC:

- `GetSettings` returns the stored values, the defaults and a `revision`.
- `Apply` stores all of the given settings or none of them, and returns the new
  state. It rejects a downshift time that does not fit the sample time.
- `Discard` drops changes that another client did not save.

They are available if `GetInfoResponse.api_version` is 1 or later. Success means
that the half with the sensor stored the values. The sensor uses them shortly
after, or when it wakes up.

### Keeping the sensor in RUN mode

The sensor saves power by leaving RUN mode when the ball stops, which can
delay the next movement. Two options, both off by default, hold it in RUN mode:

- `force_awake` holds it while the keyboard is active, that is, until
  `CONFIG_ZMK_IDLE_TIMEOUT` (30 seconds by default) after the last key press,
  key release or ball movement. This uses noticeably more battery.
- `CONFIG_PMW3610_RUN_HOLD_USB=y` holds it while the controller has USB power,
  even when the keyboard is idle. ZMK does not enter deep sleep on USB power.

On a split keyboard, both use the key events and USB power of the half with the
sensor. A split peripheral does not see key presses on the other half.
The driver releases RUN mode before deep sleep, which can delay it by about a
second.

Sensor I/O runs on its own workqueue. If you use immediate logging
(`CONFIG_LOG_MODE_IMMEDIATE`) or synchronous input mode, increase
`CONFIG_PMW3610_WORKQUEUE_STACK_SIZE` (1536 bytes by default).

### Split keyboards / multiple sensors (`source`, `CONFIG_ZMK_PMW3610_SPLIT_RPC_RELAY`)

**Multiple PMW3610 devices in one firmware image** (e.g. two sensors on the
same half) already work with no extra configuration: each devicetree
instance gets its own settings and its own
entry in `GetInfo`'s `devices` list (`device_index`/`settings_id`).

**Reaching a sensor on a split keyboard's *peripheral* half** additionally
requires `CONFIG_ZMK_PMW3610_SPLIT_RPC_RELAY=y` on **both** halves (depends
on ZMK's `CONFIG_ZMK_SPLIT_RELAY_EVENT`) plus, since the largest relayed
message needs more room than the framework's 128-byte default,
`CONFIG_ZMK_SPLIT_RELAY_EVENT_DATA_LEN=240`. Every request
(`GetInfo`, `ReadDiagnostics`, or `ReadRegister`) has a `source` field: `0` (the default)
targets local devices, `1` the first peripheral. Since relaying is
inherently asynchronous, a relayed request's RPC call returns immediately
with a `DeferredResponse{request_id}`; the real answer arrives later as a
`PeripheralResponse{source, request_id, response}` Studio notification.
If that peripheral is not connected, the call returns
`ERROR_CODE_PERIPHERAL_UNAVAILABLE` and nothing is sent. Wait for an answer
before sending the next request, as a peripheral only holds one.

```jsonc
// GetInfo targeting the first split peripheral's own devices
{ "getInfo": { "source": 1 } }
// -> { "deferred": { "requestId": 7 } }   // immediate
// ... later, as a notification:
// { "peripheralResponse": { "source": 1, "requestId": 7,
//     "response": { "getInfo": { "devices": [ ... ] } } } }
```

The transport broadcasts a request to all connected peripherals. Each
response carries its originating `source` and `request_id`.

**Listing every PMW3610 across the whole keyboard**: there is no API to ask
ZMK's split transport "which peripherals are currently connected" (nothing
this module could hook into anyway), so `GetInfo` instead accepts the
sentinel `source = 0xFFFFFFFF`: it answers with this device's own local
devices synchronously (exactly like `source: 0`), and — if relaying is
enabled — the *same* request is broadcast to every connected peripheral,
each answering independently as its own `PeripheralResponse` (carrying
`GetInfoResponse.relay_request_id` so the caller can correlate them). The
web UI's Sensor card has a "Scan All Sources" button that does exactly
this, collecting peripheral answers for ~2s and listing a row per source.

```jsonc
// List every PMW3610 across the whole keyboard
{ "getInfo": { "source": 4294967295 } }
// -> { "getInfo": { "devices": [ ... local ... ], "relayRequestId": 3 } }  // immediate
// ... then zero or more notifications, one per connected peripheral:
// { "peripheralResponse": { "source": 1, "requestId": 3,
//     "response": { "getInfo": { "devices": [ ... ] } } } }
```

This has been build-tested (both roles compile, see
`tests/zmk-config/build.yaml`'s `pmw3610_split_*` artifacts) and the
peripheral-side request execution (including rejected capture and malformed requests) has a native_sim self-test
(`tests/split_peripheral`), but **not yet validated against real split
hardware** — no split-capable board pair was available while developing
this feature. The central-side broadcast dispatch additionally has a
self-test (`CONFIG_ZMK_PMW3610_SPLIT_RPC_RELAY_TEST` on the
`pmw3610_split_central` build), but only compile/link-verified: it needs
ZMK's real BLE split transport, which native_sim cannot provide without a
working Bluetooth stack.

### Web UI

The inherited web UI documents the upstream module in [web/README.md](./web/README.md).
Use its sensor information, diagnostic readings, and settings controls with this
fork. Frame Viewer requests return an error.

### Publishing Web UI

**GitHub Pages**: Merge a pull request into `main+custom-studio-protocol` to deploy to `https://<account>.github.io/<repo>/`.

**Cloudflare Workers (PR previews)**: Configure `CLOUDFLARE_API_TOKEN` and `CLOUDFLARE_ACCOUNT_ID` secrets.

## Module Development Guide

### Setup for running test

#### Option0: Dev container (recommended)

Open this repository in VS Code with the [Dev Containers extension](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers). The container automatically initializes the west workspace using the isolated layout.

#### Option1: west workspace directory layout

Set west topdir as parent of repository root and download dependencies under `../`.
This layout is useful to reduce disk usage by sharing dependencies with other zephyr modules.
The build result is located in `../build`.

```bash
mkdir west-workspace
cd west-workspace # this directory becomes west workspace root (topdir)
git clone <this repository>
# rm -r .west # if exists to reset workspace
west init -l . --mf west/west-test-workspace.yml
west update --narrow
west zephyr-export
```

#### Option2: isolated directory layout

Set west topdir as repository root and download dependencies under `./dependencies`.
This layout is useful if you don't want to share dependencies to other zephyr modules.
Dev container and github actions uses this layout.
The build result is located in `./build`.

```bash
git clone <this repository>
cd <cloned directory>
west init -l west --mf west-test-isolated.yml
west update --narrow
west zephyr-export
```

### Pre-commit

Every commit need to pass pre-commit verification. The verification contains formatting code and running tests.

```
pip install pre-commit
pre-commit install

# Run pre-commit manually
pre-commit run --all-files
# Run for git staged files
pre-commit run
```

### Running Test

```bash
# Run unit test + build test and verify the results
python3 -m unittest
# Run build test directly
west zmk-build tests/zmk-config
# Run unit test directly
west zmk-test tests -m .
# Run web tests
cd web && npm test
```

### Hardware-free Renode test (simulated PMW3610)

`tests/renode/` boots the firmware in the [Renode](https://renode.io/)
emulator against a **simulated PMW3610 sensor** and drives the driver end to
end — the power-up/self-test handshake and motion reporting — with no J-Link
and no real trackball. This complements the native_sim unit tests (which
can't exercise the SPI register protocol or the motion IRQ) and the build
tests (which only prove the image links).

The sensor model is a small C# SPI peripheral, `tests/renode/platforms/PMW3610.cs`,
that answers the driver's register protocol (product id `0x3E`, the
OBSERVATION self-test nibble, `MOTION_BURST` reports) and drives the motion
IRQ line. `tests/renode/platforms/xiao_pmw3610.repl` wires it onto SPIM0 with
the same chip-select and IRQ pins the test snippet's devicetree uses.
(`NRF52840_GPIO_WithLatch.cs` there fills in the GPIO `LATCH` register that
Renode's stock model omits, which the nRF level-sensitive interrupt path
needs.)

```bash
# Build the emulation-only image (see tests/zmk-config/build-renode.yaml)
west zmk-build tests/zmk-config \
  --build-yaml tests/zmk-config/build-renode.yaml

# Boot it against the simulated sensor and run the driver tests. Renode is
# downloaded automatically on first use (portable tarball, cached under
# ~/.renode). --skip-smoke: the generic smoke test uses a sensor-less
# platform, so run only this module's sensor tests.
west zmk-renode-test tests/renode \
  --elf build/renode/zephyr/zmk.elf --skip-smoke
```

> If you build from a west-workspace layout (Option 1 above) where a parent
> directory carries its own `zephyr/module.yml`, add
> `--extra-module-auto-discovery zmk-config current` to the `zmk-build`
> command so it does not pick up that unrelated module.

CI runs this automatically in the `Renode PMW3610 Test` job.

### Hardware-free split-relay test (host ↔ peripheral PMW3610)

`tests/renode/pmw3610_usb_wired_split_relay_renode_test.py` proves the split
event relay end to end with **no hardware**: a Studio host reads the split
**peripheral**'s PMW3610 through the relay. It boots two real nRF52840 images on
one Renode session:

```
host ──USB(Studio)──▶ CENTRAL ──wired split (relay)──▶ PERIPHERAL (simulated PMW3610)
```

The host issues `GetInfo(source = PMW3610_SOURCE_ALL)` over the central's
emulated USB CDC; the central relays it to the peripheral over the
[`zmk,wired-split`](https://zmk.dev/docs/development/hardware-integration/wired-split)
link (using ZMK's relay-event transport), the peripheral's driver answers
against the simulated sensor, and the central forwards the answer back to the
host as a `PeripheralResponse` notification. The test asserts the host receives
the peripheral's real `DeviceInfo` — product id `0x3E`, `ready`.

This is the `usb`×`wired` combination: a wired split whose central still speaks
Studio, over USB (which consumes no UARTE, leaving `uart1` for the split link).
The two halves are the `pmw3610_usb_wired_split_{left,right}` shields, built with
`tests/zmk-config/build-usb-split.yaml`.

```bash
west zmk-build tests/zmk-config --build-yaml tests/zmk-config/build-usb-split.yaml -af usb-wired-central
west zmk-build tests/zmk-config --build-yaml tests/zmk-config/build-usb-split.yaml -af usb-wired-peripheral

# Boots both halves + drives the relay round-trip (needs a wired-split-capable
# zmk-west-commands; run only this module's tests with --skip-smoke).
west zmk-renode-test --mode wired-split \
  --elf build/usb-wired-central/zephyr/zmk.elf \
  --peripheral-elf build/usb-wired-peripheral/zephyr/zmk.elf \
  tests/renode --skip-smoke
```

> The central shield sets `CONFIG_ZMK_STUDIO_LOCKING=n`: a headless Renode run
> has no physical unlock key, and Studio otherwise rejects every RPC with
> `UNLOCK_REQUIRED` before it can dispatch the relay.

CI runs this automatically in the `Renode PMW3610 wired-split relay test` job.

### Sync changes from template

Run `Actions > Sync Changes in Template > Run workflow` to get the latest template changes as a pull request.

If the template contains changes in `.github/workflows/*`, register a GitHub personal access token as `GH_TOKEN` repository secret (`repo` + `workflow` scopes).

### Coding agent on actions

Actions for github copilot and claude are available.

- Mention `@copilot`
- Setup `ANTHROPIC_API_KEY` secret and mention `@claude`
  - Or fix [claude.yml](./github/workflows/claude.yml) to use `CLAUDE_CODE_OAUTH_TOKEN`
