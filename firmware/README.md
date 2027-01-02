# Commutator Controller Firmware

Firmware for the RP2040-based Open Ephys Commutator Controller.

The controller drives the motor in multiple commutator models designed and
produced by Open Ephys. All of these models use the same firmware. The details
that differ between them, such as the part number and gear ratio, are stored
separately in the [device configuration](#device-configuration).

> [!IMPORTANT]
> The motor cannot be enabled until the device configuration has been written.
> Firmware older than 0.2.0 does not use it, so **writing the configuration is a
> required step when updating from an older version**. Later updates keep it.

## Loading

Get `commutator.uf2` from the [releases
page](https://github.com/open-ephys/commutator-controller/releases) or from a
[build](#building). For a new controller, or when updating from firmware older
than 0.2.0, also create the [device configuration](#device-configuration). Then
load the files using one of the two methods below. Neither requires opening the
enclosure.

### Using picotool

This method can be automated and verifies what it writes. It requires
[picotool](https://github.com/raspberrypi/picotool/releases) and, on Windows, a
[driver](#windows-driver).

1. Connect the controller over USB and start its bootloader:

   ```
   picotool reboot -f -u
   ```

2. Wait about two seconds for the computer to detect the bootloader, then load
   the firmware:

   ```
   picotool load -v commutator.uf2
   ```

3. If the device configuration is needed, load it:

   ```
   picotool load -v config.json -t bin -o 0x101FF000
   ```

4. Start the firmware:

   ```
   picotool reboot
   ```

5. [Check the result](#checking-the-result).

#### Windows driver

On Windows, picotool needs the WinUSB driver to communicate with the bootloader.
Install it once on each computer:

1. Start the bootloader with `picotool reboot -f -u`.
2. Open [Zadig](https://zadig.akeo.ie) and select `Options > List All Devices`.
3. Select `RP2 Boot (Interface 1)`, choose `WinUSB`, and install the driver. Do
   not change the driver of any other device or interface.

### Copying files

This method does not require any software or drivers.

1. Connect the controller over USB and press its reset button twice in quick
   succession. A drive named `RPI-RP2` appears.
2. Copy `commutator.uf2` to the drive. The controller restarts by itself and the
   drive disappears.
3. If the device configuration is needed, press the reset button twice again and
   copy [`config.uf2`](#converting-to-uf2) to the drive.
4. [Check the result](#checking-the-result).

Firmware from the Revision G release and earlier does not respond to a double
press of the reset button. If the drive does not appear, open the controller's
serial port at 1200 baud, which also starts the bootloader.

### Checking the result

Send `{"print": true}` over the controller's serial port and check the reported
`firmware`, `part_number`, `board_rev`, and `gear_ratio`. An `error` of 64 means
that the gear ratio is missing or invalid.

## Device configuration

The device configuration is a text file containing a JSON object:

```json
{"part_number": "OEPS-7758", "board_rev": "J", "gear_ratio": 2.0}
```

| Field | Meaning |
|---|---|
| `part_number` | Part number of the complete commutator, up to 31 characters |
| `board_rev` | Revision of the controller PCB, up to 7 characters |
| `gear_ratio` | Motor turns per commutator turn, as a number without quotes |

The gear ratio can be up to 100. Use a negative value if the motor and the
commutator turn in opposite directions. It cannot be zero.

Save the file as `config.json`, in plain ASCII or in UTF-8 without a byte order
mark. It must be smaller than 4 KiB.

The configuration is stored in the 4 KiB flash sector at `0x101FF000`, which
firmware images never include. Erasing the whole flash removes it.

### Converting to UF2

Loading the configuration by [copying files](#copying-files) requires a UF2
file. Use picotool to create it. The controller does not need to be connected,
and no driver is needed:

```
picotool uf2 convert config.json -t bin config.uf2 -o 0x101FF000 --family rp2040
```

## Serial commands

Commands are JSON objects sent over the USB serial port, for example
`{"enable": true}`. A message ends at its first `}`, so sending one message per
line works, but values cannot contain braces.

| Command | Value | Action |
|---|---|---|
| `enable` | `true` or `false` | Energize or release the motor |
| `led` | `true` or `false` | Turn the indicator LED on or off |
| `position` | Number | Turn to a position |
| `reference` | Number | Assign a position to the present target, without moving |
| `turn` | Number | Move the target by a number of turns |
| `print` | Any except `null` | Send a report |

Positions and turns are turns of the commutator. A message can have several
commands, which run in the order `enable`, `led`, `reference`, `turn`,
`position`, `print`.

### Position

`position` is the total number of turns, for example `12.345`. It is not limited
to one turn and never wraps. Because each value is absolute, a message that is
lost has no effect once the next one arrives. `turn` adds to the same target.

The controller has no reference after it starts, after the motor is enabled or
disabled, and after the turn buttons are used. The first `position` that is then
accepted becomes the reference: it is assigned to the present target and causes
no motion. Host software whose own count restarts while the controller keeps
running should send `reference` first.

While a turn button is held, and until the motor has stopped after its release,
`position`, `reference`, and `turn` are rejected.

### Replies

A message with an `id`, which can be a number or a string, gets a reply:

```
{"id": 7, "position": 12.345}
{"id":7,"accepted":true,"error":0}
```

`accepted` is true if every command in the message was accepted. It does not mean
that the motion has finished. When a message without an `id` causes an error, the
controller sends a report that includes the error.

`error` is the sum of these values:

| Value | Meaning |
|---|---|
| 1 | The motor is not enabled |
| 2 | The message is too long |
| 4 | The message is not valid JSON, has no known command, or has a value of the wrong type |
| 8 | A position or number of turns is not a number |
| 16 | The buttons are in use |
| 32 | The supply is not ready |
| 64 | The gear ratio is missing or invalid |
| 128 | A position is infinite or out of range |

### Report

Besides the device configuration and the state of the controller, the report
contains:

| Field | Meaning |
|---|---|
| `protocol` | Version of the serial commands |
| `position` | Present position, from the steps sent to the motor |
| `target` | Position that the motor is turning to |
| `referenced` | False if the next `position` will become the reference |
| `position_lost` | True if the motor has been without power since the last `reference` |

The rotor can move when the motor is switched off or on, including when the
supply fails or the controller restarts. `position_lost` records this until the
host sends `reference`.

## Building

1. Run `git submodule update --init --recursive` to download the submodules.
2. Follow the [Pico Getting Started
   Guide](https://pip-assets.raspberrypi.com/categories/610-raspberry-pi-pico/documents/RP-008276-DS-2-getting-started-with-pico.pdf)
   to install the Pico SDK 2.1.0 and build the firmware.

The result is `build/commutator.uf2`. If the build reports that the firmware
could overlap the device configuration, delete the `build` directory and
configure again.

## Testing

The tests of motion and message handling run on the development computer and
need a C++ compiler for it, but not the Pico SDK:

```
cmake -S test -B build/test
cmake --build build/test --config Release
ctest --test-dir build/test -C Release --output-on-failure
```

## Version

The version comes from git: CMake runs
`git describe --tags --match "fw-v*" --dirty` when it configures the build.

- A build of a tagged commit, for example `fw-v0.2.0`, gets version `0.2.0`.
- A later commit gets git's suffix, for example `0.2.0-3-gabc1234`, and
  `-dirty` when there are uncommitted changes.
- A commit with no `fw-v` tag in its history gets `0.0.0` and the commit, for
  example `0.0.0-gabc1234`.
- Without git, for example from a zip download, the version is
  `0.0.0-unknown`.

CMake configures again by itself after a commit or a checkout, but not after a
new tag or a change to the working tree.

## Releases

To release the firmware, push an annotated `fw-vMAJOR.MINOR.PATCH` tag. Its
message becomes the release notes:

```
git tag -a fw-v0.2.0 -m "Release notes"
git push origin fw-v0.2.0
```

The [firmware release workflow](../.github/workflows/firmware-release.yml) then
builds the firmware and creates a release with `commutator.uf2` attached.
