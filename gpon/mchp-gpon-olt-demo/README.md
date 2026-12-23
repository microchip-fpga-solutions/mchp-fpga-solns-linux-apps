# Multi-ONU GPON OLT Demo

mchp-gpon-olt-demo is an interactive command-line application to demonstrate Microchip's GPON OLT MAC Solution.

Microchip's GPON OLT MAC Solution consists of Microchip's GPON OLT MAC IP, [GPONOLTMAC driver](https://github.com/microchip-fpga-solutions/linux4polarfire/tree/linux-6.18-mchp%2Bfpga%2B2026.04/drivers/net/pon/microchip/gponoltmac) and the [GPONOLTMAC SDK](https://github.com/microchip-fpga-solutions/mchp-fpga-solns-linux-prebuilts/tree/master/pon/gpon/sdk). The demo application uses the services of GPON-SDK, which provides an easy-to-use userspace interface for the underlying GPON OLT MAC driver driver in the kernel. The driver acts as a bridge between the Microchip's GPON OLT MAC IP and the SDK.

mchp-gpon-olt-demo brings up a GPON OLT port and subsequently discovers, activates and manages up to 8 ONUs. Each ONU occupies one "slot" (1..N, N set by --numslots).


## 1. Pre-Requisites for Compiling the Application

The Application supports compiling either on a Host machine (containing same build environment as Linux WIC image generation: [BUILD INSTRUCTIONS](https://github.com/microchip-fpga-solutions/meta-mchp-fpga-solns#build-instructions)) or on the target device itself.

Before initiating the build process, following steps need to be performed:

1. Copy all the libs from [GPONOLTMAC SDK LIBS](https://github.com/microchip-fpga-solutions/mchp-fpga-solns-linux-prebuilts/tree/master/pon/gpon/sdk/libs), into one directory, on the  file system (of Host machine or target device).

2. Similarly, copy the coresponding API Headers from [GPONOLTMAC SDK HEADERS](https://github.com/microchip-fpga-solutions/mchp-fpga-solns-linux-prebuilts/tree/master/pon/gpon/sdk/include), into another directory.


### Compiling on Target Device

Run the following build command from the top level gpon demo application directory (where Makefile is located):

```
make LIBDIR=<dir with the .so files> INCDIR=<dir with the headers>
```

Example: with the libraries in `/opt/gpon/lib` and the headers in `/opt/gpon/include`:

```
make LIBDIR=/opt/gpon/lib INCDIR=/opt/gpon/include
```

The generated binary will be written to `./build/mchp-gpon-olt-demo`.

### Compiling on Host Build Machine

Cross build for the target:

```
make CROSS_COMPILE=riscv64-mchp-linux- \
     LIBDIR=<target libs dir> INCDIR=<headers dir>
```

### Build options

Following options are available for passing on the make command line:

```
LIBDIR=<dir>            directory with the libmchp-gponoltmac-*.so files
INCDIR=<dir>            directory with the headers
O=<dir>                 output directory (default ./build)
CC=<compiler>           compiler to use
CROSS_COMPILE=<prefix>  cross compiler prefix, e.g. riscv64-mchp-linux-
CFLAGS="..."            compiler flags (default -g -O0)
make clean              remove the output directory
```

## 2. Running the demo application

### Verify Driver is loaded and atleast one port is available

The command below lists of Microchip GPONOLTMAC driver is available and
its assosiated devices
```
ls /sys/module/microchip_gponoltmac/drivers/platform:microchip-gpon
```

Example: A single GPON device port "40000000.gpon" and assosiated driver microchip-gpon
```
ls /sys/module/microchip_gponoltmac/drivers/platform:microchip-gpon
40000000.gpon  bind           module         uevent         unbind
```


### Preparing software environment

The demo expects the GPON port to be available and the SDK libs to be found by the dynamic loader. Hence, the libs' path need to be included in `LD_LIBRARY_PATH`:

```
export LD_LIBRARY_PATH=<dir with the .so files>:$LD_LIBRARY_PATH
```

Example: with the libraries in `/opt/gpon/lib`:

```
export LD_LIBRARY_PATH=/opt/gpon/lib:$LD_LIBRARY_PATH
```

For more information on the libs, refer to [GPONSDK README](https://github.com/microchip-fpga-solutions/mchp-fpga-solns-linux-prebuilts/blob/master/pon/gpon/sdk/README.md).


### Launching the demo

The demo can run by default, without additional options:

```
./mchp-gpon-olt-demo [options]
```

Options:

```
--numslots N          number of ONU slots, 1..8 (default 8)
--ploam-log=FILE      write PLOAM trace to FILE (default: console)
--omci-log=FILE       write OMCI trace to FILE (default: console)
```

Example:

```
./mchp-gpon-olt-demo --numslots 4 \
    --ploam-log=/tmp/ploam.log --omci-log=/tmp/omci.log
```

When the demo starts, it prints the port and the available commands, then shows the `gpon>` prompt. From there one needs to type one command per line. Below is a walkthrough on what a typical session would look like and what each step does.

### A typical session, step by step

1. **Start the program.** Run `./mchp-gpon-olt-demo` (with `LD_LIBRARY_PATH` set as shown above). The program opens the GPON port and prints a short banner followed by the `gpon>` prompt. Nothing has happened to any ONU yet — the OLT port is simply up and listening.

2. **Discover an ONU — `discover`.** An ONU is the small box installed at the customer's premises; when you run `discover` the OLT looks on the fibre for an ONU that is not yet activated, resets its MIB, waits for it to settle, and then assigns it the next free slot (1..N). The demo also reads the ONU's equipment ID during this step, so by the time the command finishes you have a new ONU sitting in a slot, ready to use. You can discover more than one ONU at a time with `discover <n>`, and you can control the password check with `--ignore-password` or `--password=<10 chars>` (see the command reference below for details).

3. **See what is connected — `displayonus`.** This simply prints a table of every slot that is currently in use: the ONU ID, its serial number, its datapath alloc-ID/GEM port, its distance-related RTD/EQD values, its current state (for example ACTIVE), and the bandwidth it has been given. Run this any time you want a quick snapshot of what is discovered.

4. **Check what the ONU is — `identity <n>`.** This asks the ONU (slot `n`) for its version, equipment ID and model name over OMCI. It is useful to confirm you are talking to the device you expect before you configure it further.

5. **Give the ONU some bandwidth — `setbandwidth <n> <value>`.** Each ONU needs a bandwidth allocation on the datapath before it is genuinely useful. This command sets that allocation for the ONU in slot `n`, up to a maximum of 100 Mbps. You can write the value in a few different ways, for example `10M`, `10Mbps` or `10000000bps`.

6. **Confirm the bandwidth — `bandwidth <n>`.** This simply reads back the current datapath bandwidth of the ONU in slot `n`, in bits per second, so you can confirm the `setbandwidth` step worked as expected.

7. **Check traffic/health counters — `stats <n>`.** This shows the PLOAM and OMCI message counters for the ONU in slot `n`. It is the easiest way to tell whether the OLT and the ONU are actually exchanging messages, or whether something is stuck.

8. **Reboot an ONU if needed — `reboot <n>`.** This sends an OMCI reboot request to the ONU in slot `n`, waits for its response, and then deactivates it. Use this if an ONU is misbehaving and you want it to restart from a clean state; afterwards you will need to `discover` it again.

9. **Free a slot without rebooting — `deactivate <n>`.** This sends a PLOAM Deactivate to the ONU in slot `n` and frees that slot so it can be reused by a later `discover`, without a full reboot of the ONU.

10. **Finish up — `quit` (or `exit`).** This deactivates every ONU that is currently discovered and then exits the program. Always use this (or `deactivate`) to cleanly release ONUs rather than killing the process, so the ONUs are left in a known state.

Other commands such as `omcc`, `aes`, `map`, `mibupload` and `version` are useful for inspecting specific details along the way; they are described individually in the command reference below and do not need to be run in any particular order.


## 3. Commands reference

Type one command per line at the `gpon>` prompt.

### `discover [n] [--ignore-password | --password=<10 chars>]`

Discover up to n ONUs, one after another. n defaults to 1 and can be from 1 to the --numslots value. Each ONU takes the next free slot.

After the ONU's MIB is reset and the settle wait, its equipment ID is read:

- HSGQ-X410DW or 1K14B: the known-ONU path (fixed VEIP configuration).
- any other ID, or an ID that cannot be read: the generic path (MIB upload and generated VEIP configuration).

- `--ignore-password`  skip the PLOAM password verify for these ONUs.
- `--password=STR`     verify with STR instead of the default password.
                       STR must be exactly 10 characters. Quotes around
                       STR are removed, so `--password="abcdef1234"` works.
                       Spaces cannot be used in STR.
- `--ignore-password` and `--password` cannot be used together.

Options can be given in any order:

```
discover 2
discover 2 --ignore-password
discover --password=abcdef1234 3
```

Sample output (`discover 1`, known equipment ID):

| Console line |
|---|
| `[main ] slot 1 : discovering ONU 1 of 1 (alloc_id=401, gem_id=2, omci_gem=124)` |
| `[ploam] slot 1 : thread started` |
| `[ploam] slot 1 : setting UOH params` |
| `[ploam] slot 1 : setting EBL params` |
| `[ploam] slot 1 : serial no : 4d 43 48 50 01 02 03 04` |
| `[ploam] slot 1 : onu id : 21` |
| `[ploam] slot 1 : rtd : 1234 bits and 5361.979167 ns` |
| `[ploam] slot 1 : ONU in operation state` |
| `[ploam] slot 1 : Password verified` |
| `[ploam] slot 1 : Assigning OMCI GEM Port ID = 124` |
| `[ploam] slot 1 : activation complete, notified omci thread` |
| `[omci ] slot 1 : ONU activated (onu_id=21) – starting OMCI pipeline` |
| `[omci ] slot 1 : equipment ID "HSGQ-X410DW" -> known ONU` |
| `[main ] slot 1 : omci pipeline OK` |
| `[dg   ] slot 1 : Dying_Gasp handler armed for onu_id=21` |
| `[main ] discover: 1 of 1 requested ONU(s) fully activated, 0 PLOAM-only (no OMCI/datapath)` |

### `displayonus`

List all slots with ONU ID, serial number, datapath alloc-ID and GEM port, RTD and EQD, state and configured bandwidth.

Sample output:

| slot | onu_id | serial | dp_alloc_id | dp_gem_id | omci_gem_id | rtd_bits | eqd_bits | state | omci | bw_bps |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 21 | 4d43485001020304 | 401 | 2 | 124 | 1234 | 98 | ACTIVE(OMCI) | up | 100000000 |
| 2 | - | - | - | - | - | - | - | FREE | - | - |

### `stats <n>`

Show PLOAM and OMCI message counters for the ONU in slot n.

Sample output

PLOAM tx, downstream to ONU 21:

| id | message | count |
|---|---|---|
| 0x01 | US overhead | 0 |
| 0x03 | Assign ONU-ID | 0 |
| 0x04 | Ranging time | 3 |
| 0x05 | Deactivate ONU | 0 |
| 0x06 | Disable serial number | 0 |
| 0x08 | Encrypted port-ID | 0 |
| 0x09 | Request password | 1 |
| 0x0a | Assign alloc-ID | 3 |
| 0x0b | No message | 0 |
| 0x0c | Popup | 0 |
| 0x0d | Request key | 0 |
| 0x0e | Config port-ID | 3 |
| 0x0f | Config PEE | 0 |
| 0x10 | Config CPL | 0 |
| 0x11 | Config PST | 0 |
| 0x12 | Config BER interval | 0 |
| 0x13 | Key switching time | 0 |
| 0x14 | Extended burst length | 0 |

PLOAM rx, upstream from ONU 21:

| id | message | count |
|---|---|---|
| 0x01 | Serial number | 1 |
| 0x02 | Password | 3 |
| 0x03 | Dying gasp | 0 |
| 0x04 | No message | 0 |
| 0x05 | Encryption key | 0 |
| 0x06 | PEE | 0 |
| 0x07 | PST | 0 |
| 0x08 | REI | 0 |
| 0x09 | Acknowledge | 6 |

Acknowledge (0x09) by the downstream message it acknowledges:

| id | message | count |
|---|---|---|
| 0x01 | US overhead | 0 |
| 0x03 | Assign ONU-ID | 0 |
| 0x04 | Ranging time | 0 |
| 0x05 | Deactivate ONU | 0 |
| 0x06 | Disable serial number | 0 |
| 0x08 | Encrypted port-ID | 0 |
| 0x09 | Request password | 0 |
| 0x0a | Assign alloc-ID | 3 |
| 0x0b | No message | 0 |
| 0x0c | Popup | 0 |
| 0x0d | Request key | 0 |
| 0x0e | Config port-ID | 3 |
| 0x0f | Config PEE | 0 |
| 0x10 | Config CPL | 0 |
| 0x11 | Config PST | 0 |
| 0x12 | Config BER interval | 0 |
| 0x13 | Key switching time | 0 |
| 0x14 | Extended burst length | 0 |

OMCI counters, ONU 21 (message type):

| mt | name | tx | rx |
|---|---|---|---|
| 4 | create | 14 | 14 |
| 5 | create complete | 0 | 0 |
| 6 | delete | 0 | 0 |
| 7 | delete complete | 0 | 0 |
| 8 | set | 3 | 3 |
| 9 | get | 1 | 1 |
| 10 | get complete | 0 | 0 |
| 11 | get all alarms | 0 | 0 |
| 12 | get all alarms next | 0 | 0 |
| 13 | mib upload | 0 | 0 |
| 14 | mib upload next | 0 | 0 |
| 15 | mib reset | 1 | 1 |
| 16 | alarm notification | - | 2 |
| 17 | attribute value change | - | 83 |
| 18 | test | 0 | 0 |
| 19 | start sw download | 0 | 0 |
| 20 | download section | 0 | 0 |
| 21 | end sw download | 0 | 0 |
| 22 | activate sw | 0 | 0 |
| 23 | commit sw | 0 | 0 |
| 24 | synchronize time | 0 | 0 |
| 25 | reboot | 0 | 0 |
| 26 | get next | 0 | 0 |
| 27 | test result | 0 | 0 |
| 28 | get current data | 0 | 0 |
| 29 | set table | 0 | 0 |

### `version`

Show the SDK versions: kernel driver, libmchp-gponoltmac-ploam, libmchp-gponolatmac-omci and libmchp-gponoltmac-dba.

Sample output:

| Module | Version | Build |
|---|---|---|
| kernel | 0.0.0 | Dec 18 2026 06:15:54 |
| libploam | 0.0.0 | Dec 18 2026 06:15:52 |
| libomci | 0.0.0 | Dec 18 2026 06:15:52 |
| libdba | 0.0.0 | Dec 18 2026 06:15:52 |

### `reboot <n>`

Send an OMCI reboot to the ONU in slot n. Wait for the reboot response, then deactivate the ONU.

Sample output:

| Console line |
|---|
| `[reboot] slot 1 : OMCI reboot, waiting for Reboot Response` |
| `[reboot] slot 1 : ONU acknowledged reboot, deactivating` |
| `[main ] slot 1 : deactivating ONU onu_id=21 (state=ACTIVE(OMCI))` |
| `[main ] slot 1 : deassign datapath gem_id 2 (alloc_id 401)` |
| `[main ] slot 1 : is now free` |

### `bandwidth <n>`

Show the datapath bandwidth of the ONU in slot n, in bits per second.

Sample output:

| Field | Value |
|---|---|
| datapath DBA profile id | 3 |
| fixed bandwidth | 12500000 bytes/s |
| bits per second | 100000000 bps |
| megabits per second | 100.000 Mbps |

### `setbandwidth <n> <value>`

Set the datapath bandwidth of the ONU in slot n. The maximum is 100 Mbps. Accepted values:

```
100000, 100000bps, 1000K, 1Kbps, 1M, 1Mbps
```

Sample output (`setbandwidth 1 100M`):

| Console line |
|---|
| `[bw   ] slot 1 : setting bandwidth to 100000000 bps (12500000 bytes/s)` |
| `[bw   ] slot 1 : bandwidth updated OK` |

### `omcc <n>`

Read the OMCC version of the ONU in slot n (OMCI Get).

Sample output:

| Field | Value |
|---|---|
| OMCC version | 180 (0xb4) |

### `identity <n>`

Show the ONU version, equipment ID and model name (OMCI Get).

Sample output:

| Field | Value |
|---|---|
| ONU-G version | "V1.2.3......" |
| ONU equipment ID | "HSGQ-X410DW........." |
| ONU model name | "GPON-ONT-410..........." |

### `aes <n>`

Check whether the ONU in slot n supports AES-128 encryption (SecurityCapability).

Sample output:

| Field | Value |
|---|---|
| SecurityCapability | 1 (AES-128 payload encryption supported) |
| SecurityMode | 1 (AES-128 algorithm) |
| AES-128 encryption | SUPPORTED |

### `map`

Show the ONU, alloc-ID and GEM-ID mapping table.

Sample output:

| ONU | ALLOC | GEM |
|---|---|---|
| 21 | 401 | 2,124(omci) |
| 22 | 402 | 3,125(omci) |

### `mibupload <n>`

Upload the MIB of the ONU in slot n into application memory.

Sample output:

| Console line |
|---|
| `[mib] stored 87 of 87 entries` |

### `deactivate <n>`

Deactivate the ONU in local slot n (1..N). Sends a PLOAM Deactivate to the ONU and frees the slot so it can be reused by a subsequent `discover`.

Sample output:

| Console line |
|---|
| `[main ] slot 1 : deactivating ONU onu_id=21 (state=ACTIVE(OMCI))` |
| `[main ] slot 1 : deassign datapath gem_id 2 (alloc_id 401)` |
| `[main ] slot 1 : deassign OMCI gem_id 124 (onu_id 21)` |
| `[main ] slot 1 : deassign datapath alloc_id 401 (onu_id 21)` |
| `[main ] slot 1 : stopping DBA mgmt for onu_id=21` |
| `[main ] slot 1 : deactivate onu_id=21` |
| `[main ] slot 1 : is now free` |

### `help`

Show the command list.

### `quit` (or `exit`)

Deactivate all ONUs and exit.

Sample output (one ONU active in slot 1):

| Console line |
|---|
| `[main ] Deactivating any remaining ONUs before exit` |
| `[main ] slot 1 : deactivating ONU onu_id=21 (state=ACTIVE(OMCI))` |
| `[main ] slot 1 : deassign datapath gem_id 2 (alloc_id 401)` |
| `[main ] slot 1 : is now free` |


## 4. Examples of Commands Usage

```
gpon> discover 2 --password=abcdef1234
gpon> displayonus
gpon> identity 1
gpon> setbandwidth 1 10M
gpon> bandwidth 1
gpon> stats 1
gpon> reboot 2
gpon> quit
```


## 5. Troubleshooting

- "No ports detected": the GPON port is not present. Check that the port is available to the system.
- "discover: password ... must be exactly 10": the --password value has the wrong length. The PLOAM password field is fixed at 10 characters.
- "discover --ignore-password and --password are mutually exclusive": remove one of the two options.
- "No free ONU slot": all slots are in use. Use displayonus to see them, then deactivate or quit.
- OMCI commands return "no response": the ONU did not answer within the timeout. Check the fibre and that the ONU is in the ACTIVE state in displayonus.
