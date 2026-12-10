# mchp-gpon-olt-demo - Multi-ONU GPON OLT demo

mchp-gpon-olt-demo is an interactive command-line program that brings up a
GPON OLT port and discovers, activates and manages up to 8 ONUs. Each ONU
occupies one "slot" (1..N, N set by --numslots).


## 1. Pre-Requisites for Compiling the Application

The Application supports compiling either on a Host build machine (containing same build environment as Linux WIC image generation) or on the target device itself.

- The Following SDK shared libraries from URL , in one directory:
  - `libmchp-gponoltmac-ploam.so`
  - `libmchp-gponoltmac-dba.so`
  - `libmchp-gponoltmac-omci.so`

Place all the lbraries in a directory on local file system

- The Following public headers from URL , in one directory:
  - `microchip-gponoltmac-api.h`
  - `microchip-gponoltmac-omci_me.h`
  - `microchip-gponoltmac-omci_msg.h`
  - `microchip-gponoltmac-omci_attr_table.h`
  - `microchip-gponoltmac-omci_classid_names.h`
  - `microchip-gponoltmac-omci_table_rows.h`

Place all the Headers in a directory on local file system.

### Compiling on Target Device

Run the following build command from the top level gpon demo application directory (where Makefile is located):

```
make LIBDIR=<dir with the .so files> INCDIR=<dir with the headers>
```

The binary is written to `./build/mchp-gpon-olt-demo`.

Example, with the libraries in `/opt/gpon/lib` and the headers in
`/opt/gpon/include`:

```
make LIBDIR=/opt/gpon/lib INCDIR=/opt/gpon/include
```

Build options (pass on the make command line):

```
LIBDIR=<dir>            directory with the libmchp-gponoltmac-*.so files
INCDIR=<dir>            directory with the headers
O=<dir>                 output directory (default ./build)
CC=<compiler>           compiler to use
CROSS_COMPILE=<prefix>  cross compiler prefix, e.g. riscv64-mchp-linux-
CFLAGS="..."            compiler flags (default -g -O0)
make clean              remove the output directory
```

### Compiling on Host Build Machine

Cross build for the target:

```
make CROSS_COMPILE=riscv64-mchp-linux- \
     LIBDIR=<target libs dir> INCDIR=<headers dir>
```

## 2. Running the demo application

The demo needs the GPON port to be available and the libraries to be found
by the dynamic loader. Make sure the `libmchp-gponoltmac-*.so` files are on
`LD_LIBRARY_PATH`, for example:

```
export LD_LIBRARY_PATH=<dir with the .so files>:$LD_LIBRARY_PATH
```

For usage of libraries refer to:

```
mchp-fpga-solns-linux-prebuilts/pon/gpon/sdk/README.md
```

Start the demo:

The demo can run by default, without additional options.
 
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

When the demo starts it prints the port and the available commands, then
shows the `gpon>` prompt.


## 4. Commands reference

Type one command per line at the `gpon>` prompt.

### `discover [n] [--ignore-password | --password=<10 chars>]`

Discover up to n ONUs, one after another. n defaults to 1 and can be
from 1 to the --numslots value. Each ONU takes the next free slot.

After the ONU's MIB is reset and the settle wait, its equipment ID is
read:

- HSGQ-X410DW or 1K14B: the known-ONU path (fixed VEIP configuration).
- any other ID, or an ID that cannot be read: the generic path
  (MIB upload and generated VEIP configuration).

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

### `displayonus`

List all slots with ONU ID, serial number, datapath alloc-ID and GEM
port, RTD and EQD, state and configured bandwidth.

### `stats <n>`

Show PLOAM and OMCI message counters for the ONU in slot n.

### `version`

Show the SDK versions: kernel driver, libploam, libomci and libdba.

### `reboot <n>`

Send an OMCI reboot to the ONU in slot n. Wait for the reboot response,
then deactivate the ONU.

### `bandwidth <n>`

Show the datapath bandwidth of the ONU in slot n, in bits per second.

### `setbandwidth <n> <value>`

Set the datapath bandwidth of the ONU in slot n. The maximum is
100 Mbps. Accepted values:

```
100000, 100000bps, 1000K, 1Kbps, 1M, 1Mbps
```

### `omcc <n>`

Read the OMCC version of the ONU in slot n (OMCI Get).

### `identity <n>`

Show the ONU version, equipment ID and model name (OMCI Get).

### `aes <n>`

Check whether the ONU in slot n supports AES-128 encryption
(SecurityCapability).

### `map`

Show the ONU, alloc-ID and GEM-ID mapping table.

### `mibupload <n>`

Upload the MIB of the ONU in slot n into application memory.

### `deactivate <n>`

Deactivate the ONU in local slot n (1..N). Sends a PLOAM Deactivate to
the ONU and frees the slot so it can be reused by a subsequent
`discover`.

### `help`

Show the command list.

### `quit` (or `exit`)

Deactivate all ONUs and exit.


## 5. Examples of Commands Usage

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


## 6. Troubleshooting

- "No ports detected": the GPON port is not present. Check that the
  port is available to the system.
- "discover: password ... must be exactly 10": the --password value has
  the wrong length. The PLOAM password field is fixed at 10 characters.
- "discover --ignore-password and --password are mutually exclusive":
  remove one of the two options.
- "No free ONU slot": all slots are in use. Use displayonus to see them,
  then deactivate or quit.
- OMCI commands return "no response": the ONU did not answer within the
  timeout. Check the fibre and that the ONU is in the ACTIVE state in
  displayonus.
