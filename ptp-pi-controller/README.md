# PolarFire SoC PTP PI Controller Application

This application is offered as a part of the PTP reference Solution, on
PolarFire SoC Kits. It configures the PLL used in the design, by adjusting
the PPB offsets from incoming PTP packets. The PLL, in turn, adjusts the
frequency of the TSU (Time Stamp Unit) clock on PolarFire SoC. The overall
goal of the PTP Solution is to synchronize the PolarFire SoC TSU clock as
per the initiator (master) clock.

## Validated Configurations

| Kit | Design | PLL Used | Config Value |
|-----|-------------|----------|--------------|
| PolarFire SoC Video Kit | Transceiver Based | JAPLL | `xcvr` |
| PolarFire SoC Motor Control Kit | Transceiver less | CCC (Clock Conditioning Circuitry) | `ccc` |

Note: Above is the combination which has been validated. Typically, the clock
source and the PLL used would depend on the Fabric design.

## Pre-requisites

The ptp-pi-controller application relies on the linuxptp application v3.1.1.
The linuxptp application should either be part of the downloaded WIC image, or may be
downloaded and compiled directly on the target. To confirm whether linuxptp is installed,
following command can be tried:

```text
ptp4l -v
```

## Configuration

To modify the configuration, open ptp-pi.cfg:

```text
root@mpfs:/opt/microchip/ptp-pi-controller# vim /opt/microchip/ptp-pi-controller/configs/ptp-pi.cfg
```

### Selecting the Clock Source

The `clock_source` parameter in `configs/ptp-pi.cfg` determines which clock
hardware path is used. Set it according to your board's design:

```text
clock_source            ccc            # For CCC based design
clock_source            xcvr           # For Transceiver based design
```

Example config files are provided for each design:
- `configs/ptp-pi-xcvr.cfg.example` - configuration for a Transceiver based design
- `configs/ptp-pi-ccc.cfg.example` - configuration for a CCC based design

To use an example config, copy it over the active config file:

**To use a CCC based design:** copy `ptp-pi-ccc.cfg.example` to `ptp-pi.cfg`:
```text
cp -f configs/ptp-pi-ccc.cfg.example configs/ptp-pi.cfg
```

**To use a Transceiver based design:** copy `ptp-pi-xcvr.cfg.example` to `ptp-pi.cfg`:
```text
cp -f configs/ptp-pi-xcvr.cfg.example configs/ptp-pi.cfg
```

### Tuning Parameters

```text
     clock_source       ccc/xcvr            -> select clock source for the target design
     k_proportional     0.9                 -> proportional constant
     k_integral         0.9                 -> integral constant
     delta_time         0.125               -> time frame between two packets
     set_point          0                   -> ideal value for tuning ppb/freq
     pi_enable          1                   -> enable PI controller
     pll_wr_enable      1                   -> enable write operation for tuned PPB value to PLL registers
     board_ref_clk_freq 125.00              -> External reference clock from which the TSU clock will be derived
     eth_interface      eth1                -> ethernet driver interface for input to ptp4l command
     ptp4l_config       ./configs/gPTP.cfg  -> filename along with path for input to ptp4l command
```

Note: The delta_time parameter is inversely proportional to the incoming packets per second.

## Running the Application

The following steps need to be performed to launch the application:

```text
root@mpfs:~# cd /opt/microchip/ptp-pi-controller

root@mpfs:/opt/microchip/ptp-pi-controller# ./ptp-pi
```

## Terminating the Application

Once launched, the PI Controller application will run indefinitely, unless it is
interrupted using a ctrl+c, in which case, it will perform a graceful exit.

## Re-build

If needed, the application can be rebuilt by issuing `make clean` and then
`make` command from the same directory.

```text
root@mpfs:/opt/microchip/ptp-pi-controller# make clean && make
```
