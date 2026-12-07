# GNSS receiver project: notes for Claude

Homemade GPS L1 C/A + Galileo E1 receiver: MAX2769B RF front end -> ECP5 FPGA
(correlators, `Gateware/`) -> STM32H743 MCU (tracking, navigation, NMEA, `Firmware/`,
maths in `Firmware/nav/`), with Python analysis tools in `Sims/`.

- Flash the board: `Firmware/flash.sh` (builds firmware + embeds `Gateware/build/top.bit`;
  rebuild the bitstream with `Gateware/compile.sh` first if the gateware changed).
- 16 tracking channels. MCU<->FPGA SPI is mode 1 at 16 MHz with an 8-clock gap between bytes
  (`Gateware/mcu_spi.sv` runs on SCK; testbench `Gateware/sim/spi/run.sh`). Firmware and
  bitstream must match: always flash them together (`Firmware/flash.sh` embeds the bitstream).
- Board output: NMEA + `$PGNSS,...` status lines on the USB serial port (auto mode).
  Command list and sentence meanings: top of `Firmware/src/main.rs`.
- Logging outdoors: `python3 Sims/log_board.py`; raw-data runs: `Sims/field.sh` (track.py).
- BeiDou B1C (C19-C46) is acquired, tracked, decoded (B-CNAV1, LDPC) and used in fixes alongside
  GPS and Galileo; serial command `bds off` / `bds on` (default on). Status: `$PGNSS,BDS`, `BACQ`, `BCHK` (recheck in a fresh capture), `BSRCH`.
- RTK (carrier phase, L1): the board sends `$PGNSS,RAW/RAWS`; `python3 Sims/rinex.py <log>` makes
  RINEX for RTKLIB (`Sims/rtk/static_l1.conf`). How-to: `Docs/rtk.md`.

## RF front end (MAX2769B) settings

See `Docs/max2769.md`. In short, as commands typed on the board's serial port:
- "widen the band-pass filter" / "widen the IF filter" -> `rf 0 A293D73` (4.2 MHz;
  Maxim's preset with LNA2 forced and antenna power on; not yet tested on the board)
- "put the filter back" / normal setting -> `lna 2` (2.5 MHz, LNA2 forced; the boot default)
- Not `rf 0 A2939B3` (older suggestion): it widens without Maxim's matching centre code;
  tried twice outdoors - once everything was lost, once almost no effect. Take FBW and FCEN
  together from a Maxim preset (that is what `A293D73` is).
These last until the next power cycle.
