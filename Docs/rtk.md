# RTK (carrier phase) with this board

The board outputs raw observations once per GPS second; RTK itself is done on a PC with
RTKLIB, against a base station's data. L1 only (GPS L1 C/A + Galileo E1).

## What the board sends

```
$PGNSS,RAW,<GPS week>,<second of week>,<n>
$PGNSS,RAWS,<G|E><prn>,<pseudorange m>,<carrier cycles>,<Doppler Hz>,<C/N0>,<lock 0.1 s>   x n
```
- Carrier phase comes from the FPGA: every channel's carrier NCO has a cycle counter, latched
  with the code at each 0.1 s tick (`Gateware/mixer.sv`, read port 0x0D in `regs.sv`). The
  MCU removes the IF (exactly 409200 cycles per tick) and accumulates the rest
  (`carrier_tick` in `Firmware/src/tracking.rs`).
- Costas half-cycle ambiguity is removed using the data polarity (GPS subframe preamble,
  Galileo page sync), so phase is only output once a subframe / page has been decoded.
- `lock` restarts (a cycle slip) when the PLL loses lock, the count disagrees with the loop
  frequency by > 5 cycles in a tick, or the data polarity flips.
- Observations are moved to the exact whole second by their Doppler (< 50 ms).

## Doing a test

1. Flash (gateware changed: `Gateware/compile.sh`, then `Firmware/flash.sh`).
2. Open sky, antenna fixed (a ground plane helps), leave it **still** for 30-60 min:
   `python3 Sims/log_board.py` (any log of the serial output works).
3. Convert: `python3 Sims/rinex.py Sims/runs/<run>/log.txt` -> `log.obs`. It prints a
   code-minus-carrier drift per satellite: all about equal and small (< ~1 m/s) = good.
   If one is near twice the range rate, the carrier sign is wrong (`--flip-carrier`).
4. Base data for the same hours (1 s or 30 s RINEX, plus a broadcast navigation file):
   - Ordnance Survey OS Net: free RINEX from ~100 UK stations, several in London
     (a short baseline, < 10-20 km, matters a lot for L1-only RTK);
   - or IGS/EUREF stations (BKG data centre), or a friend's / your own second receiver.
   Navigation file: from the same source, or a daily broadcast file (BRDC) from an IGS
   data centre.
5. `rnx2rtkp -k Sims/rtk/static_l1.conf -o out.pos log.obs BASE.obs NAV.rnx`
   (RTKLIB: rtklibexplorer's build; or the `rtkpost` GUI with the same options).
   In `out.pos`, Q=1 is a fixed (integer) solution - the cm-level one; Q=2 float.

## What to expect

- Static, open sky, short baseline: a fix after ~5-20 min, then cm scatter - if the
  hardware is clean enough. That is what this test finds out.
- Never fixing / jumping between float and fix: oscillator phase noise, multipath, or
  cycle slips (look at `lock` in the log and the `.pos.stat` residuals).
- Between buildings, L1-only RTK rarely fixes: test in the open first.
