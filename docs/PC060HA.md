# Taito PC060HA — `rtl/darius/pc060ha_link.sv`

The PC060HA is the mailbox between the 68000 (master) and the Z80 of the sound board (slave). This document describes
what the module does, where the description comes from, how it was verified, and where other descriptions of the chip
differ.

## 1. Source

The module is written from the description of the device in MAME, `src/mame/taito/taitosnd.cpp` (BSD-3-Clause,
copyright Philip Bennett), where the PC060HA is the same device as the TC0140SYT. No code of other cores is used.
Sections 2 to 4 are that description; section 5 is the interface of this core, which MAME does not describe.

## 2. State

Each side sees two registers: a port register, write only, and a data register, read and write. Only the low four
bits of a value written are used; a value read has the high four bits at 0.

| state | bits | at reset |
|---|---|---|
| master port (the pointer of the master side) | 4 | 0 |
| slave port (the pointer of the slave side) | 4 | 0 |
| four nibbles from the master to the slave, index 0 to 3 | 4 x 4 | 0 |
| four nibbles from the slave to the master, index 0 to 3 | 4 x 4 | 0 |
| status | 4 | 0 |
| NMI enable | 1 | 0 (disabled) |
| reset request to the slave CPU | 1 | not asserted |

Status bits: bit 0 = nibbles 0-1 for the slave are full; bit 1 = nibbles 2-3 for the slave are full; bit 2 = nibbles
0-1 for the master are full; bit 3 = nibbles 2-3 for the master are full.

## 3. Master side (68000, `$C00000` port, `$C00002` data)

- Write of the port register: master port = value.
- Write of the data register, by master port:
  - 0, 1, 2, 3: the nibble for the slave with that index takes the value, then the master port is incremented. With
    port 1, status bit 0 is set; with port 3, status bit 1 is set. A full flag already set does not stop the write: the
    nibble is overwritten.
  - 4: the reset request to the slave CPU is asserted if the value is not 0 and released if it is 0.
  - 5 to 15: nothing.
- Read of the data register, by master port:
  - 0, 1, 2, 3: the nibble for the master with that index, then the master port is incremented. With port 1, status
    bit 2 is cleared; with port 3, status bit 3 is cleared.
  - 4: the status; the port does not change.
  - 5 to 15: 0; nothing changes.
- Read of the port register: 0; nothing changes (MAME has no read of the port register).

## 4. Slave side (Z80, `$B000` port, `$B001` data)

- Write of the port register: slave port = value.
- Write of the data register, by slave port:
  - 0, 1, 2, 3: the nibble for the master with that index takes the value, then the slave port is incremented. With
    port 1, status bit 2 is set; with port 3, status bit 3 is set.
  - 5: NMI disabled. 6: NMI enabled. Every other value: nothing.
- Read of the data register, by slave port:
  - 0, 1, 2, 3: the nibble for the slave with that index, then the slave port is incremented. With port 1, status bit
    0 is cleared; with port 3, status bit 1 is cleared.
  - 4: the status; the port does not change.
  - 5 to 15: 0; nothing changes.
- Read of the port register: 0; nothing changes.
- NMI to the slave CPU: asserted while the NMI is enabled and status bit 0 or bit 1 is set.

## 5. The interface in this core

- One clock (`clk`, the 48 MHz system clock), synchronous reset.
- Each side presents level strobes: `cs` high for the whole access, `rd` or `wr` high inside it, the address bit (0 =
  port register, 1 = data register) and the write data stable while they are high. The 68000 side comes from the bus of
  the main CPU, the Z80 side from the memory cycle of the sound CPU.
- The read data is combinational on the pointer. Every effect of an access (pointer, nibble, flags, reset request, NMI
  enable) is applied in the clock in which its `cs` falls, like a register clocked by the end of the strobe. A cycle in
  which `rd` was seen is a read; otherwise a cycle in which `wr` was seen is a write; address and write data are the
  last ones seen with `cs` high.
- When the two sides end an access in the same clock both take effect. A flag set and cleared in the same clock stays
  set: the nibble just written has not been read. MAME does not describe simultaneous accesses.
- Savestate: `ss_out` is the whole state of the chip, 46 bits, in the layout the core saves in its section "PC060":
  bits 15:0 the nibbles for the slave, 31:16 the nibbles for the master, 32 NMI disabled, 33 reset request, 35:34 full
  for the master, 37:36 full for the slave, 41:38 slave port, 45:42 master port; `ss_ld` loads `ss_in` in one clock.
  The flops that follow the strobes are not saved: they realign by themselves while the system is paused, also when
  the pause stops the Z80 in the middle of an access to the chip.

## 6. What Darius does

From a recording of the complete traffic of the chip in MAME running the game (both sides, reads and writes, 90
emulated seconds: boot, coin, start, play; 4,009,230 accesses, 640 sound commands):

- The Z80 runs a loop: port 5 and a data write (NMI disabled), port 6 and a data write (NMI enabled), port 4 and a data
  read (status). It takes the commands in the NMI: port 0, two data reads.
- For each command the 68000 writes port 4, reads the status, writes port 0 and writes two nibbles. It never reads the
  nibbles for the master and never reads the port register.
- At boot the 68000 resets the sound CPU once: port 4, data 1, port 4, data 0.
- The 68000 never writes a nibble on a pair that is still full (0 of 1,280 nibble writes): it sends a command only
  after reading the status. No write is ever dropped or held back by the module, as in MAME.

## 7. Verification

The benches are not part of this repository (they use two models of others as black boxes).

- A C++ model of sections 2 to 4, checked against the MAME recording: it returns the value MAME returned on all the
  668,335 reads of the recording.
- The module against that model, exhaustively: every state (master port, slave port, status, NMI enable) with every
  operation (port write and data write with every value, data read, port read, on both sides), 557,056 tests, each
  from reset; values read, NMI and reset request compared after every access: no difference.
- The module on the MAME recording: no read differs from the value MAME returned, NMI and reset request as in the model
  after every access, 640 NMI activations for 640 commands. The same with a second bus timing (strobes with the
  timing of the two CPUs on their clocks, event-driven simulation).
- Savestate: the 46 bits against the model at every access of the recording; load of 20,000 random values; save in the
  middle of a Z80 access and restore, 128 cases: the access completes once, as without savestate.

## 8. Other descriptions of the chip

The chip has been decapped. A gate-level model derived from the decap exists (Sean "furrtek" Gonsalves, GPLv2), and an
adaptation of it to an FPGA. Neither is used in this core. The FPGA adaptation was driven as a black box on the same
stimuli as the module, with two different bus timings; it differs from sections 2 to 4 in four points, the same with
both timings:

1. The port registers are 3 bits wide: the values 8 to 15 behave as 0 to 7.
2. The reset request to the slave CPU is bit 0 of the value written with port 4, not "value not 0".
3. While the reset request is asserted, the four full flags and the NMI enable are cleared and the slave port is held
   at 0.
4. The reset input does not clear the eight nibbles.

In the game the adaptation and MAME return the same values on every access except five reads at boot (nibbles not
cleared by the reset input; status read as 0 while the reset request is asserted); the 640 commands are identical.
This module follows MAME on the four points: the choice of the author, since the game cannot tell the difference.

A fifth difference was seen and discarded. With the strobes in the form of this core (chip select and write strobe
together, accesses a few clocks apart) the adaptation treated some master port writes also as data writes. With the
timing of the two CPUs (chip select before the write strobe, accesses one bus cycle apart) it does not, in all the 297
points of the direct test and in the game sequences: it is an effect of the edge detectors of the adaptation on close
strobes, not behaviour of the protocol.

The original gate-level model (latches, asynchronous logic, the two CPU clocks) was also simulated as a black box in an
event-driven simulator. Driven at its pins with the timing of the two CPUs it does not perform the basic exchange, so
it could not be used to confirm the four points; the conditions at the pins it expects are not known here.
