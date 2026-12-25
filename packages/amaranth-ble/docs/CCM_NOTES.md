# Link-layer encryption: `ccm.py`

`AesCcm` is a memory-mapped AES-CCM peripheral for the CPU that runs a Bluetooth LE link layer. A controller on a
small soft CPU (no crypto instructions, ~100 MHz) cannot do CCM over a 251-octet PDU in software inside the 150 µs
inter-frame space, and certainly not a decrypt and the reply's encrypt in the same gap. The block does the whole
PDU in place, as Nordic's nRF52 CCM peripheral does (the driver model NimBLE's nrf5x `ble_phy.c` already follows:
key, packet counter, direction bit and IV per connection, one in-place operation per PDU, a MIC status).

References: FIPS-197 (AES), RFC 3610 (CCM), Bluetooth Core Specification v5.4 Vol 6 Part E sections 1-2 (the
link layer's CCM profile: nonce 2.1, blocks 2.2-2.3) and Vol 6 Part C section 1 (encryption sample data), Vol 3
Part H Appendix D.7 (SMP `ah`).

## Register map

Word index = byte offset / 4 inside a 4 KB window; 32-bit word accesses only.

| offset | name | access | meaning |
|---|---|---|---|
| 0x00-0x0C | KEY0..3 | W | key bytes 4i..4i+3 (byte 4i in [7:0]); CCM key (SK) and ECB key; reads 0 |
| 0x10-0x1C | BLOCK0..3 | RW | ECB input |
| 0x20 | CTRL | W | [1] NEXT: ECB-encrypt BLOCK; [0] INIT accepted, no effect (no key expansion step) |
| 0x24 | STATUS | R | [0] READY, [1] VALID |
| 0x28 | ID | R | 0x41455331 "AES1": the ECB register set |
| 0x2C | CAPS | R | 0x43434D31 "CCM1": the CCM engine (a driver can probe for it) |
| 0x30-0x3C | RESULT0..3 | R | ECB result (0 while not VALID) |
| 0x40 / 0x44 | CNT0 / CNT1 | RW | packetCounter[31:0] / [6:0] packetCounter[38:32], [7] directionBit |
| 0x48 / 0x4C | IV0 / IV1 | RW | IV octets 0..3 / 4..7 |
| 0x50 | CCM_CTRL | W | [0] START, [1] DECRYPT, [2] LENUPD (ignored while busy) |
| 0x54 | CCM_STATUS | R | [0] BUSY [1] DONE [2] MIC_OK [3] MIC_FAIL [4] LEN_ERR, [31:16] clocks of the last run |
| 0x58 | HMASK | RW | AAD mask of the header octet, reset 0xE3 (NESN, SN, MD cleared) |
| 0x5C | IRQ_EN | RW | [0] irq = DONE & IRQ_EN |
| 0x400-0x5FC | BUF | RW | 128 words: byte 0 header, 1 length, payload from 2, MIC after it |

Behaviour: encrypt takes the payload length from BUF byte 1 (0: nothing done, no MIC, as the specification's
unencrypted empty PDU; > 251: LEN_ERR); decrypt takes length - 4 (0: nothing done; 1..3: LEN_ERR) and leaves the
plaintext in BUF whether or not the MIC matched. CPU writes to BUF while BUSY are dropped; reads then return
whatever word the engine is addressing. NEXT during a CCM run waits for it; START during an ECB block waits for
that. RESULT is the core's output register and reads 0 (VALID = 0) once a CCM run has started.

BUF holds the PDU as it is on air (header, length, payload, MIC), so a receive buffer or a transmit buffer in the
same layout copies across word for word. The ECB registers keep the layout of a plain expand-then-encrypt AES
block (INIT and NEXT, READY and VALID), so a driver written for one runs unchanged.

## Engine

One AES core, time-shared between the ECB registers and the CCM engine. For n = ceil(len / 16) blocks: E(B0),
E(X ^ B1) (B1 = the 2-octet AAD length and the masked header octet), then per block S_i = E(A_i) while the block's
5 BUF words are read (a payload block starts at byte 2 + 16k, always byte lane 2, so it is a fixed slice of the
5-word window), then X = E(X ^ P_i) while out_i = P_i ^ S_i (masked past the payload) is written back with byte
enables; finally S_0 = E(A_0) (decrypt: the received MIC is read meanwhile), MIC = X[0:4] ^ S_0[0:4] written or
compared, and the length octet. 2n + 3 AES operations; the BUF traffic always hides under the AES time.

Clocks from the CCM_CTRL write to DONE (simulation, exact, data-independent): `n (2L + 3) + 3L + 22` for encrypt,
6 fewer for decrypt, with L = 51 (`lut32`) or 11 (`lut128`, `tbox128`).

| payload | `lut32` encrypt / decrypt | `lut128`, `tbox128` |
|---|---|---|
| 1 octet | 280 / 274 | 80 / 74 |
| 27 octets | 385 / 379 | 105 / 99 |
| 251 octets | 1,855 / 1,849 (15.5 µs at 120 MHz) | 455 / 449 (3.8 µs) |

In the first design that used it (a Verilator model of a VexRiscv at 120 MHz copying the PDU in and out through its
I/O bus), a 251-octet direction took about 3,500 clocks (29 µs) including the copies, so a 251-octet receive and a
251-octet reply fitted the inter-frame space with ~55 µs to spare for the rest of the link layer.

## AES cores

The cores live in amaranth-crypto (`amaranth_crypto.aes`: `AesCoreLut32`, `AesCoreLut128`, `AesCoreTbox128`, the
`CORES` table, `aes128_encrypt` and `SBOX`); `ccm.py` imports them and re-exports the names. Their own tests (FIPS-197
Appendix C.1 and random blocks per core, against the reference, with the stated latency) are amaranth-crypto's
`tests/test_aes.py`.

Three encrypt-only AES-128 cores, all computing the key schedule on the fly: there is no expanded-key memory, the
KEY register is the only key state. Yosys 0.72 `synth_xilinx -family xc7 -flatten`; LUT = LUT1..LUT6, FF = FD*;
T-tables forced to block RAM with `setattr -set rom_style "block"` (Yosys otherwise builds them from LUTs: about
5,000 LUT). Estimates, not vendor reports.

| core | clocks / block | LUT | FF | BRAM |
|---|---|---|---|---|
| `lut32`: 4 S-boxes in LUTs, used for the round's key word (clock 0) and then one state column per clock (clocks 1-4) | 51 | 771 | 400 | 0 |
| `lut128`: 16 + 4 S-boxes in LUTs, one round per clock | 11 | 1,331 | 269 | 0 |
| `tbox128`: T-tables Te0..3 in 8 RAMB36 (two read ports each), 4 key S-boxes in LUTs, one round per clock | 11 | 842 | 269 | 8 RAMB36 |

Whole peripheral (core + CCM engine + registers + PDU buffer):

| `AesCcm(core=)` | LUT | FF | BRAM |
|---|---|---|---|
| `lut32` (default) | 1,825 | 1,315 | 1 RAMB18 |
| `lut128` | 2,463 | 1,184 | 1 RAMB18 |
| `tbox128` | 2,103 | 1,184 | 1 RAMB18 + 8 RAMB36 |

`lut32` is the default: smallest, no extra block RAM, and fast enough. `lut128` buys 11.6 µs per 251-octet direction
for about 640 LUT. The T-table core loses on both counts here: 16 lookups per clock need 16 block RAM read ports, and
its LUT count is still above `lut32`.

Logic depth (Yosys `synth -lut 6; ltp -noff`, generic 6-LUT, not a timing report): `lut32` peripheral 8 LUT levels
(the round: S-box input multiplexer, S-box, MixColumns, round-key XOR, into the state), `lut128` 5, `tbox128` 6. The
engine's own long path (block index -> byte mask -> CBC input) is cut by a register (`kmask`); the register read
decode looks at addr[4:0] only (registers alias every 32 words below 0x100) to keep the read multiplexer shallow.

## Tests (`tests/test_ccm.py`, 16 tests, about 30 s; all three cores)

- `aes128_encrypt` against FIPS-197 Appendix C.1 is in amaranth-crypto's `tests/test_aes.py`. `ccm_ref` against the specification's sample data (all four packets:
  LL_START_ENC_RSP1 / RSP2, LL_DATA1 / LL_DATA2, encrypt and decrypt) and against the `cryptography` package's
  AESCCM (tag length 4) on 300 random vectors, in-process or through a `python3` on PATH that has it; skipped when
  neither has it.
- Each core through the register interface: SK = e(LTK, SKD) exactly as the specification's HCI_LE_Encrypt sample;
  the SMP `ah` sample through the ECB path; the four sample packets encrypted to the published bytes and decrypted
  back with MIC_OK; nothing written past the MIC.
- Random PDUs (lengths 0-4, 13, 15-17, 27, 31-33, 100, 250, 251 and random) with random keys, 39-bit counters,
  direction, IV, header and HMASK: ciphertext and MIC equal the reference; guard bytes around the PDU untouched;
  decrypt round trip; a flipped bit anywhere in payload or MIC gives MIC_FAIL; SN/NESN/MD flips under 0xE3 still give
  MIC_OK; a wrong counter gives MIC_FAIL; LEN_ERR for decrypt length 1..3 and encrypt 252..255; length 0 does
  nothing; LENUPD off keeps the length.
- Interlocks: an ECB NEXT issued during a CCM run is served after it with the right result; BUF writes during a run
  are dropped; irq follows DONE & IRQ_EN and drops at the next START.
- The Verilog Amaranth emits, in Icarus (skipped without `iverilog`): the SK derivation and LL_DATA1 / LL_DATA2 both
  ways.
- Clock-count bounds per core.

## Limitations

- Simulation only: no hardware run and no vendor timing report yet.
- LE link-layer CCM only (M = 4, L = 2, one-octet AAD). The ECB path is general AES-128 encryption; there is no
  decryption core (CCM and the SMP functions need none).
- One PDU at a time, in a buffer: no streaming decrypt as bytes arrive. Word accesses only, no byte enables.
- The key register is write-only and cleared by reset, but not after use; zeroise it from the driver if that
  matters.
