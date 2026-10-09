# u-blox M10 high performance mode

> **Status: documented only, not used.** This firmware runs the GNSS module at
> its default CPU clock and never sends the command described here. Enabling
> high performance mode is a **permanent, irreversible** change to the GNSS
> chip. Read this whole page before trying it, and try it on a spare module
> first.

u-blox M10 receivers ship with a low CPU clock to save power. That clock is
what limits how many position fixes per second (the *navigation update rate*)
the receiver can compute. u-blox documents a way to switch the chip to a
higher CPU clock, which roughly doubles the maximum rate. The catch is that
the switch is written to one-time programmable (OTP) memory, so it can never
be turned off again.

## What it changes

Maximum navigation update rate, from the MAX-M10S data sheet R08 (Tables 1
and 3). The figures assume at least a 98% fix rate under typical conditions.
SBAS and QZSS are enabled in all of them.

| Enabled constellations | Default clock | High performance |
| --- | --- | --- |
| GPS + Galileo | 10 Hz | 20 Hz |
| GPS + Galileo + GLONASS | 6 Hz | 16 Hz |
| GPS + Galileo + BeiDou B1I (module default) | 3 Hz | 12 Hz |
| GPS + Galileo + BeiDou B1C | 8 Hz | 16 Hz |
| GPS + Galileo + BeiDou B1C + GLONASS | 4 Hz | 10 Hz |
| Any single constellation | 18 Hz | 25 Hz |

The practical gain for this project is the ability to track all four
constellations at 10 Hz. Tracking more satellites keeps the fix stable near
tree lines, buildings and other obstructions. On the default clock, 10 Hz is
only reachable with GPS + Galileo.

u-blox information note UBX-23006557 (July 2023) announced the same feature
with a slightly different "previous" column (18 / 10 / 10 / 5 Hz for 1 / 2 /
3 / 4 constellations). Its high performance figures (25 / 20 / 16 / 10 Hz)
match the data sheet. The data sheet is newer and is treated as authoritative
here.

The integration manual (§2.1.7) adds:

- The limit depends on how many signals are tracked, so it varies by region.
  Asia has many BeiDou satellites and does worse. Regions with fewer BeiDou
  satellites, such as South America, can reach higher rates.
- You can configure a rate above the table. The receiver then drops fixes when
  it tracks very many satellites.
- High rates need a faster UART and fewer enabled messages. Otherwise the
  module drops output, including UBX acknowledgements.

## What it does not change

- **Accuracy.** Position accuracy is 1.5 m CEP in every multi-constellation
  mode (data sheet Table 2): 50% of fixes fall within 1.5 m, measured static
  over 24 hours with strong signals. A faster clock computes more fixes per
  second. It does not make each fix more accurate. At 10 km/h, 10 Hz already
  produces a fix every 28 cm, well below the per-fix error.
- **Sensitivity and time to first fix.** These are unchanged.
- **Power, apart from a "minor increase".** u-blox publishes no current figure
  for the high clock. For reference, the default-clock tracking current at
  3.0 V is about 8 mA for GPS + Galileo and 10 mA for four constellations
  (data sheet Table 15). For an antenna powered by a tractor this is
  irrelevant.

## Why it cannot be undone

The receiver has three places to keep configuration:

| Layer | Survives power loss | Can be changed |
| --- | --- | --- |
| RAM | No | Any time. This firmware writes here on every boot. |
| BBR (battery-backed RAM) and flash | Yes | Any time |
| OTP (one-time programmable) | Yes | **Never, once written** |

OTP behaves like a fuse. It is written once, normally in production, and the
chip applies its contents at every startup. No command, reset or factory
default restores it. The integration manual (§2.3) gives MAX-M10S 64 bytes of
OTP, shared between configuration and ROM patches. The high clock setting
uses 18 of them.

> "Changes made in the OTP configuration are permanent and cannot be
> reverted." — MAX-M10S integration manual R05, §2.1.7

## Which modules support it

Information note UBX-23006557 lists every M10 product running **ROM firmware
SPG 5.10**: the bare UBX-M10050-KB chip, MAX-M10S, MAX-M10M, MIA-M10Q and
SAM-M10Q. It also says *"All u-blox M10 products benefit from the new setting,
including already delivered products."*

The M10FLY used by this project is not identified beyond being a generic M10
drone GPS module, probably built on the UBX-M10050 chip. Before burning
anything:

1. Poll `UBX-MON-VER` (`B5 62 0A 04 00 00 0E 34`) and confirm the firmware
   reports `ROM SPG 5.10`. The older firmware 5.00 is not covered by the
   information note.
2. Confirm that the module answers UBX at all. Some cheap modules are wired
   for NMEA output only.

## Procedure (from the integration manual)

This is MAX-M10S integration manual R05, §2.1.7, reproduced verbatim. The
checksum of every frame below was recomputed and matches.

1. Power up the device.
2. Test the communication interface by polling `UBX-MON-VER`.
3. Send the configuration string (two UBX frames, 60 bytes in total):

   ```text
   B5 62 06 41 10 00 03 00 04 1F 54 5E 79 BF 28 EF 12 05 FD FF FF FF 8F 0D
   B5 62 06 41 1C 00 04 01 A4 10 BD 34 F9 12 28 EF 12 05 05 00 A4 40 00 B0
   71 0B 0A 00 A4 40 00 D8 B8 05 DE AE
   ```

   The device answers with two `UBX-ACK-ACK` messages:
   `B5 62 05 01 02 00 06 41 4F 78`.
4. Hardware-reset the device: power it off and on, or send `UBX-CFG-RST`. The
   higher clock applies at startup.
5. Verify by sending:

   ```text
   B5 62 06 8B 14 00 00 04 00 00 01 00 A4 40 03 00 A4 40 05 00 A4 40 0A 00
   A4 40 4C 15
   ```

   Expect this `UBX-CFG-VALGET` reply:

   ```text
   B5 62 06 8B 24 00 01 04 00 00 01 00 A4 40 00 B0 71 0B 03 00 A4 40 00 B0
   71 0B 05 00 A4 40 00 B0 71 0B 0A 00 A4 40 00 D8 B8 05 76 81
   ```

   followed by `UBX-ACK-ACK`: `B5 62 05 01 02 00 06 8B 99 C2`.
6. The OTP configuration is complete and verified.

## What the bytes contain

The procedure is documented, but most of the messages it uses are not part of
the public SPG 5.10 interface description. Everything in this section is our
reading of the bytes, not u-blox documentation.

- **The burn command is class `0x06`, ID `0x41`.** The public interface
  description lists only `CFG-CFG`, `CFG-RST`, `CFG-VALDEL`, `CFG-VALGET` and
  `CFG-VALSET` in the configuration class, so this message is undocumented.
- **The verification is a normal `CFG-VALGET` aimed at layer 4.** The public
  description defines only layers 0 (RAM), 1 (BBR), 2 (flash) and 7
  (default). Layer 4 is presumably OTP.
- **The four keys read back belong to group `0xA4`.** That group is not in the
  public key list. The decoded reply is:

  | Key ID | Value | Reads as |
  | --- | --- | --- |
  | `0x40A40001` | `0x0B71B000` = 192,000,000 | 192 MHz |
  | `0x40A40003` | `0x0B71B000` = 192,000,000 | 192 MHz |
  | `0x40A40005` | `0x0B71B000` = 192,000,000 | 192 MHz |
  | `0x40A4000A` | `0x05B8D800` = 96,000,000 | 96 MHz |

  The `0x4` in bits 28–30 of each key means a 4-byte value. The values look
  like clock frequencies in Hz.
- **The second burn frame carries two of the same key/value pairs**
  (`0x40A40005` = 192,000,000 and `0x40A4000A` = 96,000,000) after a 12-byte
  header. The first frame's payload is opaque.

## Using it in this project

If it is ever adopted, it should be a **production step**, not firmware
behavior:

- **Never send the burn string from the ESP32 firmware.** A bug or a boot loop
  would burn modules unintentionally. Burn each module once, on the bench,
  with u-center 2 or a host script, after the `MON-VER` check above.
- **Record which units were burned** (for example by the ESP32 base MAC from
  `GET /info`) in the production log.
- **After burning, the firmware can raise `CFG-RATE-MEAS`** (100 ms → 50 ms
  for 20 Hz with GPS + Galileo, or keep 100 ms and enable all four
  constellations). Raise the UART baud rate too, and keep only GGA and RMC
  enabled.
- **Read-only detection is possible.** The firmware could send the step-5
  `VALGET` at boot to learn whether a module is burned and pick its rate
  profile from that. Reading is harmless and changes nothing.

## Open questions (test on a spare module)

- Does the M10FLY report `ROM SPG 5.10` in `MON-VER`?
- What does the step-5 `VALGET` return on a module that has *not* been burned?
  It is read-only and safe, and it would tell us the default clock values.
- Can the same `0xA4` keys be written to the RAM or BBR layer with `VALSET`,
  followed by a reset, to get the high clock *revertibly*? u-blox documents
  only the OTP route. This is untested speculation and may simply be rejected
  with a NAK.
- What is the real current draw at the high clock?

## Sources

- MAX-M10S data sheet, UBX-20035208, R08 (January 2026), Tables 1, 2, 3 and
  15: <https://content.u-blox.com/sites/default/files/MAX-M10S_DataSheet_UBX-20035208.pdf>
- MAX-M10S integration manual, UBX-20053088, R05, §2.1.7 (high performance
  navigation update rate) and §2.3 (OTP memory):
  <https://content.u-blox.com/sites/default/files/MAX-M10S_IntegrationManual_UBX-20053088.pdf>
- Information note "u-blox M10 platform offers up to 25 Hz navigation update
  rate", UBX-23006557 (10 July 2023):
  <https://content.u-blox.com/sites/default/files/documents/u-bloxM10-with-25Hz-Navigation-UpdateRate_IN_UBX-23006557.pdf>
- u-blox M10 SPG 5.10 interface description, UBX-21035062, R03
  (`UBX-CFG-VALGET` layers, configuration message list):
  <https://content.u-blox.com/sites/default/files/u-blox-M10-SPG-5.10_InterfaceDescription_UBX-21035062.pdf>
