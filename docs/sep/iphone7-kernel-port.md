# iPhone 7 Touch ID on Linux

This port targets d101 (iPhone9,3), T8010 and iOS 15.8.8 sepOS. Hardware verification is pending. The kernel uses the stock signed SEP image and the existing Linux biometric ABI. Sensor and SEP probes require the existing `mesa_a9.enable=1` and `sep_a9.enable=1` switches.

**Booting sepOS from Linux or answering its xART storage with a Linux-owned store makes the phone's installed iOS unbootable.** An xART save can replace the persistent anti-replay nonce protecting the iOS keystore. A RAM-only Linux root does not protect the installed iOS data.

## Sensor and persistence variants

| Setting | iPad 5 | iPhone 7 d101 |
|---|---|---|
| Sensor compatible | apple,s8000-mesa | apple,t8010-mesa |
| SPI bus, CS, frequency | SPI2, CS0, 8 MHz | SPI3, CS0, 8 MHz |
| Clock and CS timing | CPHA, Apple phase 3, 1 µs setup and hold | Same, including the T8010 PIO and DMA configuration paths |
| Interrupt | GPIO 44, both edges | GPIO 85, level high. Mask the asserted level until a status read |
| 3 V / 1.8 V switches | D2365 0x0312 / 0x0319, bit 0 | D2333 0x0315 / 0x0317, bit 0. No voltage programming |
| Power waits, milliseconds | 1 between enables, 100 after 3 V, 1 between disables, 1000 after 1.8 V | 3, 7, 4, 6 in the same order |
| ID in idle status | 0x3350 | 0x3351 or 0x3352 |
| Status record | 80 20 xx 10 | Same except byte 1 accepts (value & 0x3f) == 0x20 |
| Patch gate and request | Mode 1, state 0x6e, patch type 2 | State 0x20 or 0x1d with raw byte 8 bit 7. Request type 2 after the counter exchange. Refuse 0x35 and other unsupported states |
| Pairing rejection | Failcode 8 on the recognized 0x16 rejection, followed by the original calibration path | Failcode 9 on 0x16 rejection in the documented states. End the attempt |
| Counter challenge / reply payload | 12 / 64 bytes | 64 / 64 bytes |
| Parameter carrier | 80 50, 64 bytes, up to 54 bytes of payload | 80 55, 64 bytes, up to 55 bytes of payload |
| Extra parameters | None | SBIO 0x6a, no input. A nonempty reply of at most 68 bytes goes in a 77-byte carrier |
| Module serial | No encrypted module-serial exchange | SBIO 0x31 → 64 bytes → 73-byte carrier → 75-byte CRC-checked reply → 64 bytes to SBIO 0x32. Accept an 18- or 20-byte result |
| Capture read and relay | One 19,668-byte frame, read count d4 4c 00 00 | One 29,184-byte frame, read count 00 72 00 00. An 18,432-byte 8-bit frame can be read but cannot be sent to 0x65 |
| Delivered-frame checks | No subarray check | Check LE32 length at +3 and trailing CRC-16 on each of 12 × 2,432 bytes. Log failures and deliver the frame |
| User export / commit / import | 0x6c / 0x37 / 0x6d | 0x56 / local success / 0x55 |
| Global export / import | Sealed global blob | Empty export and local success for its zero-length import |

The root `serial-number` supplies SBIO 0x48 only when its value is 12 characters. Calibration arrives through the existing staging interface. The d101 ADT supplies neither a unit serial nor a calibration blob on its Mesa node. The device tree carries no invented per-unit data.

On d101, PREPARE(user) sends 0x56 without a body. PREPARE(global) returns zero bytes. CONFIRM succeeds for either kind without sending anything. LOAD retains the ABI convention of a zero kind field. A zero length identifies the global import and a nonempty user blob goes to 0x55. The driver never selects a DSID or sends the nonce-table commands. A failed 0x55 can already have cleared the live record, so cached identities are invalidated on a transfer error.

The existing `tools/sep-a9-catacomb` helper in the porting workspace rejects the zero-length global export and checks the A9 header on restore. Its save/restore workflow needs a userspace follow-up even though ioctl numbers and structures are identical.

## SEP hardware assumptions

| Assumption in the A9 driver | T8010 implementation and evidence |
|---|---|
| Platform match and hard-coded fallback window | Match apple,t8010-sep. Use the DT resource at 0x20da00000, size 0x10000. Never synthesize the legacy platform device on T8010. Source: d101 ADT /arm-io/sep and study §2 |
| Mailbox generation, word format and page unit | Reuse the 32-bit IOP mailbox at +0x4000, status at +0x4008/+0x4020, existing split ROM writes and normal 64-bit mailbox access. Preserve the 4 KiB SEP page convention independently of the 16 KiB Linux build. Source: study §2 and device reads §b |
| IRQs and power ownership | DT lines 115, 114, 117, 116. The mailbox driver polls. ADT gate 127 corresponds to the existing ps_sep domain. d101 sets apple,no-auto-pm. Source: d101 ADT and t8010-pmgr.dtsi |
| PMGR lookup and comparison | Find the child labelled sep and read its DT offset. On d101 this is 0x20e080400 and reads 0x5f0000ff. Per-compatible handoff comparison retains the existing bit-28 allowance and active/out-of-reset checks. A9 expects 0x4f0000ff. Source: device reads §b |
| TZ0 and DRAM origin | Read the named DT window at 0x200000480, size 0x18. Decode inclusive 4 KiB page indices above the per-compatible DRAM origin 0x800000000. d101 reported 0x87c05c000 through 0x87de5bfff, locked. These bounds span 30 MiB. The driver checks the live range, requires the lock, and rejects any intersection with System RAM. Source: device reads §§b–c |
| AP fuse lock | Existing bit-31 check and readback use the named DT word at 0x2102bc004. The supplied device reads did not sample this word. Source: static study §5.3 |
| Root shared memory | j71t supplies the reserved region at 0x87adb0000. A9 still checks its inherited marker and allocates an alternative when TZ0 covers it. d101 supplies no inherited page and allocates ordinary RAM for the SEP's 4 KiB root after the TZ check. Both mailboxes must be idle before cold boot. Source: device reads §c and the existing Linux allocation path |
| Firmware diagnostic offsets | Keep the image-header diagnostic on d101. The A9-only dumps at 0x34010c and 0x341900 have no documented A10 equivalents. The signed image is submitted unmodified |
| Discovery, endpoints, out-of-line transfers and xART | Use the advertised endpoints and buffer ranges through the existing transport. The study found the same mailbox and xART protocols. The iOS 15 single-user SBIO store is selected in the sensor backend. Source: static study §§3–5 |

## A9 regression review

The A9 compatible selects its original regulator addresses, timings, status mask, ID, state gate, failcode, challenge length, parameter opcode and frame length. On the A9 path the parameter sender still waits its original 1 s before polling. The added interrupt masking, IRQ-based parameter completion, encrypted serial and subarray checks are T8010-only.

| Existing path | A9 command bytes and order checked against the base |
|---|---|
| Reset and identify | Existing rail cycle, seven-byte 80 10 request and 16 padding clocks. Header and idle ID checks match the original |
| Serial and pairing | 80 70, 80 13 read of 27, SBIO 0x17 with the 16-byte serial. SBIO 0x15 with LE32 1, 80 72 with 40, 80 13 read of 51, SBIO 0x16 with 40 |
| Counter and patch | 0x42, 80 73 00 13 with 12, 80 13 read of 75, 0x18 with 64. 0x5f with LE16 2, 80 60, raw patch, completion 0x29 |
| Params and calibration | 0x5d then 0x5c with four-byte inputs. Both 80 50 carriers still put payload at byte 7 and CRC-16 at 62. Then 0x01, 0x1f. The calibration path keeps 0x5b, 0x63, the two parameters and conditional 0x48 |
| Capture and match/enrol | 80 40 start/rearm, 80 10 status, 80 13 00 0b followed by the original LE32 count, one full-frame read and 80 41 pause. Relay remains 0x23, 0x06, 0x65, 0x07. The enrollment, result, notification and close paths retain their existing 0x03/0x05, 0x08/0x09, 0x21/0x1f, 0x22 and 0x0b calls |
| Persistence | Existing 0x2d reset/delete and 0x6c/0x37/0x6d payloads, ordering and validation. No A10 commands are selected |

## To confirm on hardware

1. **Read-only.** On d101 compare the PMGR word, both mailbox statuses, fuse-lock bit, TZ0 lock and System RAM boundaries with the device reads. Confirm the four PMU bytes. The measured enable bytes were 0x07 and the voltage selectors were 0x78.
2. **Read-only.** Establish the availability of the unit's own signed SEP image, ticket, platform serial and FDR calibration. Record the installed iOS version.
3. **Sensor only.** Power the rails and read status. Confirm GPIO 85 polarity and interrupt deassertion after status, SPI phase, ID, and the derived retail state. Watch the AOP and home button during an unannounced rail cycle. State 0x35 requires an unread patch-type-1 selector and stops bring-up.
4. **SEP boot, discovery and storage. Booting sepOS from Linux or answering its xART storage with a Linux-owned store makes the phone's installed iOS unbootable.** On a designated Linux-only unit confirm that the ROM accepts the signed image, the new root and endpoint advertisements are valid, and iOS 15 arts/sks negotiation works with its keybag variant.
5. **Session and capture. Booting sepOS from Linux or answering its xART storage with a Linux-owned store makes the phone's installed iOS unbootable.** Confirm the counter, patch, optional empty 0x6a reply, encrypted serial, calibration, actual 16-bit frame size, per-subarray checks, then enrolment and matching.
6. **Persistence. Booting sepOS from Linux or answering its xART storage with a Linux-owned store makes the phone's installed iOS unbootable.** Verify user export, empty global export, local confirmation and a subsequent clean-boot import followed by matching.

The reset notices 0x19/0x1a are omitted because their selector is unread. The original one-attempt guard refuses another session for the lifetime of the bound device. Type-3 command 0x6f and AOP notifications 0x20/0x21 are omitted as specified. For each of d10, d11 and d111, confirm that board's sensor ID, SPI/IRQ wiring, PMU switches and delays, SEP handoff and sepOS revision before enabling it. The common SoC description leaves SEP disabled on those boards.

The source evidence is in the linux-a9 workspace under `docs/sep/iphone7-touch-id-study.md`, `docs/sep/iphone7-touch-id-static.md`, `docs/sep/iphone7-sensor-protocol.md`, `docs/sep/d10-device-reads.md` and `build/sep/d10/d101-dt.json`.
