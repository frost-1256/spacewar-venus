# EpiVenus 1.0.0.11 Stage 1 audit

## Session setup and error 0x1008

The coordinator reported that the 1.0.0.10 OPP 0 probe passed and all six tests returned without a freeze. STOP_OPEN reached session close. LOAD and later tests saw EVENT_NOTIFY with SESSION_UNSUPPORTED_SETTING (0x1008). Linux hfi_msgs.c classifies this event as nonfatal. The old Windows wait returned false immediately on the event, but its caller reported a timeout. The logs establish neither a dead firmware session nor the identity of the rejected property.

Version 1.0.0.11 deliberately stops on the first matching session error for diagnosis. During open, every SET_PROPERTY rings the host-to-firmware doorbell and polls MSGQ until the command ring is consumed, with one extra 2 ms polling interval and a 100 ms limit per property. There is no success acknowledgement. The last property is evidence of timing, not guaranteed attribution for delayed errors. Reconfiguration leaves the normal decoder message pump in charge. The GSI 206 masks remain in place.

The ABI 4 CLI automatically prints diagnostics after failed open. Match it to the new driver. Look for Last SET_PROPERTY, args, event, data1 and data2. The last error-like debug line survives routine traffic. The requested debug mask is 0x07 by default. Linux hfi_helper.h calls those bits LOW, MEDIUM and HIGH. Use decode --linux-debug to select the Linux HIGH, ERROR and FATAL combination (0x1C).

### Session SET_PROPERTY wire audit

The cached hfi_cmds.c and hfi_helper.h use a 20-byte prefix including the property ID. The following order follows vdec.c and helpers.c, with the single-core choice checked against core.c and pm_helpers.c. Sizes include the prefix.

| Property | ID | Bytes | Values and findings |
| --- | --- | ---: | --- |
| FRAME_SIZE | 0x1001 | 32 | INPUT, initial width and height. Linux uses codec capability minima. This driver retains the caller hint (1280 by 720 by default) because it lacks those capability tables. |
| VIDEOCORES_USAGE | 0x2002 | 24 | Mask 1. SC7280 has two power domains, a single codec core and nonlegacy PM. min_loaded_core forces core 1 and decide_core sends the mask. Moved ahead of vdec_set_properties. |
| ENABLE_SUFFICIENT_SEQCHANGE_EVENT | 0x100300B | 24 | Enable 1 only for recognized firmware at least 5.4-51, as in vdec_set_properties. |
| CONCEAL_COLOR | 0x1003002 | 28 | v4 layout, packed 8-bit 0x808010 then 10-bit 0x08020010 for Y=16, Cb=Cr=128. Linux derives components from a control. |
| WORK_ROUTE | 0x1017 | 24 | One VPP pipe on IRIS2_1. |
| WORK_MODE | 0x1015 | 24 | Mode 1 for MPEG2, interlaced or at most 1280 by 736 macroblock area. Otherwise mode 2. |
| UNCOMPRESSED_FORMAT_SELECT | 0x1003 | 28 | OUTPUT2, NV12 (2). |
| PLANE_ACTUAL_CONSTRAINTS | 0x201002 | 60 | OUTPUT2, two planes. Stride multiple 128, maximum 8192, height multiples 32 and 16, alignment 256. |
| MULTI_STREAM | 0x1003001 | 28 each | OUTPUT disabled then OUTPUT2 enabled. The inherited 3xx payload has only type and enable. |
| UNCOMPRESSED_FORMAT_SELECT | 0x1003 | 28 | OUTPUT, NV12 UBWC (0x8002). |
| FRAME_SIZE | 0x1001 | 32 | OUTPUT2 after multi-stream, capture height aligned to 32 as in vdec_try_fmt_common (736 for 720 visible). No extra OUTPUT frame-size command. |
| BUFFER_SIZE_ACTUAL | 0x20100C | 28 each | Type then bytes, OUTPUT2 linear followed by OUTPUT UBWC. No BUFFER_ALLOC_MODE packet because the inherited 4xx packetizer rejects it locally. |
| BUFFER_COUNT_ACTUAL | 0x201001 | 32 each | Type, actual and minimum host counts. INPUT 4/4, OUTPUT 32/32, OUTPUT2 32/32. Linux uses the input queue count and VB2_MAX_FRAME for both output ports. |

SET_BUFFERS now sends nonzero SCRATCH, SCRATCH_1 and PERSIST_1 in Linux intbuf_types_6xx order before LOAD_RESOURCES. Each 36-byte packet uses the requested size for both size fields, zero extradata, one buffer and one IOVA. Reconfiguration preserves PERSIST_1. The changed order cannot explain a failure already present at STOP_OPEN.


## Confirmed freeze cause

The coordinator's analysis of minidump `123126-12109-01.dmp` and live Display PnP resources identified the cause of the 1.0.0.7 and 1.0.0.9 freezes. ACPI assigns Venus GSI 206 (0xCE) and MMIO 0x0AA00000 through 0x0ABFFFFF to Epinephrine.sys (`ACPI\VEN_AKAT&DEV_0001`). EpiVenus polls the HFI queues, but previously cleared the A2H and watchdog mask bits before core start. The resulting level interrupt reached `Epinephrine!BddDdiInterruptRoutine`, which returned FALSE without clearing the Venus source. CPU 0 entered an interrupt storm with 10,339,554 ISR calls, ending after approximately 120 seconds in bugcheck 0x133 (DPC_WATCHDOG_VIOLATION).

The 1.0.0.9 OPP 0 probe succeeded with PLL0 0xD8200005, IRIS 0x00100305, wrapper 0x6040000A, firmware version retrieval and PC_PREP error 0. Decode could still trigger the interrupt during session open, before input DMA. The OPP cap remains a separate voltage precaution because the driver makes no MMCX vote. The earlier compressed input corruption and premature unmaps were independent defects.

## Polling fix in 1.0.0.10

- `src/core/venus_regs.hxx` and `src/driver/driver.cxx` set both bits (0x0C) in WRAPPER_INTR_MASK, preserve unrelated bits and verify readback before VIDC_CTRL_INIT. Failure prevents core start. Polling still acknowledges CPU_CS_A2HSOFTINTCLR. Teardown reasserts and verifies the mask before AXI halt and PAS shutdown, including failed core initialization. No path restores an unmasked value. The ACPI assignment remains unchanged.
- `src/cli/epivenusctl.cpp` flushes progress and result lines for piped logs, including successful open and first submission.
- `tests/venus_test.cxx` checks write order, both interrupt bits, unrelated bits, teardown, and ignored mask writes. Version 1.0.0.9 also added the voted zero-readback exception for IRIS_AHB with status polling.

## Earlier Stage 1 hardening

- src/common/epivenus_ioctl.h now uses ABI 4 with property and event data, force and phase bits, decode step, command, message, and close status diagnostics. Use matching CLI and driver. Older clients require updating.
- src/core/venus_regs.hxx rejects high OPPs without opt-in and checks branch enable readback, MVS0 handoff, PLL L, alpha, even output, divider and RUN. The camera Lucid definitions agree on CAL_L at 0x08 with value 0x44, OPMODE at 0x38 and ALPHA at 0x40. SC7280 USER_CTL starts at 1 and the driver enables main and even outputs. The RCG uses parent 3 with HID 5 or 3. OPP 0 comes from videocc, below the 240 MHz minimum listed in the Venus core frequency table.
- The GCC AXI0 and throttle use halt-skip branches at 0x2800c and 0x28010. SF0 GDSC vote 0x7d054, TCU/SF0 votes, MVSC then MVS0 software power, AXI and core clocks then MVS0 HW control are retained. Linux can switch per-session via genpd, with legacy VCODEC0 MMCC control at wrapper +0x94. No evidence supports a new write to wrapper +0x84. Windows still enables the codec domain earlier than Linux. Vote readbacks cannot prove bus liveness or correct TBU routing.
- src/core/venus_elf.hxx and src/driver/smmu_cb10.hxx check the whole aligned CB10 range inside [0x25800000,0xe0000000), require cleanup callbacks, order write-combined initialization and prevent freeing pages on failed unback. Flags 0x1e1 agree with camera. A failed invalid-address unback may retain pages for safety.
- src/core/venus_hfi.hxx fixes H.264 SE left line sizing, separates firmware sizes from 16 KiB reservation rounding, rejects incomplete queue packets, decodes five-word DPB counts and seven-word input crop 0x0700000e, and validates event lengths and IDs. Internal SET_BUFFERS is 36 bytes with one address, no extradata and minimum equal to size. ETB, FTB and uncompressed FBD remain 60, 44 and 100 bytes.
- src/driver/driver.cxx and decode_session.hxx fix buffered submit aliasing, work mode, conceal color, counts, output tags, read-only ownership, EOS, scratch release size, event handling, bounded waits and shutdown. helpers.c allocates all internals before LOAD and START. vdec.c reconfigures output, reallocates scratch while retaining persist, allocates DPBs, sends CONTINUE then queues output. Firmware counts use 32 for both output ports and host pools use codec and firmware minima. DPB tags start at 32. Ten-bit output is rejected. Reconfiguration fails closed if old DPB ownership is unresolved. This can interrupt streams with midstream resolution changes. Mappings stay pinned through PAS shutdown on close. Firmware timeouts cannot bound an unreturning MMIO access or secure call.
- src/cli/epivenusctl.cpp checks ABI, defaults to OPP 0, supports step stops and frame caps, groups ordinary multislice Annex B frames, and propagates submit, drain and close failures. The splitter is a bring-up utility with a first-slice heuristic.
- src/driver/EpiVenus.inf is 1.0.0.11. tests/venus_test.cxx adds wire, sizing, ownership, packing, queue and clock coverage.

## Verification and remaining work

All three requested scripts succeeded with no compiler warnings or errors. x64 ASan passed 394 checks. ARM64 dumpbin scanned 14,038 instructions with zero FP. InfVerif returned VALID. Inf2Cat reported no errors or warnings. SignTool signed the SYS and CAT. Compiled cached Linux decoder formulas matched the eight 720p/1080p progressive split-mode triples. A width/height sweep in increments of ten from 128x96 through the supported bounds matched scratch and scratch1 for 82,973 dimension pairs per codec, one VPP pipe and VB2_MAX_FRAME 32.

Version 1.0.0.11 has only been tested on the host. Confirm on silicon that the Display ISR count stays stable throughout probe, session open, decode and shutdown. On future authorized hardware runs use separate OPP 0 invocations with --step-stop open, load, start, then etb1. The open phase includes init and properties. The etb1 phase can also process sequence change and queue output while awaiting EBD. Then use --frames 1 and --frames 30 with full drain and inspect diag between runs. Breadcrumbs are volatile and cannot survive a hard reset. Host tests do not establish silicon stability, throughput or pixel correctness.
