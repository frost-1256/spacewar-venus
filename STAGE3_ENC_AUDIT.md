# Stage 3 encoder audit — SM7325 IRIS2_1, HFI v6

**Fix 1.0.0.18, 2026-12-31 — CONFIRMED LIVE ON SM7325 SILICON.** The root cause of the first-frame hard reset was the encoder's ARP buffer (HFI INTERNAL_PERSIST). The previous package allocated it as ordinary HLOS memory, whereas Qualcomm's Nothing Phone kernel requires CP_NON_PIXEL (`CB14`, `VMID 11`) ownership for this one buffer even on nonsecure encode, and the old HLOS VCM rejected `CB14` (`flags=0x40`). With dedicated `CB14` `CP_NP` VCM + QcTrEE SiP `MP_ASSIGN` (`VMID 3 -> 11`) + clean reclaim (`11 -> 3`), `EpiVenus.sys v1.0.0.18` passed full SM7325 hardware verification:
- `props`: `CBmask=0x0C00/0x7C00`, `RC=0`
- `intbufs` / `load` / `start` / `ftb`: **`CBmask=0x4C00/0x7C00`**, `RC=0`, `close=0x00000000`, `ownedGCC=0x0 ownedVidCC=0x0 ownedGDSC=0x0`
- H.264 720p HW encode (OPP 0, 133 MHz): 1-frame `0.034 s (29.7 fps)` + 30-frame `30/30 packets in 0.931 s (32.2 fps)`, `NALs[sc=32 sps=1 pps=1 idr=1]` → HW decode roundtrip `30/30 frames (39.5 fps)`, `Center pixel YUV=(107, 202, 223)`, `tagMismatches=0`
- HEVC 720p HW encode (OPP 0, 133 MHz): 30-frame `30/30 packets in 0.927 s (32.4 fps)`, `NALs[sc=63 vps=1 sps=1 pps=1 idr=2]` → HW decode roundtrip `30/30 frames (45.9 fps)`, `Center pixel YUV=(107, 201, 221)`, `tagMismatches=0`
- Regressions: `multi-test` (concurrent H.264 + VP9) `PASS` (bit-exact FNV1a64 match), `epivideotest --vp9 --h264 --hevc` `14/14 PASS`, final `diag` zero clock/GDSC leaks.

## Evidence and provenance

* The supplied .17 tests establish successful single, simultaneous and D3D11VA decode, including bit-exact multi-test and 14/14 D3D11VA. H.264 1280×720, 30 Hz, 4 Mb/s, GOP 30, mode 2, OPP 0 reaches INIT, properties, internal buffers, LOAD and START (33 commands, 5 messages, MVS0 0x00226802). Four FTBs reach 37/5 after 50 ms with the initial SFR, CBmask 0x0C00/0x7C00. Closing then gave 1117 with no remaining owned clock masks. Full --no-req-sync reset inside the first submit. Kernel-Power 41 without a new dump or bugcheck cannot identify the faulting component. The boundary includes CPU copying, command publication, firmware processing and the first actual encoder DMA. FTB acceptance does not exercise all of those.
* Phone kernel reference [LineageOS Nothing SM7325, techpack/video/msm/vidc](https://github.com/LineageOS/android_kernel_nothing_sm7325/tree/f431f6e1365312ed0bdd1ab1a5575ce57b5532f6/techpack/video/msm/vidc), in particular [msm_smem.c](https://github.com/LineageOS/android_kernel_nothing_sm7325/blob/f431f6e1365312ed0bdd1ab1a5575ce57b5532f6/techpack/video/msm/vidc/msm_smem.c#L304-L397), msm_vidc_common.c, msm_vidc.c, msm_vidc_platform.c, msm_vidc_clocks.c, msm_vidc_buffer_calculations.c, msm_venc.c, vidc_hfi.h, vidc_hfi_helper.h and hfi_packetization.c. Local silicium/review-storage/spacewar.dts lines 18939–19002 match Yupik, vpu20_1v and the subject SID ranges.
* Linux references at f69035c81d74357401522b7e4275fa6d7f482a85, [Venus](https://github.com/torvalds/linux/tree/f69035c81d74357401522b7e4275fa6d7f482a85/drivers/media/platform/qcom/venus) venc.c, helpers.c, hfi_cmds.[ch], hfi_helper.h, hfi_msgs.h, hfi_plat_bufs_v6.c, hfi_venus.c, pm_helpers.c, core.c, firmware.c and [Iris](https://github.com/torvalds/linux/tree/f69035c81d74357401522b7e4275fa6d7f482a85/drivers/media/platform/qcom/iris) iris_hfi_gen1_{command,response}.c, iris_hfi_gen1_defines.h, iris_vpu_buffer.c. Comparison is of defined wire fields and source policy. No live capture of the phone's packets was available.
* Local stock-rom/vx/firmware/vpu20_1v.mbn, 2,029,684 bytes, SHA-256 19bef021d17b2041cfd6d1c509b7b501bb1f24ec87f6f79730e6cc80580c304c. ELF32 machine 94 (Xtensa), QC video-firmware.1.0-89258cd25b8bda8488bc21aa7aec01aa8ac7ead5. Static string extraction in build/audit/fw.txt identifies venus_venc_hal.c, venus_venc_vspap.c, venus_venc_vppsg.c, the encoder host driver, encoder-specific WORK_MODE, WORK_ROUTE and plane handlers, single-buffer and scratch-size checks, ETB size/offset/allocation validation, 4096 alignment on offset/extradata, EBD error return, PERSIST release, VPP/VSP enable, bitstream acquisition and BSE watchdog diagnostics. These are possible paths in the image, not a runtime log or a decoded SID trace. No proof that this file is byte-identical to the deployed image.
* Independent corroboration on a **different** Iris2 system with a different firmware and HFI generation [SM8475 first-frame cold reset and protected ARP follow-up](https://kernelthread.org/t/20261213202621.158194-1-dev%40farias.me). Successful protected ARP testing there strengthens the hypothesis without establishing an SM7325 result.

## Memory domains and correction

1. msm_vidc_common.c msm_comm_set_persist_buffers registers PERSIST and/or PERSIST_1 according to requirements. msm_smem.c lines 304–333, 376–396 explicitly include encoder PERSIST in the secure heap condition independent of SMEM_SECURE, choose CP_NON_PIXEL, and mark it secure. Lines 576–609 substitute PERSIST_1 **only for local context-bank selection**. This selects the DTS secure_non_pixel_cb (mask 0x480, VMID 11). Wire type remains 4. Iris Gen1 maps BUF_ARP to 4 and BUF_PERSIST to 5. Upstream Venus helpers.c intbufs_set_buffer uses generic DMA allocation, so copying its buffer sizes alone misses this vendor rule.
2. The local silicium/woa-kodiak/Drivers/SOC/System/SMMU/qcsmmu7325.inf CTXI and S2CB lines 157–165 and 217–233 match the supplied Windows VIDEO client 4. CB10 HLOS SID 0x2180 mask 0x20 covers 0x2180/0x21A0. CB11 HLOS_P 0x2187 has no mask. CB12 CP_PIXEL 0x2183, CB13 CP_B 0x2181 mask 4 (also 0x2185), CB14 CP_NP 0x2184 mask 0x20 (also 0x21A4). The kernel's secure-stream mappings for output, scratch, scratch_1 and scratch_2 apply to secure buffers. No analogous forced protection of normal bitstream output or reference images was found. No evidence justifies associating CB12/13. An active mask reports provider activation, not a SID observed on the bus.
3. In spacewar-camera/epicam/build/obj/ref/win/qcsmmu7325.asm (RVAs), MMUI VcmCreate +0x50 reaches 0x2B130, checks mutually exclusive VM flags at 0x2A610 and stores flags at VCM+0x38. VcmAssoc +0xA0 reaches 0x2F6A0. At 0x2F8C4–0x2F8F8 it tests bank+4 against VCM+0x38, with an exception for HLOS flag 4. 0x2FA2C–48 compares existing bank classes. The .17 VCM created with flags zero cannot satisfy CB14 flag 0x40. 0x2A470–0x2A4F4 translates 4/8/16/64 to VMIDs 3/9/10/11. The CB14 VCM flag is **0x40**, not VMID 11.
4. VcmBack's secure test at 0x2E424 calls 0x2A568. Through 0x2BCF0, 0x2C144–0x2C278 and 0x16170, the provider shares translation pages (level/span calculations at 0x16318–98, CP read, HLOS RW). The payload PFNs need an independent RW transfer. Local qcpil.sys 0xEABC/0xEDF8–FC supplies SiP ID 0x02000C16 and parameter ID 0x1117. 0xEBB0 checks result word 0 for 1. QcTrEE.sys 0x1EBA4 identifies MP_ASSIGN. The [Linux SCM implementation](https://github.com/torvalds/linux/blob/f69035c81d74357401522b7e4275fa6d7f482a85/drivers/firmware/qcom/qcom_scm.c#L1236-L1340) and local spacewar-modem RMTFS driver corroborate the descriptor layout. The actual hypervisor on this phone may still reject this operation.
5. .18 lazily creates a distinct CP_NP VCM on CB14 only at encode internal registration. MP_VIDEO_VAR remains CP [0,0x25800000), NP [0x01000000,0x25800000), ordinary VCM [0x25800000,0xE0000000). This matches DTS pools and the SC7280 Venus configuration. MP_VIDEO_VAR declares ranges and does not transfer physical ownership. The driver reserves 0x34000 bytes for a 204800-byte ARP, checks its contiguous private MDL below 4 GiB, clears and flushes the WC mapping, removes the CPU VA, backs the dedicated reservation and verifies its entire range. A separate descriptor page carries the 16-byte extent, 4-byte source and 24-byte destination at offsets 0,64,128. SCM grants VMID 11 RW from HLOS 3. Only successful completion permits SET_BUFFERS. No HLOS fallback. The existing reserved0 mask is refreshed. Other pools remain in the HLOS VCM.
6. END confirmation or PAS shutdown precedes unmapping. Failed/omitted STOP sequencing used to leave ok true when sendHfiStop was false and the session had no recorded error, allowing premature unmap after a timeout. Unconfirmed sessions now retain mappings. Cleanup unbacks ARP, reclaims 11 → 3 with normal HLOS permissions and only then frees pages. Partial slots are tracked without releasing an unregistered buffer. Uncertain transfer completion is treated as requiring reclaim. Failure to unback or prove reclaim retains pages and can leave shutdown incomplete until retry or reboot. Failed CB14 deactivation/disassociation/free also stops teardown. No secure page can be freed through the ordinary release helper while reclaim is pending. The driver does not expose an arbitrary physical address or VMID to callers.

## Submit, completion and close

[Windows direct IOCTL layout](https://learn.microsoft.com/en-us/windows-hardware/drivers/kernel/buffer-descriptions-for-i-o-control-codes) and [KMDF retrieval](https://learn.microsoft.com/en-us/windows-hardware/drivers/ddi/wdfrequest/nf-wdfrequest-wdfrequestretrieveoutputbuffer) support this use. The 32-byte header is snapshotted from the first buffer. The second buffer is the MDL described by OutputBufferLength, read-only to this operation. Both outLen and the retrieved size must cover dataBytes. The synchronous request remains live under HwLock at PASSIVE_LEVEL. Pure EOS skips retrieval and uses an allocated input slot with zero filled length. No DMA points at user pages. The [contiguous MDL contract](https://learn.microsoft.com/en-us/windows-hardware/drivers/ddi/wdm/nf-wdm-mmallocatepagesformdlex) with zero SkipBytes and REQUIRE_CONTIGUOUS_CHUNKS is checked again by walking PFNs.

Original listing preserved locally as build/audit/v17.asm. At VA 0x140008D24–8D4C the WDF input minimum is 0x20, the two Q registers copy the header and FMOV w8,s16 extracts dataBytes as bits. 8D54–8D90 compares the size, calls the WDF output entry at +0x870, and checks NTSTATUS. 8DB8–8DD0 locks and passes the MDL VA in x3, length x4, header x2 and failure pointer x5. SubmitEncodeInputLocked starts 0x140012E90. The pack call is 0x140013104, DMB SY at 13110. Row copies at 0x14000F68C/6D0/730/76C/7D4/85C call memcpy, UV padding uses byte stores. The unaligned STUR at 13288 clears marks on the normal stack. ETB base SP+0x58, allocation/filled pair SP+0x7C, offset/tag SP+0x84, IOVA SP+0x8C, zero tail SP+0x90, SendHfiCmd 132D8, drain 13354. Rebuilt .18 listing starts submit at 0x1400136A0 with pack 138F0, barrier 138FC and ETB send 13AB8. No FP arithmetic or direct user pointer as device address was found.

Pack bounds even dimensions to 128–4096 by 96–2176. Tight Y 921600 + UV 460800 = 1382400. Y ends at 942080 after 16 replicated rows, UV spans 471040 including eight replicated rows. Packed end 1413120, capacity 1425408 including 12288 guard bytes. For even heights align(h/2,16) equals align(h,32)/2. Positive signed stride and downstream u32 have identical bytes. The max geometry fits 32-bit byte counts. Tests cover a deliberately unaligned source and a one-byte-short destination.

WriteQueue orders command bytes before the producer index and doorbell. ReadQueue bounds queue length, indices, word alignment, available words, wrap and destination before copying. DrainMsgQueueLocked handles at most 256 packets per pass and routes by session. EBD needs 36 bytes. The old code could release a reused IOVA on a stale tag or satisfy the wait with a tag alone. .18 requires both for synchronous submit. The compressed FBD fixed prefix is 72 bytes, with error/flags at 20/24, offset/alloc/filled at 40/44/48, input/output tags at 52/56, picture at 60 and IOVAs at 64/68. The slot must be queued with matching output tag and IOVA. Subtraction bounds the payload against the registered size and dequeue checks mapping and caller capacity. These response checks happen after hardware has begun work.

Close previously treated every empty non-EOS FBD as recyclable, including returns while waiting for STOP. The driver could put buffers straight back into a stopping session. .18 marks only that encoder closing, sends FLUSH_ALL (16 bytes, 0x211008, sid, 0x1000004) if started with outstanding buffers, validates the matching flush type/status, suppresses recycling through STOP, then releases resources, registered buffers and END. Other sessions continue to dispatch. Error 1117 alone does not distinguish STOP, release, END or shutdown failure. A zero final clock mask only proves clock cleanup. Verify this separately with --stop-at ftb.

## Encoder wire comparison

All numbers below are 32-bit little-endian words. Substitute the session ID and DMA addresses at runtime. SESSION_INIT is [20,0x10007,sid,1,2] for H.264. Each single property starts [bytes,0x11001,sid,1,id]. Payloads are complete for the reported run, including zero fields. The Linux packetizers implement different subsets, so identical struct layouts do not imply identical driver policy. V refers to Venus hfi_cmds.c and venc.c, I to Iris Gen1, Q to Qualcomm msm-vidc.

| Property ID (hex) | Bytes | Payload in order | Source comparison |
|---|---:|---|---|
| 1002 plane actual |44|1,2,1280,736,1280,368|V helpers and I set_stride. Q uses a variable plane tail.|
| 1001 frame size, twice |32 each|1,1280,720 then 2,1280,720|V sets both visible. I uses negotiated source/destination, Q uses input/output dimensions. Storage padding is separate.|
| 1003 format |28|1,2|V/I linear NV12. 0x8002 requires tiled UBWC pixels and metadata.|
| 2002 cores |24|1|Core 1 mask, V/I layout.|
| 1015 work mode |24|2|V/Q two-stage. Mode 1 is optional.|
| 1017 work route |24|1|Added in .18. Q msm_vidc.c calls decide_work_route after work mode. msm_vidc_clocks.c:1179–1239 hardcodes 1 on IRIS2_1. The firmware has an encoder pipe handler and override strings. No proof the omitted default caused the reset.|
| 2001 frame rate |28|2,1966080|V/I/Q output, Q16.|
| 200501E VUI |32|1,1,1000000000|V timing policy, H.264 only.|
| 2005002 entropy |28|2,1|V/I CABAC model 0, H.264 only.|
| 2005003 deblock |32|3,0,0|V/Q all boundaries, zero offsets, H.264 only.|
| 2005025 transform |24|1|V/Q H.264 8×8 transform.|
| 2006002 IDR period |24|1|Q msm_venc.c:2436 sets 1. V uses 0 in its H.264 path. Both are single words.|
| 2006003 intra period |28|29,0|V/I P and B counts.|
| 2005004 rate control |24|0x01000003|V/I VBR CFR, CBR CFR would be 0x01000005.|
| 2006001 bitrate |28|4000000,0|V/I bitrate then layer.|
| 2006008 inline sequence |24|1|V/I enabled unless NO_INLINE_HDR.|
| 2005009 QP range v2 |84|0x0A0A0A,255,7,0,0,0,0x333333,255,7,0,0,0,0,0,0,0|V/I packing and Q quantization_range, 2×24 bytes plus 16 reserved.|
| 1005 profile/level |28|4,0x1000|H.264 High 4.1. HEVC uses 1,0x40 at this size.|
| 2005016 AUD |24|0|V/Q disabled.|
| 201001 buffer count, twice |32 each|1,4,4 then 2,4,4|V 4xx/6xx and I type, actual, min host.|
| 2006004 request sync |20|empty|Only for later requested keyframes. Absent on frame 0. .18 also avoids forwarding the compressed SYNCFRAME indication on raw input. The reproducer already had flags 0.|

The firmware accepts a linear input plane description. No evidence requires encoder constraints, VDEC bit depth or colour-space properties, dynamic allocation mode, a nonzero B-frame capability, intra refresh, LTR or hierarchical P for this stream. V gates several of these by controls. I has a BUFFER_SIZE_ACTUAL handler selected by platform tables, including an OUTPUT2 zero-size path. That is not a universal input/output requirement. The stock image contains an encoder OUTPUT2 unsupported diagnostic. Q and V support the ordinary path without forcing that pair. .18 keeps the existing counts and allocation lengths. No firmware GET_PROPERTY dependency was introduced.

### Buffers and frame 0

SET_BUFFERS is [36,0x11002,sid,type,size,0,size,1,iova] per V and Q create_pkt_cmd_session_set_buffers. Extra data size is zero, minimum equals advertised size. The one-word address is for an internal buffer. The input and output pools are mapped but are supplied by ETB/FTB, not four additional SET_BUFFERS each.

| Type | Registered bytes | .18 mapping |
|---|---:|---|
| SCRATCH 6 | 9,215,744 | HLOS, mode 2 three bins |
| SCRATCH_1 7 | 8,802,176 | HLOS control, MV, RC, lines, statistics |
| SCRATCH_2 8 | 5,804,032 | HLOS reconstructed UBWC references, no separate host plane packet |
| PERSIST 4 | 204,800 | CB14 CP_NP only, 212,992 bytes backed |
| Input 1 | 1,425,408 each | four HLOS WC mappings |
| Output 2 | 1,769,472 each | four HLOS WC mappings |

V hfi_plat_bufs_v6.c derives one reference at zero B frames and one VPP pipe here. The driver conservatively computes bitstream/scratch with aligned dimensions and RC-off allowance even while configuring VBR. V's four reference slots exceed Q's two for this simple nonrotated case. I maps BIN/SCRATCH_1/SCRATCH_2/ARP onto these classes. The Q col_rc_buf_size at msm_vidc_buffer_calculations.c:1635,1702 uses 16×16 macroblocks even for HEVC. .17 used 32×32 HEVC LCUs there. .18 raises HEVC SCRATCH_1 from 2761168 to 2827216 at 1280×736 and 5362960 to 5507344 at 1920×1088. H.264 sizing is unchanged. This difference cannot explain the H.264 reset.

* FTB [44,0x211005,sid,0,0,1769472,0,slot,out_iova,0,0]. V/I use an index or client tag. Q defines the same slot, though its builder does not explicitly populate output_tag. No host extradata.
* ETB [64,0x211004,sid,0,0,1,0,0,0,1425408,1413120,0,1,in_iova,0,0]. First timestamp is the driver's token 1 corresponding to caller timestamp 0. The 12-byte session header precedes view 0, timestamp high/low, flags, two marks, allocation at +36, filled at +40, offset +44, input tag +48, packet +52, extra +56 and data +60. V hfi_cmds.h:157–172, I uncompressed packet and Q vidc_hfi.h:416–433 all include the last word. 60 bytes is wrong for this encoder. I uses zero marks. Q writes 255 to both and explicitly labels them unused. Q writes extradata size in the final word. Buffer tags, timestamps, IOVAs and actual lengths are per-client values. No ordering change from the decoder's distinct compressed layout was imported.

### Power and remaining uncertainty

The DTS lists MVSC and MVS0 AXI, core, vcodec and interface clocks, 133/240/335/424/460 MHz and CNOC/DDR interconnects. The driver enables the GCC/VIDEO_CC path, powers MVS0 in software, enables AXI/core then sets HW_CONTROL, as in the V pm_helpers.c poweron_coreid handoff. The Linux legacy wrapper fallback and genpd paths are alternatives. The DTS preset is zero at offset 0xB0088, implemented here. No evidence warrants an extra write to 0x0AAB0084 or permanently forcing software mode. The .17 readback 0x00226802 shows bit 1 set. Q defaults ordinary encode to work mode 2, uses mode 1 for low latency, and skips BSE/VPP delay setup for encoders. The UBWC system override 7/8 channels/MAL 32/bank bit 14 matches the Yupik LPDDR4/4X override, while the LPDDR5 default is 15. The image and device DDR configuration should be checked if faults persist. No observed fault establishes a missing MMNOC vote, OPP minimum, DDR mismatch or alternative SID. Clock readback does not measure transient rail droop or bandwidth. No timing or power workaround is included.

## Local verification and release

All four scripts ran locally with /W4 /WX and exited 0. Logs are in build/audit. No deployment, SSH or push was performed.

| Command | Result |
|---|---|
| tests\build_tests.cmd | x64 ASan, 801 checks passed, 0 failed |
| src\driver\build_epivenus.cmd | ARM64, 20749 instructions, 0 FP arithmetic, 622 instructions using SIMD registers under tests/check_no_fp.py. MOV/FMOV bit transfers and SIMD copies are counted separately. InfVerif VALID, Inf2Cat no errors or warnings. |
| src\cli\build_cli.cmd | BUILD_CLI_OK |
| src\mft\build_mft.cmd | BUILD_MFT_OK |

ABI version remains 5. No public header changes for .18. Tests pin DIAG 720, INFO 72, DEC_OPEN_OUT 72, DEC_SUBMIT_IN 32, DEC_DEQUEUE_OUT 80 and ENC_SUBMIT_IN 32 bytes. Additional tests cover the exact first ETB and FTB, 720p padding, stale EBD, flush/recycle, VM range endpoints, assignment and reclaim descriptors, illegal ownership transitions, unconfirmed END and HEVC sizes. Host tests do not exercise QcTrEE, SMMU, clocks or firmware execution.

build/driver contains DriverVer 12/31/2026,1.0.0.18. Both SYS and CAT have CN=spacewar test signatures. Get-AuthenticodeSignature reports the local chain ends at an untrusted root. No machine trust changes were made. SHA-256 values for this build follow.

* EpiVenus.sys 4714F795F94D7A386E6A06C689666F10386968AF77B97886D55DC06E7C740796
* epivenus.cat A9E2CF59B274770F24752B7C5E7E11B72537F6DE3FF16507A25299041B030B23

## Recommended SM7325 verification

Run only on a recoverable test device after confirming .18 is loaded and the test signer is accepted. Save work first. The first real ETB could still reset the phone. Run one command at a time from the CLI directory, saving diagnostics off-device before advancing. Stop at any failure, unexpected mask, firmware error, incomplete teardown or reset. Never retry by falling back to HLOS PERSIST.

~~~powershell
.\epivenusctl.exe info
.\epivenusctl.exe diag
$enc = @('encode','--pattern','--codec','h264','--size','1280x720','--fps','30','--bitrate','4000000','--gop','30','--opp','0','--work-mode','2','--no-req-sync')
.\epivenusctl.exe @enc --stop-at props
.\epivenusctl.exe @enc --stop-at intbufs
.\epivenusctl.exe diag
.\epivenusctl.exe @enc --stop-at load
.\epivenusctl.exe @enc --stop-at start
.\epivenusctl.exe @enc --stop-at ftb
.\epivenusctl.exe diag
~~~

At props expect the original 0x0C00/0x7C00 on this phone. From intbufs through ftb require **0x4C00/0x7C00** with CB14 added. Inspect the pre-close report and post-close closeStatus, ownedGCC, ownedVidCC and ownedGDSC. All close and ownership fields should be zero after shutdown. The mask is the last active snapshot. An intbufs failure localizes the problem before ETB. Capture LastNT, RawErr, last property, event, SFR and mask. The displayed FSR is CB10 only. Do not infer CB14 health from FSR=0.

~~~powershell
.\epivenusctl.exe @enc --frames 1 --out frame0.h264
.\epivenusctl.exe diag
.\epivenusctl.exe @enc --frames 30 --out enc30.h264
.\epivenusctl.exe diag
.\epivenusctl.exe decode enc30.h264 --codec h264 --opp 0 --frames 30
.\epivenusctl.exe encode --pattern --codec hevc --size 1280x720 --fps 30 --bitrate 4000000 --gop 30 --opp 0 --work-mode 2 --frames 30 --out enc30.hevc
.\epivenusctl.exe decode enc30.hevc --codec hevc --opp 0 --frames 30
.\epivenusctl.exe multi-test test_720p.h264 test_720p.ivf --opp 0 --verify-seq
.\epivideotest.exe --vp9 --h264 --hevc
.\epivenusctl.exe diag
~~~

Require successful EBD, nonempty Annex-B with SPS/PPS and IDR (plus VPS for HEVC), EOS, clean close, correct decoded frame count, identical multi-session hashes and the prior 14/14 regression result. Packet count may include codec headers. If a reset persists, obtain a platform reset reason, SMMU SID/FAR/FSR and firmware watchdog/SFR evidence before further ETBs. Only after a stable baseline, isolate OPP or work mode with these optional single-variable checks.

~~~powershell
.\epivenusctl.exe encode --pattern --codec h264 --size 1280x720 --fps 30 --bitrate 4000000 --gop 30 --opp 1 --work-mode 2 --no-req-sync --frames 30 --out opp1.h264
.\epivenusctl.exe encode --pattern --codec h264 --size 1280x720 --fps 30 --bitrate 4000000 --gop 30 --opp 0 --work-mode 1 --no-req-sync --frames 30 --out mode1.h264
~~~
