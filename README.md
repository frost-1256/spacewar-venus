# EpiVenus

Hardware video decoding and encoding on Windows 11 ARM64 (**22H2 & 26H2 `26300.10253` live-verified**) for the Nothing Phone (1) (spacewar, Qualcomm SM7325). Supports up to 4 concurrent H.264, HEVC, and VP9 decode sessions to tightly packed NV12 plus H.264/HEVC hardware encode (`v1.0.0.18`).

- **EpiVenus.sys** (`v1.0.0.18`) is a KMDF 1.31 driver for Venus IRIS2_1. It manages clocks, SMMU CB10 HLOS + CB14 `CP_NP` ARP mappings (`QcTrEE` `MP_ASSIGN`), and PAS 9 firmware authentication, then polls HFI v6 queues with the A2H interrupts masked. Device resources and firmware layout are specific to this platform.
- **epivenusctl.exe** drives the device directly for diagnostics, elementary stream decoding, multi-session decode, and H.264/HEVC hardware encoding.
- **EpiVenusMft.dll** is an asynchronous Media Foundation COM decoder. Its worker submits compressed access units to the same driver. **epivenusmft_test.exe** exercises direct activation, registered enumeration and Source Reader.

## Verified on SM7325 (Windows 11 ARM64 22H2 & 26H2 `26300.10253`)

With driver `v1.0.0.18` (Stage 3A+3B: 4-session VPU decode, H.264/HEVC hardware encode via `CB14` `CP_NP` ARP, cached OPB + `METHOD_OUT_DIRECT` dequeue + `GUID_DEVINTERFACE_EPIVENUS` AppContainer SDDL + `OUTPUT_ORDER_DECODE`), all decode paths (CLI, concurrent `multi-test`, direct/enumerated CPU MFT, D3D11/DXGI NV12 MFT, and Akatsuki D3D11VA) matched FFmpeg byte for byte across 41,472,000 NV12 bytes per 1280×720 clip, and 720p H.264/HEVC hardware encode round-tripped cleanly with zero clock/GDSC leaks (see [STAGE3_ENC_AUDIT.md](STAGE3_ENC_AUDIT.md)).

| Codec | Frames | FNV-1a 64 |
| --- | --- | --- |
| H.264 | 30/30 | 0xF476A053B4AA1D11 |
| HEVC | 30/30 | 0x4BCB4A0098269F78 |
| VP9 | 30/30 | 0x82499AC45B745DAD |

At OPP 1 (240 MHz), the CLI decoded 120/120 frames of 1080p60 at **64.3 fps** (WC) / **56.7 fps** (cached) for H.264 and **85.4 fps** for HEVC. `EpiVenusMft.dll` (`MF_SA_D3D11_AWARE=1`, `IMFDXGIDeviceManager` DXGI NV12 output, multi-frame async pipelining) decoded 1080p60 at **45.8 fps** H.264 / **47.6 fps** HEVC (CPU) and **40.0 fps** H.264 (D3D11 NV12), with automatic `regsvr32` / `MFTEnumEx` discovery (`H264`, `HEVC`, `VP90` -> `NV12`). Paired with Akatsuki `epiumd_vk.dll` D3D11VA, live Google Chrome (`chrome.exe`) hardware video decode (`VP9` and `H.264`, up to 4096×2160) passed on SM7325 + Adreno 642L with zero clock/GDSC leaks.

## Build on Windows x64

Mount the EWDK with SDK 10.0.28000.0 and MSVC ARM64 tools at H: or set the EWDK environment variable to its drive. The driver script needs a test code-signing certificate with a private key in the current user's Personal store. Run from the repository root in PowerShell.

~~~powershell
.\tests\build_tests.cmd
.\src\driver\build_epivenus.cmd
.\src\cli\build_cli.cmd
.\src\mft\build_mft.cmd
~~~

The tests use x64 AddressSanitizer. ARM64 artifacts go to build\driver, build\cli and build\mft.

## Install on the target

Use a development device already configured to accept the test-signed driver and trust its signing certificate. Supply stock **vpu20_1v.mbn from your own device**. Firmware is never included in this repository. Place it at **C:\Windows\System32\drivers\Firmware\EpiVenus\vpu20_1v.mbn** (legacy fallback: **C:\ProgramData\spacewar-venus\vpu20_1v.mbn**). Copy the driver package and client binaries to the target. Run elevated ARM64 PowerShell from the folder containing the INF, SYS and CAT.

For a first installation, [DevCon Install](https://learn.microsoft.com/en-us/windows-hardware/drivers/devtest/devcon-install) from the ARM64 WDK creates the root device. Run it only once to avoid duplicate devices.

~~~powershell
devcon.exe install .\EpiVenus.inf 'ROOT\EPIVENUS'
~~~

For an existing root device, use [PnPUtil](https://learn.microsoft.com/en-us/windows-hardware/drivers/devtest/pnputil-command-syntax) to update the driver.

~~~powershell
pnputil.exe /add-driver .\EpiVenus.inf /install
~~~

## Decode and register

Run from a permanent administrator-controlled folder containing both clients, the DLL and test media. The CLI defaults to OPP 0 (133 MHz). OPP 1 (240 MHz) is also supported. The MFT tries OPP 1 then OPP 0.

~~~powershell
.\epivenusctl.exe probe --opp 0
.\epivenusctl.exe decode clip.h264 --codec h264 --out h264.nv12
.\epivenusctl.exe decode clip.hevc --codec hevc --opp 1 --out hevc.nv12
.\epivenusctl.exe decode clip.ivf --codec vp9 --out vp9.nv12
.\epivenusctl.exe diag
.\epivenusmft_test.exe smoke
.\epivenusmft_test.exe decode clip.h264 --codec h264 --direct --out direct.nv12
~~~

Use Annex-B for H.264 and HEVC, and IVF for VP9. For raw MFT inputs other than 720p, supply the dimensions with --size, for example --size 1920x1080.

Register in elevated native ARM64 PowerShell. Wait for registration to finish before running enum.

~~~powershell
& "$env:SystemRoot\System32\regsvr32.exe" "$PWD\EpiVenusMft.dll"
.\epivenusmft_test.exe enum
.\epivenusmft_test.exe decode clip.h264 --codec h264 --enum --out registered.nv12
fc.exe /b direct.nv12 registered.nv12
.\epivenusmft_test.exe source-reader "$PWD\clip.mp4" --out reader.nv12
~~~

Source Reader may select a different decoder. Check the reported selection. To unregister before removing or relocating the DLL, run the following.

~~~powershell
& "$env:SystemRoot\System32\regsvr32.exe" /u "$PWD\EpiVenusMft.dll"
~~~

See [Stage 2](STAGE2.md) for registration details and verification steps. Project code is distributed under the [MIT License](LICENSE).
