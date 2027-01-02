# EpiVenus (`spacewar-venus`)

Open-source hardware video decoder and encoder for the Nothing Phone (1) (`spacewar`, Qualcomm SM7325) on Windows 11 ARM64 (22H2 & 26H2 `26300.10253`). Supports up to 4 concurrent H.264, HEVC, and VP9 decode sessions (`NV12`) plus H.264/HEVC hardware encode (`v1.0.0.18`).

## Components

- **`EpiVenus.sys` (`v1.0.0.18`)**: KMDF 1.31 driver for Venus IRIS2_1 managing clocks, SMMU CB10 HLOS + CB14 `CP_NP` ARP mappings (`QcTrEE` `MP_ASSIGN`), PAS 9 firmware authentication, AppContainer-accessible `GUID_DEVINTERFACE_EPIVENUS`, and polled HFI v6 queues.
- **`epivenusctl.exe`**: Diagnostic CLI for hardware probing, elementary stream decoding, multi-session decode tests, and H.264/HEVC hardware encoding.
- **`EpiVenusMft.dll` & `epivenusmft_test.exe`**: Asynchronous D3D11/DXGI-aware (`MF_SA_D3D11_AWARE=1`) Media Foundation Transform (`H264`, `HEVC`, `VP90` -> `NV12`) and verification harness.

## Verification Summary

Live-verified on SM7325 under Windows 11 ARM64 22H2 and 26H2 (`26300.10253`):
- **Bit-exact decode:** CLI, concurrent multi-session, CPU MFT, and D3D11/DXGI NV12 MFT decode paths match FFmpeg byte-for-byte across H.264, HEVC, and VP9, sustaining real-time 1080p60 playback at OPP 1 (240 MHz).
- **Browser D3D11VA & Hardware Encode:** Paired with Akatsuki `epiumd_vk.dll` D3D11VA, Chrome (`chrome.exe`) hardware video decode (`VP9` / `H.264` up to 4K) and 720p H.264/HEVC hardware encode round-trip cleanly with zero clock or GDSC leaks (see [STAGE2.md](STAGE2.md) and [STAGE3_ENC_AUDIT.md](STAGE3_ENC_AUDIT.md)).

## Build

Mount the EWDK (`10.0.28000.0`) at `H:` (or set `EWDK`) with a test-signing certificate in `CurrentUser\My`, then run from the repository root:

~~~powershell
.\tests\build_tests.cmd
.\src\driver\build_epivenus.cmd
.\src\cli\build_cli.cmd
.\src\mft\build_mft.cmd
~~~

Host tests run under x64 AddressSanitizer; ARM64 outputs are written to `build\driver`, `build\cli`, and `build\mft`.

## Install & Firmware Setup

Firmware is not included in this repository. Copy `vpu20_1v.mbn` from your own device to:

```text
C:\Windows\System32\drivers\Firmware\EpiVenus\vpu20_1v.mbn
```
*(Legacy fallback: `C:\ProgramData\spacewar-venus\vpu20_1v.mbn`.)*

From an elevated ARM64 PowerShell prompt in the driver package folder, create the root device once on first install:

~~~powershell
devcon.exe install .\EpiVenus.inf 'ROOT\EPIVENUS'
~~~

To update an existing installation:

~~~powershell
pnputil.exe /add-driver .\EpiVenus.inf /install
~~~

## CLI Usage & MFT Registration

The CLI defaults to OPP 0 (133 MHz) and also supports OPP 1 (240 MHz); the MFT selects OPP 1 with OPP 0 fallback. Use Annex-B inputs for H.264/HEVC and IVF for VP9 (pass `--size WxH` for raw MFT inputs other than 720p).

~~~powershell
.\epivenusctl.exe probe --opp 0
.\epivenusctl.exe decode clip.h264 --codec h264 --out h264.nv12
.\epivenusctl.exe decode clip.hevc --codec hevc --opp 1 --out hevc.nv12
.\epivenusctl.exe decode clip.ivf --codec vp9 --out vp9.nv12
.\epivenusctl.exe diag
.\epivenusmft_test.exe smoke
.\epivenusmft_test.exe decode clip.h264 --codec h264 --direct --out direct.nv12
~~~

Register or unregister `EpiVenusMft.dll` from an elevated native ARM64 PowerShell prompt:

~~~powershell
& "$env:SystemRoot\System32\regsvr32.exe" "$PWD\EpiVenusMft.dll"
.\epivenusmft_test.exe enum
.\epivenusmft_test.exe decode clip.h264 --codec h264 --enum --out registered.nv12
fc.exe /b direct.nv12 registered.nv12
.\epivenusmft_test.exe source-reader "$PWD\clip.mp4" --out reader.nv12

# Unregister before deleting or moving the DLL:
& "$env:SystemRoot\System32\regsvr32.exe" /u "$PWD\EpiVenusMft.dll"
~~~

## License

MIT — see [LICENSE](LICENSE).
