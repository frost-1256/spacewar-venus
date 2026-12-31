# EpiVenus 1.0.0.12 and Stage 2

On SM7325, driver 1.0.0.12 and both MFT activation paths decoded all 30 frames of each H.264, HEVC and VP9 720p clip byte for byte against FFmpeg. ARM64 smoke passed. See the [silicon results](README.md#verified-on-sm7325) for hashes and driver throughput.

## Registration and dequeue changes

On the tested Windows 11 device, MFTEnumEx omitted the user-mode COM decoder registered with flags 0x6. This driver exposes no KSCATEGORY_VIDEO_DECODER interface. Changing MFTFlags to 0x2 enabled discovery and decoding for all three codecs. DllRegisterServer and the enumeration client now use only MFT_ENUM_FLAG_ASYNCMFT (0x2). Hardware decoding still runs through EpiVenus.sys.

The worker already used a zero timeout during input. It now also skips DEC_DEQUEUE when DEC_SUBMIT reports no ready frames. Drain starts with a zero-timeout poll. Only an empty drain poll enables a 10 ms driver wait, with a five-second inactivity limit and no user-mode sleep. Each delivered frame resets the wait. The ARM64 MFT rebuild and all 509 ASan checks passed without warnings. Automatic registration and the revised worker's throughput still need a device run.

## Changes

- `src/driver/EpiVenus.inf` bumps the package to 1.0.0.12. IOCTL ABI stays at 4.
- `src/driver/decode_session.hxx` and `src/driver/driver.cxx` treat 0x01001000–0x01001FFF as informational on EBD/FBD only, track the last code and count, and complete the input. Empty output returns to firmware without entering the frame FIFO, subject to read-only reference release and EOS. Session errors still fail. The cached Linux hfi_msgs.c returns buffer completions and hfi_helper.h names 0x01001001 through 0x01001004. It gives no specific meaning for 0x01001005. VP9 passed with this handling, though the precise firmware meaning is undocumented in that reference.
- The same driver code polls IFACEQ with at most 80 stalls of 25 microseconds per wait, then sleeps. KeQueryInterruptTimePrecise tracks elapsed time, including the first reconfiguration window. The fallback sleep can still overshoot on a coarse system timer. No FPS gain is assumed.
- `src/cli/epivenusctl.cpp` and `src/common/frame_split.hxx` share raw Annex-B and IVF parsing with the MF client. VP9 uses a 32-byte IVF header and 12-byte frame headers and preserves superframes. The CLI defaults to OPP 0 and permits OPP 1 without forcing.
- `src/mft/mft_core.hxx` implements avcC/hvcC and Annex-B conversion, parameter sets at the first keyframe, timing tags for reordered frames, event state and NV12 geometry. `src/mft/mft_win.hxx` supplies shared MF types and buffer helpers.
- `src/mft/venus_mft.cpp` and `src/mft/EpiVenusMft.def` implement the async COM decoder, worker, shutdown, event delivery, flush/drain and registration for H264, HEVC and VP90 to tight NV12. CLSID is `{37E89DF6-2D84-4720-9524-4569D4F02F8A}`. The worker tries OPP 1 then OPP 0. The SDK has no METransformStreamChanged event. Following [Microsoft's asynchronous MFT protocol](https://learn.microsoft.com/en-us/windows/win32/medfound/asynchronous-mfts), METransformHaveOutput leads to MF_E_TRANSFORM_STREAM_CHANGE with MFT_OUTPUT_DATA_BUFFER_FORMAT_CHANGE. The decoder holds the frame and signals output again after type negotiation.
- `src/mft/epivenusmft_test.cpp` provides smoke, enum, decode and source-reader modes. `src/mft/build_mft.cmd` builds both binaries with /W4 /WX. `tests/venus_test.cxx` adds completion, empty-buffer, IVF, conversion, timing, event and geometry checks.

## Local verification

| Command | Result |
| --- | --- |
| tests\build_tests.cmd | x64 ASan, 509 passed, 0 failed |
| src\driver\build_epivenus.cmd | ARM64 Release, 14,120 instructions, 0 floating point. InfVerif VALID, Inf2Cat 0 errors and 0 warnings. SYS and CAT test-signed in build/driver |
| src\cli\build_cli.cmd | ARM64 Release, build/cli/epivenusctl.exe |
| src\mft\build_mft.cmd | ARM64 Release, build/mft/EpiVenusMft.dll and epivenusmft_test.exe. Dumpbin confirmed AA64 for both and DllGetClassObject, DllCanUnloadNow, DllRegisterServer and DllUnregisterServer |

Temporary x64 builds passed COM smoke for all three types, including unlock, flush, restart and drain. Direct decoding without the device returned 0x80070002. A simulated IOCTL backend forced OPP 1 failure, OPP 0 success, a resolution change and a crop change. All six synthetic frames matched the expected 552,960 bytes through EOS. Source Reader on the host decoded a six-frame 320x192 H.264 MP4 to 552,960 bytes matching FFmpeg, FNV1a64 0x80D9E7ACAA2F2D55. That run validates the harness only. EpiVenus selection was unconfirmed.

## Device regression checks

Use native ARM64 PowerShell with the test-signed 1.0.0.12 driver already installed. Place both executables, the DLL and the test media together in a trusted directory. Use the actual media filenames. The raw Annex-B client defaults to 1280x720 at 30 fps. Pass --size WxH for other dimensions. IVF supplies dimensions.

~~~powershell
.\epivenusctl.exe decode test_720p.ivf --codec vp9 --opp 0 --out vp9-driver.nv12
.\epivenusctl.exe decode test_720p.ivf --codec vp9 --opp 1 --out vp9-opp1.nv12
.\epivenusmft_test.exe smoke
.\epivenusmft_test.exe decode test_720p.h264 --codec h264 --direct --out h264-direct.nv12
.\epivenusmft_test.exe decode test_720p.hevc --codec hevc --direct --out hevc-direct.nv12
.\epivenusmft_test.exe decode test_720p.ivf --codec vp9 --direct --out vp9-direct.nv12
fc.exe /b vp9-driver.nv12 vp9-direct.nv12
~~~

Compare each output with the corresponding FFmpeg NV12 reference too. Use the [1.0.0.12 reference hashes](README.md#verified-on-sm7325) for the same 30-frame clips. Record FPS, frame counts and close diagnostics at both OPPs.

For machine-wide registration use an elevated native shell and a permanent, administrator-controlled DLL location. Wait for successful registration before enumeration.

~~~powershell
& "$env:SystemRoot\System32\regsvr32.exe" "$PWD\EpiVenusMft.dll"
.\epivenusmft_test.exe enum
.\epivenusmft_test.exe decode test_720p.h264 --codec h264 --enum --out h264-enum.nv12
fc.exe /b h264-direct.nv12 h264-enum.nv12
.\epivenusmft_test.exe source-reader "$PWD\test.mp4" --out reader.nv12
~~~

Check for confirmed EpiVenus selection before attributing Source Reader results to the hardware. IVF through Source Reader requires an installed source handler. Direct VP9 mode reads IVF itself. To remove registration after testing, run the following before removing the DLL.

~~~powershell
& "$env:SystemRoot\System32\regsvr32.exe" /u "$PWD\EpiVenusMft.dll"
~~~
