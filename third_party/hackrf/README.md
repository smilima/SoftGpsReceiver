# HackRF driver for Windows

`windows_x64/` holds the two DLLs that live mode needs for a HackRF One. Git keeps them, so every copy of the project
has them. The build copies them next to the programs (`gnss_copy_dlls` in `CMakeLists.txt`), and the programs load them
when live mode starts.

| File | What it is | Version | Licence |
|---|---|---|---|
| `hackrf.dll` | libhackrf, the HackRF host library, built with MinGW from the HackRF sources | 2026.01.3 release, built 6 Nov 2026 | BSD 3-clause, `LICENSE-libhackrf.txt` |
| `libusb-1.0.dll` | libusb, through which libhackrf reaches the radio: the build that UHD 4.11 installs | 1.0.29 | LGPL 2.1, `COPYING-libusb.txt` |

Both are unmodified builds of the projects' own code:

* HackRF: <https://github.com/greatscottgadgets/hackrf>
* libusb: <https://github.com/libusb/libusb> (tag `v1.0.29`)

To build `hackrf.dll` again, follow *Getting hackrf.dll* in the main README, then replace the file here.
