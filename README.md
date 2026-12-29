# Lenovo Y900 13 (TB522FU) / Mojito

Experimental board support for the SM8750P and arm64e XNU on macOS 27.3
(26C5035r). This source tree targets the 3840 by 2560 panel. It contains
the board configuration, driver sources, upstream patches and build tooling.

## revAR5 input and application startup

First setup with WindowServer and three display submissions can start touch
after four consecutive samples from 15 seconds onward. Desktop and login
retain the 45-second delay. On the setup screen only, hold three fingers
for 1.2 seconds in the lower left for Tab or lower right for the standard
accessibility shortcut. Release all fingers. The desktop uses deliberate
two-finger spread changes for individual Command-plus/minus actions.
An application must support the keyboard zoom shortcut. There are no
text entry or form submission actions. Set y9k=0 to disable these actions.
MojitoBoot reports the OS and App mount stages, GPU bundle stage,
initial UI route, local contact state and shortcut counters.
MojitoAccelRegistered records accelerator registration separately.

## revAR5 equal-split persistent kernel

This candidate targets only a 512 GB TB522FU layout with the split at LBA 65160192. The
boot reader checks both GPT copies, the known Android partition roles,
and the separate unixnu root before it can plan the macOS volumes.
The restored Android-only layout has no unixnu partition and will stop.
Do not reinstall the historical partition table over an existing F2FS.
The checks cannot determine whether Android data fits a smaller partition.

This profile accepts a preinitialized 205 GiB Data overlay in unixnu.
The firmware has to supply the corresponding packed seed and request
data-persist=2 and data-fua=1. A different manifest or seed header
leaves the store closed. The kernel never initializes or resets Data.
The large disk attaches its saved pages before APFS discovery. It stays
offline if the stored seed, page map or GPT checks fail. The initial
bitmap is read in batches of up to 32 blocks. This build rejects flat
and small Data seeds. A device I/O error stops further Data I/O.
Disk logging stays off. Normal restart and power-off use distinct PSCI calls.
Panic and deadline recovery keep their original paths. The legacy
standalone packer refuses Mojito to protect the Android-first selector.
No new boot image or hardware validation accompanies this source patch.

## First setup and login input

The touch worker still requires the explicit y9p=2 boot argument and a
working display. It starts on both the hardware and software graphics
paths. After its route delay the worker requires three submitted copies or
flips and four consecutive observations of the same session type with
WindowServer present. The accepted routes are Finder with Dock (1),
Setup Assistant (2), or loginwindow (3). A gap or a route change restarts
the count. The touch device ownership, firmware, panel and interrupt
checks are unchanged. No user account or login policy is created.

## USB networking

The driver in [Tb322fcUsbCdc](package/Tb322fcUsbCdc) brings up the
primary USB clock domain, selects device mode, requests the board supplies
and initializes the eUSB2 repeater and M31 PHY. On cold start the driver
selects UTMI as the PIPE clock for high-speed operation. It checks for a
halted controller and quiescent DMA, wakes both PHY interfaces for the
device soft reset and waits for controller readiness before setting up DMA. It rechecks the clock and
stream state before releasing reset. DWC3 presents CDC-NCM and the kernel
attaches the network interface as 'yusb0'. Hardware enumeration on this
revision is pending. No remote login or screen sharing service is enabled.

The revAP cold-start guard remains in place. The revAR EP0 code prearms
SETUP and preserves a pending request through a bus reset. A failed
interface allocation with no object can retry on a later link epoch.
The limit is three attempts. A partially attached interface cannot retry.

The driver uses code from [PianoDwc3](https://github.com/lenzhang/UniXNU-xiaomipad8pro/tree/db63836ae7da5cd70731462f93905010d8fcd364/package/PianoDwc3).
See the [driver license](package/Tb322fcUsbCdc/LICENSE.PianoDwc3), source
headers and package-specific notices for attribution and license terms.

## Build

The [workflow](.github/workflows/a9-ufs-kernel.yml) is manual. Only the
repository owner can start it on the designated public build branch. The build uses
pinned UniXNU and SM8750 inputs and Xcode on an Apple silicon runner.
A normal push does not start a build.

VerifiedRoot requires a separate public verification record for this OS.
For local builds place the matching 395-byte VROOTKEY record in
'scripts/policies/26C5035r/OS/trusted-key.bin'. For Actions configure these
repository secrets using single-line Base64 encodings.

* TB522FU_VROOTKEY_B64 holds the matching public verification record.
* TB522FU_RECIPIENT_B64 holds a PEM-encoded public RSA X.509 recipient certificate.

Keep the recipient private key offline. The workflow checks the verification
record against the pinned SHA-256 and stops if it is missing or different.
Only the CMS-enveloped archive is exported, with one day of retention.
The compiled native kernel needs local integration before it can boot.
