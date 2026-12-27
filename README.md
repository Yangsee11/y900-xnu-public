# Lenovo Y900 13 (TB522FU) / Mojito

Experimental board support for the SM8750P and arm64e XNU on macOS 27.3
(26C5035r). This source tree targets the 3840 by 2560 panel. It contains
the board configuration, driver sources, upstream patches and build tooling.

## USB networking

The revAO driver in [Tb322fcUsbCdc](package/Tb322fcUsbCdc) brings up the
primary USB clock domain, selects device mode, requests the board supplies
and initializes the eUSB2 repeater and M31 PHY. On cold start the driver
selects UTMI as the PIPE clock for high-speed operation. It checks for a
halted controller and quiescent DMA, wakes both PHY interfaces for the
device soft reset and waits for controller readiness before setting up DMA. It rechecks the clock and
stream state before releasing reset. DWC3 presents CDC-NCM and the kernel
attaches the network interface as 'yusb0'. Hardware enumeration on this
revision is pending. No remote login or screen sharing service is enabled.

The driver uses code from [PianoDwc3](https://github.com/lenzhang/UniXNU-xiaomipad8pro/tree/db63836ae7da5cd70731462f93905010d8fcd364/package/PianoDwc3).
See the [driver license](package/Tb322fcUsbCdc/LICENSE.PianoDwc3), source
headers and package-specific notices for attribution and license terms.

## Build

The [workflow](.github/workflows/a9-ufs-kernel.yml) is manual. Only the
repository owner can start it on the public main branch. The build uses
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
