# SO-ARM-101 Hardware Detection

Verified on July 12, 2026, on this Mac.

## Detected hardware

| Hardware | macOS device or identity | Status |
| --- | --- | --- |
| Follower arm | `/dev/cu.usbmodem5B610368921` | Connected and detected |
| Leader arm | `/dev/cu.usbmodem5B3D0428551` | Identified; unplugged during the verification scan |
| Camera | `Arducam-5648-5MP-S-HDR`, serial `SN0001` | Connected and detected |

## Identification method

Initially, both arm controllers appeared as generic `USB Single Serial` devices. The leader arm was then unplugged and the remaining serial device was `/dev/cu.usbmodem5B610368921`. Therefore, the remaining device is the follower arm and `/dev/cu.usbmodem5B3D0428551` is the leader arm.

The Arducam was identified directly from its USB product name and serial number.
