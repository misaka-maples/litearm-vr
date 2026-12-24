# Third-party notices

This repository contains NexForm application code under the Apache-2.0 license
(see `LICENSE`) and the following third-party components.

## Teleop model packages

The URDF and STL packages under `litearm-vr-teleop/teleop/models/` declare BSD
in their `package.xml`. See each package's `package.xml` for the exact terms.

## Vendored hardware SDKs

`litearm-vr-follow/vendor/` carries unmodified copies of the following SDKs
along with each package's upstream `LICENSE` and `VENDORED.md` provenance note:

| Component | Version / Commit | License |
| --- | --- | --- |
| `litegrip` (`nexform-tech/litegrip-python`) | `e206ea6870b830a6c2e17d3eb7352ecf4b91544a` | Apache-2.0 |
| `linkerbot-hand` (`linker-bot/linkerbot-hand-python-sdk`) | `1.2.0` (`dcdc5afd09c2be591a8110d3602396b9da957a56`) | MIT |
| `linkerbot-transport` (`linker-bot/linkerbot-transport`) | `1.0.2` (`2ea1f30bb52ef1db522f39304403277d255da804`) | MIT |

When running the optional dexterous hand service (`hand_server.py`), the host
must install `python-can>=4.6.1,<5.0` (LGPL-3.0-or-later); it is not vendored
in this repository.

## Runtime dependencies bundled in release artifacts

The `litearm-vr-bundle` `.deb` carries the frozen teleop runtime and an offline
wheelhouse. The main components and their upstream licenses are:

| Component | License |
| --- | --- |
| Python | PSF-2.0 |
| pinocchio | BSD-2-Clause |
| pybullet | zlib |
| eclipse-zenoh | EPL-2.0 (check the wheel metadata for the exact variant) |
| websockets | BSD-3-Clause |
| numpy | BSD-3-Clause |
| scipy | BSD-3-Clause |
| pyserial | BSD-3-Clause |
| setuptools | MIT |
| wheel | MIT |
| packaging | Apache-2.0 OR BSD-2-Clause |
| tomli | MIT |

The release build installs packages from their upstream wheels; each wheel
carries its own license metadata. Before publishing a release, include the
license texts required by those packages in the release notes or in the bundle's
documentation directory.
