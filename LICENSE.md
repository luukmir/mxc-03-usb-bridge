# License

## Overview

`mxc-03-usb-bridge` combines user-authored STM32 firmware code with STMicroelectronics HAL / USB middleware and ARM CMSIS libraries. This document clarifies the licensing terms for each component.

---

## Firmware License: BSD 3-Clause

### Applicable Scope

All **user-authored firmware code** in this repository is licensed under the **BSD 3-Clause License**:

- `Core/Inc/audio_ring_buffer.hpp`, `link_sync.hpp`, `volume_curve.hpp`
- `Core/Src/link_sync.cpp`, `volume_curve.cpp`
- User-authored sections inside `Core/Src/main.cpp` and CubeMX `USER CODE` blocks
- Custom USB Audio UAC 1.0 asynchronous feedback / priming modifications in `USB_DEVICE/` and `Middlewares/ST/STM32_USB_Device_Library/`

### License Text

```text
BSD 3-Clause License

Copyright (c) 2026, MXC-03 Contributors
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
   list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its
   contributors may be used to endorse or promote products derived from
   this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
```

---

## Third-Party / Vendor Components

- **ARM CMSIS** (`Drivers/CMSIS/`): Governed by the ARM / Apache-2.0 license included in `Drivers/CMSIS/`.
- **STM32F4 HAL & STM32 USB Device Library** (`Drivers/STM32F4xx_HAL_Driver/`, `Middlewares/ST/STM32_USB_Device_Library/`, auto-generated CubeMX files): Governed by the STMicroelectronics software license terms included in the respective directories.
