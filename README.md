# STM32F407 Bare-Metal D2Q9 LBM Wind Tunnel & Custom USB OTG FS CDC Driver

![Target](https://img.shields.io/badge/MCU-STM32F407VGT6%20(168MHz%20FPU)-blue)
![Framework](https://img.shields.io/badge/Abstraction-Zero--HAL%20Bare--Metal%20C%2B%2B-orange)
![Physics](https://img.shields.io/badge/Solver-D2Q9%20LBM%20CFD%20%2B%20NACA%200012-success)
![Transport](https://img.shields.io/badge/USB-Custom%20OTG__FS%20CDC%20(921.6k%20Baud)-blueviolet)

A real-time **Computational Fluid Dynamics (CFD)** wind tunnel executing a **D2Q9 Lattice Boltzmann Method (LBM)** solver directly on an **STM32F407VGT6** microcontroller in bare-metal C++, paired with a register-level **USB OTG FS CDC** stack, an on-board **SPI MEMS accelerometer** driver, and a **Win32 GDI** host visualizer.

> **Zero Third-Party Middleware:** Built entirely from the reference manual up without ST HAL, CMSIS drivers, or TinyUSB. Every clock tree PLL bit, Cortex-M4 FPU coprocessor enable, SPI1 sensor transaction, and USB OTG FS endpoint FIFO is driven via direct memory-mapped register manipulation.

---

## Engineering Evolution & Live Hardware Demos

### Stage 3 (Current): Hardware Tilt-Controlled NACA 0012 Airfoil & Live $C_L / C_D$ Telemetry (`v3.0`)
- **Physical-to-Digital Coupling:** Tilting the STM32F407 Discovery board physically pitches an analytical **NACA 0012** airfoil (`chord = 22` cells, quarter-chord pivot) inside the `64x28` lattice via the on-board **LIS3DSH / LIS302DL** MEMS accelerometer (`SPI1`).
- **Live Aerodynamic Force Integration:** Computes real-time Lift ($C_L$) and Drag ($C_D$) coefficients directly on the Cortex-M4 FPU using the **Momentum Exchange Method (MEM)** across moving solid-fluid boundary links, capturing dynamic stall and vortex shedding in real time.

https://github.com/user-attachments/assets/442900ba-6fe9-4f17-86f9-aaedd3c86fa9

### Stage 2 (Improved): Bidirectional USB OTG FS CDC & Moving Obstacle Interaction (`v2.0`)
- **Custom USB Device Stack:** Replaced SWD polling with a bare-metal USB OTG FS CDC driver (`0x50000000`), streaming `0xAA55AA55`-framed velocity/dye heatmaps at 921,600 baud.
- **Closed-Loop Host Interaction:** Injects host mouse coordinates and scroll-wheel Angle-of-Attack offsets (`0xBB66`) back into the LBM moving-wall bounce-back boundary condition (`6 * w[i] * (c_i · u_wall)`).

https://github.com/user-attachments/assets/dfb5583d-5799-428c-87a2-4293f630bce8

### Stage 1 (Initial Prototype): Static Cylinder Kármán Vortex Street via SWD (`v1.0`)
- **Initial Solver Validation:** Verified D2Q9 BGK collision-streaming stability around a stationary circular cylinder, capturing periodic **Kármán vortex street** shedding via 32-bit OpenOCD/SWD SRAM reads (`0x20010478`).

https://github.com/user-attachments/assets/2c351f96-f1b9-463b-a5e4-d4a2a645a0ce

---

## Core Technical Highlights

### 1. Memory-Optimized In-Place D2Q9 LBM Solver (`main.cpp`)
- **3-Row Sliding Ring Buffer (`row_buf[3][NX][9]`):** Instead of double-buffering the entire 9-velocity distribution lattice (saving ~64.5 KB of SRAM), the streaming step uses a 3-row circular buffer (`idx_prev`, `idx_curr`, `idx_next`) to propagate particle distributions in-place without race conditions.
- **Numerical Stability Guardrails:** Runs at relaxation frequency $\omega = 1.87$ with per-cell density ($\rho \in [0.4, 2.2]$) and velocity bounds checking, automatically recovering transient shocks back to local Maxwell-Boltzmann equilibrium ($f^{eq}$) to prevent `NaN` divergence during rapid airfoil pitching.
- **Semi-Lagrangian Passive Scalar Smoke Advection:** Traces bilinearly interpolated dye streaks backward along the local velocity field (`adv_vx`, `uy`) to visualize boundary-layer separation and wake turbulence.

### 2. Register-Level Hardware Peripheral Stack (Zero-HAL)
- **Clock & Hardware FPU (`168 MHz`):** Enables `CP10`/`CP11` in `SCB_CPACR` prior to C++ runtime execution, configures `8 MHz` HSE $\rightarrow$ `168 MHz` SYSCLK / `48 MHz` USB PLL, and activates 5-wait-state Flash prefetch/instruction/data caches (`FLASH_ACR`).
- **Auto-Detecting SPI1 MEMS Driver:** Probes `WHO_AM_I` (`0x0F`) over `SPI1` (`PA5/PA6/PA7`, `PE3` CS) to automatically initialize either **LIS3DSH** (`16-bit`, `100 Hz`) or **LIS302DL** (`8-bit`), performing startup pitch-zero calibration.
- **Custom USB OTG FS CDC Stack (`usb_cdc.hpp`):** Handles USB 2.0 enumeration, device/configuration/CDC descriptors, `EP0` control transfers, and `EP1` bulk IN/OUT packet FIFOs (`0x50001000`) directly in C++ headers.

### 3. Real-Time Win32 GDI Host Visualizer (`viewer_usb.cpp`)
- **Zero-Overhead Rendering:** Uses a precomputed 256-entry RGB colormap Look-Up Table (LUT) and `StretchDIBits` HALFTONE blitting for low-latency rendering.
- **Interactive Controls:** Move the airfoil/obstacle with the mouse cursor and adjust Angle-of-Attack offset via the mouse scroll wheel (`wheel_aoa`).

---

## Repository Structure

| File / Directory | Role & Technical Responsibility |
| :--- | :--- |
| `firmware/Src/main.cpp` | `168 MHz` PLL/FPU init, SPI1 MEMS driver, NACA 0012 geometry, D2Q9 LBM solver & MEM $C_L/C_D$ integrator |
| `firmware/Src/usb_cdc.hpp` | Register-level STM32F407 USB OTG FS CDC device driver (`EP0` control & `EP1` bulk FIFOs) |
| `firmware/Startup/` | Cortex-M4 vector table and early FPU-enabling `Reset_Handler` assembly startup |
| `firmware/*.ld` | STM32F407VGT6 Flash (`1024 KB`) and SRAM (`192 KB`) memory layout linker scripts |
| `viewer_usb.cpp` | Win32 GDI real-time heatmap visualizer with bidirectional USB telemetry & interactive mouse/AoA control |
