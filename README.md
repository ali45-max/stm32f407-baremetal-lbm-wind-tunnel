# STM32F407 Bare-Metal D2Q9 LBM Wind Tunnel & Custom USB OTG FS CDC Driver

A real-time Computational Fluid Dynamics (CFD) wind tunnel running a **D2Q9 Lattice Boltzmann Method (LBM)** solver directly on an **STM32F407VGT6** microcontroller in bare-metal C++, paired with a zero-HAL custom USB OTG FS CDC stack and a Win32 GDI host visualizer.

## System Architecture

- **Bare-Metal STM32F407 CFD Engine (`168 MHz` + Hardware FPU):** Configures PLL, Flash wait states, and Cortex-M4 FPU (`CPACR`) directly via memory-mapped registers. Solves D2Q9 BGK collision, streaming, bounce-back moving obstacle boundaries, and passive scalar smoke advection on a `64x28` lattice.
- **Zero-HAL USB OTG FS CDC Stack (`usb_cdc.hpp`):** Implements USB enumeration, descriptors, control transfers (`EP0`), and bulk IN/OUT endpoints (`EP1`) directly over STM32 OTG_FS registers (`0x50000000`) without ST HAL or TinyUSB.
- **Bidirectional Real-Time Win32 GDI Visualizer (`viewer_usb.cpp`):** Streams `0xAA55AA55`-framed velocity/dye heatmaps at 921,600 baud and sends interactive mouse coordinates and scroll-wheel angle-of-attack (`0xBB66`) commands back to the microcontroller.

## Repository Structure

| File / Directory | Role & Technical Responsibility |
| :--- | :--- |
| `firmware/Src/main.cpp` | Bare-metal clock/FPU setup, D2Q9 LBM solver, moving obstacle physics, and frame encoder |
| `firmware/Src/usb_cdc.hpp` | Register-level STM32F407 USB OTG FS CDC device driver (`EP0` control & `EP1` bulk FIFOs) |
| `firmware/Startup/` | Cortex-M4 vector table and early FPU-enabling `Reset_Handler` assembly startup |
| `firmware/*.ld` | STM32F407VGT6 Flash and SRAM memory layout linker scripts |
| `viewer_usb.cpp` | Win32 GDI real-time heatmap renderer with interactive mouse obstacle & AoA wheel control |
