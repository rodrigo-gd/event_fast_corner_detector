# GPP-FPGA Event-based FAST Corner Detector

Author: Rodrigo Gordillo Durán  
Date: June 2, 2025

---

## Overview

This project implements a high-performance, low-latency event-based corner detection system using a heterogeneous architecture composed of:

- A **General-Purpose Processor (GPP)** — for software coordination and control
- An **FPGA** — for parallel, high-throughput computation

It adapts the **FAST (Features from Accelerated Segment Test)** algorithm to process **asynchronous events** from neuromorphic vision sensors. This setup is ideal for **low-power, real-time computer vision tasks** in resource-constrained platforms like embedded systems or robotics.

A video of the system running on prerecorded sequences and on a live event camera is available at <https://youtu.be/SKLWy0oHTKs>.

---

## Motivation

Traditional frame-based vision systems struggle with latency and redundancy. Event cameras, however, provide:

- **High temporal resolution**
- **Low power consumption**
- **Low latency**

But event data is sparse and asynchronous, making it challenging to process efficiently in software. This project addresses this by leveraging FPGA parallelism for real-time performance.

---

## Software and Hardware Architecture

                      +----------------------------+
                      |        Event Camera        |
                      +-------------+--------------+
                                    |
                                    v
                      +-------------+--------------+
                      |   Zynq PS (GPP - ARM)      |
                      |                            |
                      |  - Camera Emulation/Driver |
                      |  - Event Preprocessing     |
                      |  - DMA Configuration       |
                      +-------------+--------------+
                                    |
                        AXI-DMA (via Kernel Driver)
                                    |
                      +-------------+--------------+
                      |       Programmable Logic   |
                      |          (FPGA)            |
                      |                            |
                      |  - FAST Corner Detector    |
                      |  - BRAM for Event Buffers  |
                      +-------------+--------------+
                                    |
                                    v
                      +-------------+--------------+
                      |   Display/Visualization    |
                      +----------------------------+

---

## Recommended Project Folder Structure

The root directory of the project is organized to clearly separate hardware, software, and deployment artifacts:

```
<project_folder_path>
│
├── hardware
│   ├── fpga_modules                       # VHDL code for custom IP block
├── software
│   ├── display_software                   # Visualization client for result rendering
│   ├── zynq_software_kernel_module        # Linux kernel module (DMA driver)
│   └── zynq_software_user_level           # User-level application code
└── transfer_files
```

After following this guide, the full project directory should look like this:

```
<project_folder_path>
│
├── hardware
│   ├── fpga_modules                       # VHDL code for custom IP block
│   ├── ev_cam_corner_detector_fast        # Vivado hardware design files
│   ├── ip_repo                            # Custom IP blocks for integration
│   ├── dtg_kv260_v0                       # Folder for overlay files generation
├── software
│   ├── display_software                   # Visualization client for result rendering
│   ├── plnxevcam                          # Petalinux project directory
│   ├── xilinx-kv260-starterkit-v2023.2-10140544.bsp  # BSP for Kria KV260
│   ├── zynq_software_kernel_module        # Linux kernel module (DMA driver)
│   └── zynq_software_user_level           # User-level application code
└── transfer_files
    ├── fast_corner_detector.bit.bin       # Bitstream for FPGA fabric
    ├── fast_corner_detector.dtbo          # Device tree overlay for the hardware design
```

Folders **fpga_modules**, **display_software**, **zynq_software_kernel_module** and **zynq_software_user_level** are provided in this repository.

Use this structure as a reference for organizing your workspace to simplify navigation and compatibility with build scripts and deployment tools.

---

## Detection Evaluation

`evaluation/efast_eval.cpp` compares, on the same event stream, the original eFAST detector (one Surface of Active Events per polarity), the same detector with a single shared SAE, and a functional model of the arc test implemented in `fpga_modules/event_fast_corner_detector`. It reports the number of corners of each variant, per-event recall and precision with the original detector as reference, a tolerance-based match, and the mean and peak event rate of the sequence.

```sh
cd evaluation
g++ -O2 -std=c++17 -o efast_eval efast_eval.cpp
./efast_eval <sequence>/events.txt [width height] [--bench]
```

The input is the text format of the [Event Camera Dataset](https://rpg.ifi.uzh.ch/davis_data.html) (`t x y p` per line); the default resolution is 240x180. `--bench` also prints the software time per event on the machine it runs on. The outputs for the shapes and dynamic sequences are in `evaluation/results/`.

---

## Full Setup Instructions

This project is divided into modular sections, each with its own dedicated documentation file for clarity and maintainability.

For complete, step-by-step guidance, see the following:

- [Hardware Application](vivado_setup.md) — How to build the hardware design in Vivado
- [Petalinux Setup](petalinux_setup.md) — Petalinux project creation and configuration
- [Board Setup](os_setup.md) — Board environment configuration
- [Program Execution](program_exec.md) — Running and visualizing the system in real-time

Each guide focuses on a specific part of the deployment pipeline, making it easier to debug, reuse, and adapt for other platforms or applications.
