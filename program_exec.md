
# Application Execution Guide

---

At this stage, the operating system on the Kria KV260 is fully configured, and all necessary components have been transferred to the board. You can now proceed to run the full FAST Corner Detector application.

---

## 1. Load the Kernel Module

Navigate to the kernel module directory and build the driver:

```bash
xilinx-k26-kv:~$ cd ~/apps/event_cam_corner_detector/zynq_software_kernel_module/
xilinx-k26-kv:~/apps/event_cam_corner_detector/zynq_software_kernel_module/$ make
xilinx-k26-kv:~/apps/event_cam_corner_detector/zynq_software_kernel_module/$ sudo insmod dma-driver-signal.ko
```
---

## 2 Load FPGA Overlay

Copy the FPGA bitstream and overlay files to the firmware directory:

```bash
xilinx-k26-kv:~$ sudo mkdir /lib/firmware/xilinx/fast_corner_detector
xilinx-k26-kv:~$ cd ~/apps/event_cam_corner_detector/hardware_app
xilinx-k26-kv:~/apps/event_cam_corner_detector/hardware_app$ cp fast_corner_detector.dtbo fast_corner_detector.bit.bin shell.json /lib/firmware/xilinx/fast_corner_detector
xilinx-k26-kv:~/apps/event_cam_corner_detector/hardware_app$ sudo xmutil unloadapp
xilinx-k26-kv:~/apps/event_cam_corner_detector/hardware_app$ sudo xmutil loadapp fast_corner_detector
```

---

## 3 Build and Run User-Level App

Navigate to the user-level application directory and compile it:

```bash
xilinx-k26-kv:~$ cd ~/apps/event_cam_corner_detector/zynq_software_user_level/
xilinx-k26-kv:~/apps/event_cam_corner_detector/zynq_software_user_level/$ mkdir build && cd build
xilinx-k26-kv:~/apps/event_cam_corner_detector/zynq_software_user_level/$ cmake ..
xilinx-k26-kv:~/apps/event_cam_corner_detector/zynq_software_user_level/$ make
xilinx-k26-kv:~/apps/event_cam_corner_detector/zynq_software_user_level/$ sudo ./corner_detector <camera|emulator> <experiment_id>
```
Replace <camera|emulator> with:

- **camera** to use a live connected event-based camera
- **emulator** to use a data emulator instead

and <experiment_id> with a name for the run. The detected corners are logged to `logs/<experiment_id>/corners_log.txt` inside the application directory.

### Input data for the emulator

The emulator replays a prerecorded sequence from `zynq_software_user_level/data_files/data_events.txt`, which is not included in the repository. This file holds one event per line as a 64-bit unsigned integer in decimal, with the layout expected by the hardware:

| Bits | Field |
|------|-------|
| 63-49 | x coordinate |
| 48-34 | y coordinate |
| 33-32 | polarity |
| 31-0 | timestamp in microseconds |

It is generated with `data_converter.cpp` from a sequence in the text format of the [Event Camera Dataset](https://rpg.ifi.uzh.ch/davis_data.html) (`events.txt`, one event per line as `timestamp x y polarity`, with the timestamp in seconds). The converter reads `events.txt` from the current directory and writes `data_events.txt` next to it:

```bash
xilinx-k26-kv:~$ cd ~/apps/event_cam_corner_detector/zynq_software_user_level/data_files
xilinx-k26-kv:~/apps/event_cam_corner_detector/zynq_software_user_level/data_files$ g++ -O2 -o data_converter data_converter.cpp
xilinx-k26-kv:~/apps/event_cam_corner_detector/zynq_software_user_level/data_files$ cp <path_to_sequence>/events.txt .
xilinx-k26-kv:~/apps/event_cam_corner_detector/zynq_software_user_level/data_files$ ./data_converter
```

The sequence must have the resolution the detector was synthesized for (240x180 by default, as in the shapes and dynamic sequences of the dataset). The emulator sends the events in batches of 256, and a final incomplete batch is not sent.

By running `dmesg -w` you should be able to see messages related to DMA operations and interrupt generation.
---

## 4 Visualize Output

Build and run the visualization client on your host machine:

```bash
<project_folder_path>$ cd /software/display_software
<project_folder_path>/software/display_software$ mkdir build && cd build
<project_folder_path>/software/display_software/build$ cmake ..
<project_folder_path>/software/display_software/build$ make
<project_folder_path>/software/display_software/build$ ./fast_corner_detector_client <server_ip> <corners_per_image> <experiment_id>
```

Where:

- **server_ip** is the IP address of the device running the corner detector

- **corners_per_image** is the number of corners to display per image 

- **experiment_id** is a name for the run; the displayed images are saved to `res_images/<experiment_id>/` inside the `display_software` directory

Ensure that both devices are on the same network and can communicate.

---

## Conclusion

With all steps completed, the event-based corner detection system should now be running, processing events in real-time and optionally displaying results through the visualization tool.