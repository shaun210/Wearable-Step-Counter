# FreeRTOS Wearable Step Counter on STM32

## Overview
This project implements a real-time, low-power pedometer (step counter) utilizing an RTOS environment on an ARM Cortex-M4 microcontroller (STM32L475E-IOT01A). The system leverages an onboard MEMS accelerometer and processes the raw data through a custom Digital Signal Processing (DSP) pipeline to accurately detect human steps while filtering out noise and false positives. 

The software architecture is built on **FreeRTOS**, decoupling high-frequency sensor acquisition from mathematical processing and UART logging using a priority-based multi-tasking approach and thread-safe queues.

## System Architecture

The system is divided into three distinct FreeRTOS tasks to ensure real-time responsiveness and prevent data loss:

1. **`SensorTask` (Priority 3 - Highest)**
   * **Function:** Acts as the data producer. Wakes up strictly every 10ms (100Hz) to fetch X, Y, and Z raw data from the accelerometer (`BSP_ACCELERO_AccGetXYZ`).
   * **IPC:** Immediately pushes the raw `AccelData` struct to a FreeRTOS queue (`my_queue_handle`) and goes back to sleep, ensuring precise sampling timing without being blocked by heavier calculations.

2. **`StepCounterTask` (Priority 2 - Medium)**
   * **Function:** The core DSP and algorithm engine. It blocks waiting for data from the sensor queue. Once received, it processes the raw data to detect steps.
   * **IPC:** Pushes formatted diagnostic strings to a secondary queue (`uart_queue_handle`) to offload the slow peripheral transmission.

3. **`UartTask` (Priority 1 - Lowest)**
   * **Function:** Acts as a data consumer for debugging. It waits for formatted text strings in the UART queue and transmits them to a connected serial console via USART1. This ensures that slow I/O operations do not stall the high-priority sensor or algorithm tasks.

---

## Algorithm Pipeline & Signal Processing

The `StepCounterTask` implements a robust pipeline to transform raw, noisy 3-axis acceleration into reliable step counts. Here is the breakdown of the mathematical process:

### 1. Vector Magnitude (Euclidean Norm)
Raw data is received as three separate directional vectors (X, Y, Z). The algorithm calculates the 3D magnitude: 
`Magnitude = sqrt(x^2 + y^2 + z^2)`
* **Why do we do this?** A wearable device can be oriented in any direction (in a pocket, on a wrist, upside down). By calculating the overall magnitude, we combine the 3D acceleration into a single scalar value, making the step detection completely agnostic to the device's physical orientation.

### 2. Simple Moving Average (SMA) Smoothing
The raw magnitude is passed through a circular buffer of size 8 to calculate a rolling average.
* **Why do we do this?** Mechanical sensors and human movement generate high-frequency "jitter." Instead of a jagged signal with false peaks and troughs, the SMA filter averages out these sudden spikes. This produces a smooth, clean waveform representing the actual human movement, which is essential for accurate peak detection.

### 3. Gravity Compensation
The algorithm subtracts `1.0f` from the smoothed magnitude: `fabsf(filtered_mag - 1.0f)`.
* **Why do we do this?** The accelerometer constantly measures the Earth's gravitational pull, which equals 1G when the device is at rest. By subtracting 1, we remove static gravity, effectively centering our signal around zero. This isolates the user's *dynamic* acceleration (the actual force of them stepping).

### 4. Dynamic Thresholding & Peak Detection
A static threshold for detecting a step fails because users walk at different paces and intensities (e.g., a heavy jog vs. a light stroll).
* **How it works:** The algorithm maintains a rolling buffer of the last 20 processed values. It continuously finds the local minimum and maximum within this window and calculates the midpoint `(min + max) / 2.0f`. This midpoint becomes the **dynamic threshold**.
* **Safeguards:** 
  * **Noise Rejection:** A minimum amplitude check (`current_amplitude > 0.030f`) ensures that if the user is completely still, the algorithm ignores the micro-fluctuations (noise) and does not register false steps.
  * **Debouncing:** A single physical step often generates a complex wave (the foot lifting, striking the ground, and settling). To prevent counting the deceleration phase of the same movement as a second step, a strict `250ms` delay interval is enforced before a new step can be legally registered.

---

## Hardware & Pinout
* **Target Board:** STM32L475E-IOT01A (B-L475E-IOT01A)
* **Accelerometer:** Onboard MEMS (LSM6DSL)
* **UART Debug:** USART1 (115200 Baud, 8N1)

## How to Test
1. Flash the firmware to the STM32 board.
2. Connect the board via USB to a computer.
3. Open a serial monitor (e.g., PuTTY, TeraTerm) connected to the board's COM port at **115200 baud**.
4. The console will display initialization messages and raw sensor values.
5. Move the board in a walking motion. The console will immediately output:
   `>>> STEP DETECTED! Total: X <<<`
6. The continuous CSV data (`raw_mag,x,y,z`) sent via UART can be piped into a Python script or serial plotter for real-time visual graphing of the step waveform.

---

**Author:** Shaun Soobagrah
