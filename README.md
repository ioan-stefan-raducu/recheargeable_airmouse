# Rechargeable Air Mouse

**Author:** Răducu Ioan Ștefan

## Introduction

This project features a rechargeable air mouse, a handheld device that allows users to navigate a screen from a distance. It functions similarly to a standard mouse, featuring left and right-click buttons. However, the cursor is controlled by adjusting the device's angle and position. This creates a user experience similar to using a TV remote or a laser pointer.

The primary purpose of this device is to assist users during presentations. Beyond this, it serves a variety of other applications, such as interacting with digital whiteboards or operating a computer from across the room.

The inspiration for this project came while observing a professor using a laser pointer to highlight information on a projector. I realized I could develop a device that not only highlights but also allows the user to select text, draw, and navigate through slides.

These capabilities make the device ideal for professional presentations, creative tasks, and even free time activities.

## General Description

The core of this project is the ESP32 DevKit V1 (WROOM-32D), featuring an integrated antenna for wireless communication. It interfaces with a computer via Bluetooth using the HID (Human Interface Device) protocol. For motion tracking, the microcontroller is connected to an MPU6050 (GY-521 module) using the I2C protocol.

The power system consists of a 3.7V LiPo battery connected to a TP4056 charging module. To meet the power requirements, an MT3608 step-up converter boosts the battery voltage to the 5V necessary for the ESP32 and the IMU. Additionally, the microcontroller is wired to monitor the battery's voltage levels in real-time.

User feedback and interaction are handled through LEDs, which display the battery status and operating mode, while buttons provide the main interface for computer interaction and power control.

![Block Schema](block_schema_ioan_stefan_raducu.png)

## Hardware Design

### List of Components
* [ESP32 DevKit V1 (WROOM-32D)](https://www.espressif.com/sites/default/files/documentation/esp32-wroom-32d_esp32-wroom-32u_datasheet_en.pdf)
* [MPU-6050 (GY-521 Module)](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet1.pdf)
* 3.7V Li-ion Battery
* [TP4056 Charging Module](https://dlnmh9ip6v2uc.cloudfront.net/datasheets/Prototyping/TP4056.pdf)
* [MT3608 Step-Up Module](https://www.olimex.com/Products/Breadboarding/BB-PWR-3608/resources/MT3608.pdf)
* Perforated Boards
* 470uF and 100nF Capacitor
* 2x 100kOhm Resistors
* 5x 330Ohm Resistors
* 5x Colored LEDs
* Wires

### Schematic

![Hardware Schematic](hardware/ioan_stefan_raducu_schematic.png)

The circuit has a power assembly which has four power lines:
* **GND:** Common ground.
* **VBAT:** Current battery voltage, after going through the TP4056 Charger Module.
* **5V:** Stable 5V voltage after the TP4056 Charger Module is stepped up to 5V using the MT3608 Step-Up Module.
* **VBAT_DIV:** The battery voltage divided using a 100k/100k voltage divider (to read safely using ADC).

The rest of the circuit is buttons and LEDs for GPIO (using PWM and Interrupts), MPU-6050 (GY-521 Module) IMU for inertial measurement (using I2C). For power stability a 470uF bulk capacitor is used. A 100nF capacitor is present for filtering the ADC battery voltage reading.

## ESP32 Pinout Configuration

| ESP32 Pin | Connected To | Function Type | Description |
| :--- | :--- | :--- | :--- |
| **GPIO 34** | VBAT_DIV | Analog Input (ADC) | Battery monitoring via 100k/100k voltage divider. |
| **GPIO 33** | Wake Button | Digital Input (RTC) | System wake-up button; triggers wake from Deep Sleep. |
| **GPIO 13** | Button 2 | Digital Input | General purpose tactile switch. |
| **GPIO 14** | Button 3 | Digital Input | General purpose tactile switch. |
| **GPIO 25** | Button 4 | Digital Input | General purpose tactile switch. |
| **GPIO 26** | Button 5 | Digital Input | General purpose tactile switch. |
| **GPIO 27** | Button 6 | Digital Input | General purpose tactile switch. |
| **GPIO 32** | Button 7 | Digital Input | General purpose tactile switch. |
| **GPIO 22** | MPU-6050 SCL | I2C Clock | Clock line for I2C communication. |
| **GPIO 21** | MPU-6050 SDA | I2C Data | Data line for I2C communication. |
| **GPIO 19** | MPU-6050 INT | Digital Input | Hardware interrupt signal from MPU-6050. |
| **GPIO 15** | LED 1 | Digital Output | Status LED (330Ω resistor). |
| **GPIO 16** | LED 2 | Digital Output | Status LED (330Ω resistor). |
| **GPIO 17** | LED 3 | Digital Output | Status LED (330Ω resistor). |
| **GPIO 18** | LED 4 | Digital Output | Status LED (330Ω resistor). |
| **GPIO 4** | LED 5 (PWM) | PWM Output | Intensity-controlled LED (330Ω resistor). |
| **5V (Vin)** | MT3608 OUT+ | Power Input | Stabilized 5V from the step-up converter. |
| **3V3** | MPU-6050 VCC | Power Output | 3.3V supply for IMU and sensors. |
| **GND** | Common Ground | Ground | Common reference ground for the whole circuit. |

### Hardware Notes
* **Input Protection:** All buttons are connected to Ground, utilizing the ESP32's internal pull-up resistors.
* **Power Filtering:** C1 (470µF) acts as a bulk capacitor for the 5V rail, while C2 (100nF) provides high-frequency decoupling for the 3.3V rail.
* **ADC Usage:** GPIO 34 is part of ADC1, ensuring it remains operational while Bluetooth connectivity is active.
* **Battery Voltage Measurement:** The battery voltage is measured using an ADC pin, through a voltage divider. Even if the battery is rated 3.7V, it can reach up to 4.2V, which would burn the 3.3V rated pin.

### Hardware Tests

The first hardware test used is LED illumination on battery power. It checks the power assembly, ESP32 and LED integrity and wiring.

#### LED illumination on battery power
![Hardware Test 1](hardware/ioan_stefan_raducu_test1.jpg)

The second test was testing the buttons, displaying which button was pressed using UART (while the battery is disconnected). The wake button works accordingly.

The third test was ADC reading through the voltage divider. The test requires the battery being connected while the power assembly does not feed power to the ESP32. The wire connecting them was removed temporarily for this test. As we plug and unplug the battery, I could observe that the voltage rises to the expected voltage in one reading, slowly decreasing to zero after the battery is unplugged. This test requires a hardware modification (one wire to disconnect) in order to work without risking burning either the project or the computer motherboard.

## Software Design

The final code uploaded to the board was written in the Arduino IDE and can be found in `src/airmouse.ino`.

### Current Status of Software Implementation

The current software implementation provides the device with the following capabilities:

* **Power Modes Configuration:** The user can cycle through different operating modes using the dedicated Mode button. Pressing the button cycles through the modes sequentially; pressing it while in the Paused mode will return the device to the Normal mode:
  * **1. Normal Mode:** This represents the standard, high-performance operation of the device.
  * **2. ECO Mode (Power Saving):** This mode focuses on battery preservation. The internal sampling rate of the IMU is reduced, and BLE packets are transmitted at a significantly lower frequency (5Hz).
  * **3. Paused Mode:** This mode utilizes the hardware configurations of the ECO mode to save power, but completely suspends BLE data transmission. The purpose of this mode is to temporarily stop the device from sending cursor movements, allowing the user to seamlessly use a standard computer mouse without interference.

* **Cursor Centering:** Managed by the centering button. Over time, the cursor may drift on the screen relative to the physical orientation of the remote due to the inherent yaw drift of the IMU. Pressing this button sets the current physical orientation as the new center (zero offset) on the screen.
* **On/Off (Deep Sleep):** Triggered by a dedicated button, this puts the IMU and the ESP32 microcontroller into an aggressive power-saving state (Deep Sleep). Setting this mode causes the ESP32 to shut down all GPIO reading/writing operations, except for the specific RTC pin wired to the wake button. When the device is off, pressing this button reboots the board. After approximately two seconds, the LEDs turn on, the device reconnects via BLE, and resumes normal activity. The main difference between turning the device off and using the Paused mode is that turning it off requires a BLE reconnection and a short boot delay, but it results in near-zero battery consumption.
* **Action Buttons (Click & Scroll):** The device features dedicated buttons for Left Click, Right Click, Scroll Up, and Scroll Down. Pressing any of these immediately dispatches an asynchronous BLE HID report containing the specific action, ensuring zero perceived latency.

* **LED Status Indicators:** The device is equipped with 5 LEDs. Four LEDs indicate the battery level (one red, one yellow, and two green), and one blue LED indicates the current operating mode.
  * **Battery LEDs (4):** These can visually represent 8 distinct battery levels. Each LED represents a 25% capacity threshold. If an LED is solid ON, that specific 25% block is full. If the LED blinks (e.g., one second on, one second off), it indicates that the capacity is halfway through that specific 25% block.
  * **Operating Mode LED (1):** The blue LED displays cyclical animations based on the active mode:
    * **1. Normal Mode:** Solid ON continuously.
    * **2. ECO Mode:** Breathes/pulses smoothly using a sine wave function (1-second cycle).
    * **3. Paused Mode:** Pulses smoothly for 1 second, followed by being completely OFF for 1 second.

These features represent the finalized baseline of the project.

### Used Libraries

The device utilizes the following libraries, which are publicly available in the Arduino ESP32 Core:
* **Wire:** Handles the I2C protocol communication with the IMU.
* **Arduino:** Core library for standard ESP32 operations (GPIO read/write, timing functions, mathematical operations).
* **BLEDevice:** Manages the initialization of the Bluetooth radio and device naming.
* **BLEServer:** Manages client connections, disconnections, and environmental advertising.
* **BLEUtils:** Provides internal utility and formatting functions required by the BLE stack.
* **BLEHIDDevice:** Specifically formats and transmits the data over the Human Interface Device (HID) profile, allowing the host OS to recognize the ESP32 as a native mouse.

### Utilized Features and Protocols

* **TWI (I2C):** Used for fast (400kHz) data exchange and register configuration with the MPU-6050 IMU.
* **Hardware Interrupts:** Crucial for power efficiency. Used for the wake button (Deep Sleep recovery) and IMU communication. The IMU is configured to trigger a physical interrupt pin only when fresh, processed data is available in its registers, eliminating the need for CPU-intensive polling.
* **PWM (Pulse Width Modulation):** Used to control the blue status LED. By altering the duty cycle, distinct breathing animations are generated to indicate the active power mode, allowing multiple states to be communicated through a single LED.
* **UART (Debugging):** Serial communication is implemented for debugging and troubleshooting. **Note:** To safely use UART via USB, the physical battery must be disconnected using a soldering iron (to prevent device or computer damage from potential voltage spikes upon cable insertion), and a software flag (e.g., `ON_BATTERY`) must be set to False. The code can output real-time system health, BLE states, and sensor data.
* **Hardware Timers:** `millis()` is utilized to schedule non-blocking BLE transmissions and LED blinks, while `micros()` is used to calculate the highly precise time derivative (`dt`) required by the sensor fusion algorithms.
* **ADC (Analog-to-Digital Converter):** Reads the analog voltage from the battery circuit to calculate a linear estimation of the remaining capacity.

### Explanation of Software Functions

#### IMU Configuration and Reading Functions
* **`setMPUPowerState(bool awake)`**
  Sends I2C configuration commands to manage the IMU's power register. If `awake` is False, the MPU-6050 enters its native sleep mode to conserve power, as per the datasheet.
* **`setMPUSampleRate(uint8_t div)`**
  Adjusts the internal sample rate of the IMU by modifying the `SMPLRT_DIV` register. Used dynamically when switching between Normal mode (high frequency) and ECO mode (low frequency).
* **`configureMPUAccuracy()`**
  Initializes the MPU-6050 for optimal precision. It enables the Digital Low Pass Filter (DLPF) at 42Hz to hardware-filter hand tremors, sets the Gyroscope to max resolution (+/- 250 deg/s) and Accelerometer to +/- 2g. It also configures the physical INT pin to trigger when data is ready.
* **`readRawIMUToGlobal()`**
  Executes a fast I2C burst read of 14 consecutive registers containing the raw X, Y, and Z axes for both the accelerometer and the gyroscope, storing them in a global data structure.
* **`convertIMUToUnits()`**
  Converts the raw 16-bit integer values (LSB) provided by the IMU into standard physical units: 'g' for acceleration and 'degrees per second' for angular velocity, based on the sensor's configured sensitivity scale.
* **`applySensorFusion(float dt)`**
  Calculates absolute Pitch and Roll angles using gravity vectors from the accelerometer (`atan2`), and then fuses these values with the gyroscope data using a Kalman filter. It also integrates the Z-axis gyroscope data over time (`dt`) to calculate the Yaw angle.
* **`getAbsoluteAngles()`**
  Returns the final, filtered angles after subtracting the dynamic offsets. These offsets are captured whenever the user presses the "Center" button.

#### Data Processing and Transmission Functions
* **`mapFloat(float x, in_min, in_max, out_min, out_max)`**
  A custom floating-point mapping function. Unlike the native Arduino `map()` function which truncates decimals to integers (causing cursor stutter), this function preserves high-resolution floating-point data before mapping it to the 0-32767 absolute HID screen space.
* **`transmitHIDReport(float rollToUse, float yawToUse)`**
  The unified gateway for all Bluetooth transmissions. It takes the target angles, constrains them to physical limits (-45 to 45 degrees), maps them to screen coordinates, constructs the 6-byte HID array (including button states and scroll wheel), and notifies the BLE client.
* **`pushButtonStateEvent()`**
  An asynchronous trigger function. It bypasses the standard time-delayed transmission loop to instantly push an HID report whenever a button state changes, ensuring that clicks and scrolls feel immediately responsive to the user.
* **`mpuInterruptSR()`**
  The Interrupt Service Routine (ISR). An ultra-fast function loaded in RAM that simply sets a `mpuDataReady` boolean flag to true the exact microsecond the IMU pulses the hardware interrupt pin.

### Sensor Calibration

The MPU-6050 comes with basic factory calibration, but physical orientation and Micro-Electro-Mechanical Systems (MEMS) noise require dynamic software filtering to be usable as a high-precision pointer. 

To achieve this, the software implements a custom 1D **Kalman Filter** applied independently to the Pitch and Roll axes. This algorithm uses the accelerometer as a long-term, stable absolute reference (gravity) and the gyroscope for immediate, fast-changing movements. This sensor fusion effectively eliminates mechanical hand jitter and prevents sensor drift on those axes.

However, because the Z-axis (Yaw) is parallel to the gravity vector, the accelerometer cannot be used to correct it. The Yaw angle relies purely on integrating the gyroscope data over time. Inevitably, minor mathematical errors accumulate, causing the cursor to slowly "drift" horizontally even when the device is still. To solve this, the software relies on the user pressing the physical "Center" button. This action captures the current drifted angles and applies them as a negative offset (`angleOffsetYaw`), instantly recalibrating the device to the user's current physical position.

### Validation Methodology

To validate that the device operates according to specifications, I utilized it extensively on my personal laptop. The scroll and click buttons, as well as the cursor tracking and BLE connectivity, proved highly functional. I was able to open a new browser tab, navigate to YouTube, scroll through the video list, and select a video. Finally, I successfully closed the tab, demonstrating that the cursor precision is high enough for fine UI interactions.

Additionally, I conducted a presentation test, successfully scrolling through a PowerPoint slideshow and using the cursor to point exactly at specific elements on the slides. 

Hardware interactions were also validated: the centering button correctly zeroed the cursor to the middle of the screen. The mode button successfully cycled through states, with the blue LED animating accordingly. Upon activating ECO mode, the cursor movement became visibly stuttered (updating 5 times per second), confirming the low-power logic works. Finally, in Paused mode, I was able to comfortably use a standard computer touchpad without the ESP32 device interfering in any way with the cursor position.

[**Watch the explanatory video here**](https://youtu.be/NAPW-6039hU)

## Results

The device works as expected. The IMU successfully guides the cursor on the screen in a quite precise manner, though I cannot completely filter the hand jittering. Due to the Kalman filter not working for the yaw axis of the gyroscope I can see that the cursor slowly drifts left or right, though manageable. The battery lasts for at least a few hours of active normal use, though it can last a long time turned off (deep sleep). The air mouse charges in between one and two hours. BLE connectivity is fast enough to assure responsivity, even though not as smooth as a regular mouse.

[**Explanatory video linked here**](https://youtu.be/NAPW-6039hU)

## Conclusions

This project was fun to build, experimenting with the ESP32 platform, Inertial Measurement Units, working with batteries and Bluetooth Low Energy (BLE). The final device successfully connects to the computer using BLE and guides the cursor in a manageable fashion. It is a prototype that proves that presenting and browsing from a distance can be made easy.

## Journal

* **09.05.2026:** The initial version of this page is available, posted the introduction, general description and the block schema.
* **11-12.05.2026:** Finished soldering the power assembly part and the rest of the circuit separately. Tested the power assembly part using a multimeter successfully. Tested the LEDs, buttons, IMU, and ADC voltage measurement connections using a simple script.
* **14-16.05.2026:** Managed to connect the capacitors and finished soldering the power assembly to the ESP32. LED test ran using battery power. Strengthened weak wiring. The battery can now be disconnected using jumper wires (for debugging).
* **16.05.2026:** Updated the hardware chapter of this page. The hardware is now complete and passes the basic tests.
* **18-20.05.2026:** Finished the software part of the project and used the device.
* **21-22.05.2026:** Written the documentation of the software, updated the OCW page and filemd the explanatory video of the project. Created and linked the github repo of the project.

## Bibliography / Resources

* [1] **Espressif Systems** - [Datasheet ESP32 (WROOM-32D)](https://www.espressif.com/sites/default/files/documentation/esp32-wroom-32d_esp32-wroom-32u_datasheet_en.pdf)
* [2] **InvenSense** - [Datasheet MPU-6050](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet1.pdf)
* [3] **PowerCore** - [Datasheet TP4056 (Charger)](https://dlnmh9ip6v2uc.cloudfront.net/datasheets/Prototyping/TP4056.pdf)
* [4] **Aerosemi** - [Datasheet MT3608 (Step-up)](https://www.olimex.com/Products/Breadboarding/BB-PWR-3608/resources/MT3608.pdf)
