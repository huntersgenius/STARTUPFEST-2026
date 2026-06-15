# High-Performance Line Follower Robot: Engineering Design Report
**Project Name:** "AeroGlide-X1"  
**Classification:** Professional/Open Category Competition Line Follower  
**Target Performance:** Max Speed > 4.5 m/s, Max Cornering Acceleration > 4.0G  

---

## 1. Chassis Geometry and Dimensions
To balance agility, high-speed stability, and sensor lead time, a hybrid "boom-deck" geometry is recommended:

| Dimension Parameter | Recommended Value | Engineering Justification |
| :--- | :--- | :--- |
| **Total Length** | 240 mm | Maximizes sensor preview distance while keeping the moment of inertia manageable. |
| **Total Width** | 130 mm | Stays within standard 150mm competition limits while offering a wide track width for lateral stability. |
| **Wheelbase Width** | 110 mm | Distance between tire centerlines. Wide track prevents high-speed rolling/tipping. |
| **Chassis Ground Clearance** | 1.5 mm | Keeps the center of gravity ultra-low. Minimizes air leakage into the suction chamber. |
| **Skirt-to-Track Clearance** | 0.5 mm | Silicon skirt hangs close to the track to maintain vacuum seal without dragging. |
| **Sensor Boom Extension** | 110 mm | Distance from front axle to sensor line. Allows the MCU to receive curve data ~25ms before the wheels reach the curve at 4.5 m/s. |
| **Wheel Diameter** | 22 mm | Small wheels lower the motor shafts, minimizing CoG and reducing torque requirements. |
| **Tire Width** | 15 mm | Wide tires maximize contact patch area for mechanical grip. |

---

## 2. Materials and Manufacturing Methods

### 2.1 Carbon Fiber (CF) Sandwich Plates
- **Bottom Chassis Plate (1.5mm Thickness)**: High-modulus carbon fiber CNC-milled sheet. Milled with lightweight truss cutouts where structure is unstressed, leaving a solid central plate for the vacuum chamber.
- **Top Electronics Plate (1.0mm Thickness)**: Acts as a mounting deck for the microcontroller and battery. Connected to the bottom plate via 10mm black anodized aluminum M2.5 standoffs.

### 2.2 CNC 6061-T6 Aluminum Wheel Hubs
- Ultra-lightweight rims turned on a lathe with integrated D-cut keyways to lock directly onto the motor shafts. Rim flanges prevent tires from rolling off under heavy lateral cornering forces.

### 2.3 Cast Silicone Tires (Shore 15A - 20A)
- Rims are inserted into a custom 3D-printed mold. High-grade addition-cure liquid silicone (e.g., Smooth-On Sorta-Clear 18 or Mold Star 15) is injected. Soft silicone provides extremely high coefficients of friction ($\mu \approx 1.2 - 1.4$) on standard track surfaces (vinyl/glossy paper). *Tires must be cleaned with isopropyl alcohol before every run.*

### 2.4 SLS/MJF 3D-Printed Parts
- **Sensor Boom Bracket**: Printed in Nylon 12 (PA12) using Selective Laser Sintering (SLS) for high stiffness-to-weight ratio.
- **Vacuum Duct & EDF Housing**: Multi Jet Fusion (MJF) printed in PA12, providing airtight walls and precise tolerances for mounting the high-RPM brushless fan.
- **Teflon front support**: Two low-profile PTFE domes mounted under the sensor boom to prevent the array from scratching the track during braking.

---

## 3. Component Specifications

```mermaid
graph TD
    A[3S Li-Po Battery: 11.1V 350mAh 75C] -->|11.1V Direct| B(Brushless ESC)
    A -->|11.1V Direct| C(Discrete Dual H-Bridge)
    A -->|11.1V Direct| D(Switching Regulator 5V/3A)
    B -->|3-Phase AC| E(EDF Brushless Outrunner)
    C -->|PWM Control| F(Maxon DCX16S Motors)
    D -->|5V Rail| G(Low Dropout LDO Regulator 3.3V)
    D -->|5V Rail| H(IR Emitter Array)
    G -->|3.3V Rail| I(STM32H7 Microcontroller)
    G -->|3.3V Rail| J(Reflectance Sensors & IMU)
```

### 3.1 Motors & Drive System
- **Drive Motors**: Two **Maxon DCX16S 12V Coreless DC Motors** with GP16A 5.4:1 planetary gearboxes. Coreless motors offer an extremely low rotor moment of inertia, enabling near-instantaneous acceleration and braking.
- **Encoders**: Integrated Maxon ENX 16 Easy (1024 counts per turn). Enables precise wheel velocity loops and distance tracking.
- **Vacuum Fan (EDF)**: Custom housing with a **FMS 30mm 11-blade EDF rotor** powered by a 14000KV brushless outrunner motor (run by a 20A electronic speed controller). It draws up to 10A at 11.1V, spinning at ~100,000 RPM.

### 3.2 Sensor Array
- **Emitter/Receiver Pairs**: 16 channels of **QRE1113GR** miniature reflective photoreflectors spaced at 7.5mm.
- **Layout**: Arranged in an inverted arc (crescent shape) facing forward. The arc ensures that during steep turns, the outer sensors detect the line earlier than a straight array would.
- **IMU**: **BMI270** 6-axis inertial measurement unit connected via SPI. Provides high-frequency angular rate (gyro) data for turn stabilization and slip detection.

### 3.3 Controller & Power Delivery
- **Microcontroller**: **STM32H743VIT6** (ARM Cortex-M7 running at 480 MHz, 2MB Flash, 1MB RAM). Process sensor ADC readings, run the Kalman filter, compute the control loop, and perform track mapping in real-time.
- **Motor Drivers**: Custom H-Bridge using dual gate-drivers and ultra-low $R_{DS(on)}$ automotive N-channel MOSFETs (e.g., IAUC60N04S6N031, $R_{DS(on)} < 3\text{ m}\Omega$). Minimizes heat generation and maximizes power delivery.
- **Battery**: **3S 350mAh 75C Li-Po** (e.g., Tattu or BetaFPV). Continuous discharge rating of 26.25A, more than enough to supply both the vacuum fan (10A max) and the drive motors (up to 8A peak each during rapid braking/acceleration).

---

## 4. Component Layout & Weight Distribution

### 4.1 Layout Optimization
1. **Rear Axle Alignment**: The drive motors are placed transversely at the rear axle. This centers the heaviest mechanical components along the pivot axis, reducing the rotational inertia of the robot during yaw adjustments.
2. **Central Vacuum Chamber**: Positioned directly between the front skids and the rear wheels, aligned with the Center of Gravity (CoG). This ensures the downward suction force is distributed evenly across all contact points, preventing pitching or lifting.
3. **Battery Placement**: Placed directly on the bottom chassis plate inside the vacuum chamber boundaries or immediately behind it, as low as possible. This minimizes the vertical center of gravity ($H_{CoG} \approx 6\text{ mm}$ off the track).
4. **Vertical Stacking**:
   - **Bottom Level**: Motors, tires, vacuum chamber skirt, battery.
   - **Upper Level**: Custom PCB containing STM32H7, MOSFETs, and voltage regulators.

### 4.2 Center of Gravity (CoG) & Weight Distribution Analysis
- **Target Weight Breakdowns**:
  - Carbon Fiber Plates & Hardware: 45g
  - Motors & Gearboxes (x2): 70g
  - Wheels & Tires (x2): 20g
  - Brushless EDF & ESC: 45g
  - Battery (3S 350mAh): 35g
  - Electronics & Cables: 35g
  - **Total Mass ($m$)**: **250 grams**
- **CoG Target**: 15mm ahead of the rear axle. Placing the CoG slightly forward of the rear axle ensures that the front skids maintain contact with the track, ensuring that the sensor array maintains a constant height (1.5mm) above the line, preventing reading fluctuations.

---

## 5. Suction Aerodynamics and Traction Physics
The secret to high cornering speed is increasing the maximum friction force ($F_{friction} = \mu \cdot N$). Without suction:

$$N = m \cdot g = 0.25\text{ kg} \times 9.81\text{ m/s}^2 = 2.45\text{ N}$$

If $\mu = 1.2$, the maximum lateral cornering force is:

$$F_{max} = 1.2 \times 2.45\text{ N} = 2.94\text{ N}$$

Maximum lateral acceleration before sliding:

$$a_{max} = \frac{F_{max}}{m} = \frac{2.94}{0.25} = 11.76\text{ m/s}^2 \approx 1.2\text{G}$$

### With Active Suction:
Our vacuum chamber has an area $A = 80\text{ cm}^2 = 0.008\text{ m}^2$. The EDF generates a pressure drop $\Delta P = -50\text{ mbar} = -5000\text{ Pa}$.
The suction force ($F_{suction}$) is:

$$F_{suction} = \Delta P \times A = 5000\text{ Pa} \times 0.008\text{ m}^2 = 40\text{ N}$$

The new normal force is:

$$N_{total} = (m \cdot g) + F_{suction} = 2.45\text{ N} + 40\text{ N} = 42.45\text{ N}$$

This creates a virtual mass of **4.3 kg** for traction, while keeping actual inertia at **0.25 kg**! The new maximum lateral force is:

$$F_{max\_suction} = 1.2 \times 42.45\text{ N} = 50.94\text{ N}$$

Theoretical maximum lateral acceleration:

$$a_{max\_suction} = \frac{F_{max\_suction}}{m} = \frac{50.94}{0.25} = 203.7\text{ m/s}^2 \approx 20.7\text{G}$$

*Note: In reality, leakage, tire deformation under load, and motor torque limits restrict actual cornering acceleration to 3.5G - 4.5G. However, this is still 300% faster than a non-suction robot.*

---

## 6. Software Control Loop & Track Mapping Strategy

### 6.1 Cascaded Control Loops
The firmware runs at $2\text{ kHz}$ (every $0.5\text{ ms}$) on the STM32H7:
1. **Line Estimation (2 kHz)**:
   - Readings from the 16 sensors are normalized and calibrated.
   - Line position is calculated using a Center of Gravity method or spline interpolation:
     
     $$x_{line} = \frac{\sum (i \cdot S_i)}{\sum S_i}$$
     
     Where $S_i$ is the intensity of sensor $i$.
2. **Yaw Rate Loop (1 kHz)**:
   - A PID controller tracks the target angular velocity. The error is the difference between the target turn rate (derived from $x_{line}$) and the actual yaw rate measured by the IMU gyro.
   - Output: Differential steering speed ($\Delta \omega$).
3. **Motor Velocity Loop (2 kHz)**:
   - Pixels-to-velocity calculation based on encoder feedback.
   - Adjusts PWM signals using PI controllers to ensure both wheels track their respective target speeds:
     
     $$V_{left} = V_{base} - \Delta \omega, \quad V_{right} = V_{base} + \Delta \omega$$

### 6.2 Advanced Track Mapping (The Two-Lap Strategy)
For championship runs, the robot does not rely solely on reactive PID. Instead, it utilizes a learning run:

```mermaid
stateDiagram-v2
    [*] --> Lap1_Learning: Initialize Safe Speed (1.5 m/s)
    Lap1_Learning --> Map_Processing: Track Finish Line Detected
    Map_Processing --> Lap2_Racing: Calculate Velocity Profile (Braking Zones)
    Lap2_Racing --> Lap2_Racing: Execute Target Velocity Profile using Encoders
    Lap2_Racing --> [*]: Race Completed
```

- **Lap 1 (Learning Run)**: The robot traverses the track at a safe speed ($1.5\text{ m/s}$). It records:
  - Wheel encoder distance ($s$).
  - Gyro yaw rate ($\omega$) to compute curvature ($C = \omega / V$).
  - Locations of start/finish markers, intersections, and sharp turns.
- **Post-Lap Processing**:
  - The MCU filters the recorded track data to build a distance-based curvature profile.
  - Forward-backward velocity profiling is run: for each segment, the maximum speed is calculated based on allowable lateral acceleration ($a_{max\_lateral} \approx 4\text{G}$):
    
    $$V_{max} = \sqrt{\frac{a_{max\_lateral}}{C}}$$
    
  - Braking points are computed backward from corners using maximum deceleration capacity ($a_{decel} \approx 2.5\text{G}$).
- **Lap 2 (Racing Run)**: The robot executes the computed velocity profile. Since it knows a corner is coming *before* the sensor array reaches it, it can brake precisely on time, maintaining maximum speed on straights.

---

## 7. Cable Management Strategy
Due to the ultra-low clearance (1.5mm) and high vibrations from the EDF (100k RPM), wiring must be meticulously structured:
- **Flexible Flat Cables (FFC)**: Used to connect the front sensor array board to the main motherboard. FFCs are lightweight, flat, and can be taped directly to the carbon fiber sensor boom, reducing aerodynamic drag.
- **Power Wiring**: 20 AWG ultra-flexible silicone wire for the brushless ESC and main battery connectors. These are twisted to minimize electromagnetic interference (EMI) that could corrupt IMU or encoder readings.
- **Internal Routing**: Power cables run on the upper deck, while signal lines run on the bottom plate, separated by the ground plane of the PCB. Custom 3D printed clips lock cables in place, ensuring they never touch the wheels or drag on the track.

---

## 8. Potential Failure Modes and Mitigations

| Failure Mode | Root Cause | Engineering Mitigation |
| :--- | :--- | :--- |
| **Loss of Suction** | Skirt lifts or tears on uneven track seams. | Use a double-layer skirt: outer layer 0.2mm soft silicone, inner layer thin PTFE tape to slide smoothly over joints without wear. |
| **Tire Slippage** | Dust accumulation on soft silicone tires. | Incorporate an adhesive cleaning roll on the starting grid; clean tires with isopropyl alcohol. Program traction control in software to detect wheel slip (wheel speed vs. IMU speed) and reduce torque. |
| **Sensor Saturation** | Ambient arena lighting (sunlight or strobe flashes). | Use modulated IR emitters (e.g., pulsing at 40 kHz) and pass sensor signals through hardware bandpass filters or software differential readings (LED On - LED Off). |
| **EDF Current Spikes** | Motor startup or blade stall. | Use an ESC with active current limiting. Add a massive low-ESR capacitor pack (e.g., 470uF) on the power rails to prevent MCU brownouts during motor spikes. |
| **Braking Pitch-Over** | Extreme deceleration causes front boom to strike track. | Place low-friction PTFE skids on the underside of the sensor boom. Calibrate decelerations to avoid lifting the rear wheels, keeping weight distribution balanced. |
