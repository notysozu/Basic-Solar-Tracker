# 🌞 3-LDR Light Tracker using Arduino UNO + MG995 Servo

This is a simple but surprisingly effective **light-tracking Arduino project**.  
Using **3 LDR (Light Dependent Resistor) sensors** placed at equal angles and a **MG995 high-torque servo**, the system automatically rotates toward the direction of strongest light intensity.

Perfect for:
- Mini solar tracker demos  
- Robotics projects  
- Light-following mechanisms  
- Learning about analog sensors + smoothing + servo control  

---

## 🧰 Hardware Used
- **Arduino UNO**  
- **3x LDR sensors (5mm)**  
- **3x 10k resistors** (for voltage dividers)  
- **MG995 Servo Motor** (or SG90—works too, but with less torque)  
- Jumper wires + breadboard  
- External 5–6V supply for MG995 (recommended – servo draws high current)

---

## 🔌 Circuit Diagram (Text Version)

Each LDR is wired as a voltage divider:

```
5V ---- LDR ---- A0
|
10kΩ
|
GND
```

Repeat the same for A1 and A2.

### LDR Mapping
| Sensor | Pin | Meaning |
|--------|-----|---------|
| LDR Left  | A0 | L1 |
| LDR Middle| A1 | L2 |
| LDR Right | A2 | L3 |

### Servo Wiring (MG995)
- **Red**   → 5–6V external supply  
- **Brown/Black** → GND  
- **Yellow/Orange** → D2  
- **Common GND required:** Arduino GND ↔ Servo GND ↔ External supply GND  

---

## 🎯 What This Program Does

The project continuously reads the three LDRs, smooths their data using **exponential smoothing**, and determines where the light is coming from.

It supports **two modes**:

### 1️⃣ Normal Tracking (Smooth Angle)
A circular-mean algorithm (vector + atan2) estimates the direction  
and maps it to **0° → 180°** servo rotation.

### 2️⃣ Decisive Override (Fast Reaction)
If left and right sensors differ *a lot*, the servo instantly decides:
- Stronger on left → **move to 0°**  
- Stronger on right → **move to 180°**  

This prevents "hovering" at center and makes the tracking feel more natural.

### Other features
- **No delay() anywhere** → fully non-blocking  
- **Servo movement smoothing**  
- **Stability lock** to prevent jitter  
- **Gamma correction** to boost contrast between sensors  

---

## 🧪 Serial Output Example

The sketch prints real-time sensor and angle data:

```
L1:320 L2:450 L3:860 cand:175 locked:175 sAng:174
```

Where:  
- **L1 / L2 / L3** → smoothed intensity values (0–1023)  
- **cand** → candidate servo angle  
- **locked** → accepted, stable servo angle  
- **sAng** → smoothed computed angle  

---

## ▶️ How to Run
1. Install Arduino CLI or Arduino IDE
2. Connect Arduino UNO
3. Upload the code

```
arduino-cli compile --fqbn arduino:avr:uno .
arduino-cli upload -p /dev/ttyUSB0 --fqbn=arduino:avr:uno .
```
4. Open Serial Monitor
```
arduino-cli monitor -p /dev/ttyUSB0 -c baudrate=115200
```

## 📜 License

Feel free to modify or use this project in your own builds, demos, or college submissions.