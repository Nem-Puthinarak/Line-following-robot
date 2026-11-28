# Line Following Robot – Mini Project

**Group Lab 3:** NEM Puthinarak, HONG Sivhuy

Raspberry Pi + USB camera follows a black line; ESP32 drives the 4 motors.

## Video Demonstration
- **Camera feed:** https://youtube.com/watch?v=p2_DKqzTB_0
- **Top view:** https://www.youtube.com/shorts/Rh3CJ0ApVTQ

## Hardware
<img width="960" height="1280" alt="image" src="https://github.com/user-attachments/assets/5d472d97-d8e2-4e04-af71-95df2506b5f9" />
<img width="1440" height="2560" alt="image" src="https://github.com/user-attachments/assets/3c3648da-6f16-4948-b3ed-2f6304144eda" />


## Files
- `line_follower/line_follower.ino` – ESP32 motor code
- `line_follower.py` – Raspberry Pi line following + video stream

## Instructions

### 1. Upload to ESP32 (PC)
1. Open `line_follower/line_follower.ino` in Arduino IDE.
2. Board: **ESP32 Dev Module** (esp32 core **2.0.17**), pick the COM port.
3. Click **Upload**.

### 2. Connect
- ESP32 → Pi with a USB **data** cable
- USB camera → Pi, pointing down at the line
- Motor battery ON

### 3. Install (Pi, first time)
```
pip install flask opencv-python numpy pyserial --break-system-packages
```

### 4. Run (Pi)
Place the robot on the line, then:
```
python3 line_follower.py
```

### 5. Watch
Get the Pi's IP with `hostname -I`, then open `http://<pi-ip>:5000` on a device on the same Wi-Fi.

### 6. Stop
Press **Ctrl + C**.

## Troubleshooting
| Problem | Fix |
|---|---|
| ESP32 not found | Use a data cable; check `ls /dev/ttyUSB*` |
| Line not detected | Adjust `BLACK_V_MAX` (line should be white in the mask preview) |
| Robot sways | Lower `KP` / `BASE_SPEED` |
| Misses sharp turns | Raise `KP` |
| Wheels don't move | Serial Monitor (115200), send `DRIVE,60,60` |
