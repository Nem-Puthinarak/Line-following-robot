## MINI Project
# GROUP LAB 3: NEM Puthinarak, HONG sivhuy

## Instruction 
# Line Following Robot

Raspberry Pi + USB camera follows a black line; ESP32 drives the 4 motors.

## Files
- `line_follower/line_follower.ino` – ESP32 motor code
- `line_follower.py` – Raspberry Pi line following + video stream

## 1. Upload to ESP32 (PC)
1. Open `line_follower/line_follower.ino` in Arduino IDE.
2. Board: **ESP32 Dev Module** (esp32 core **2.0.17**), pick the COM port.
3. Click **Upload**.

## 2. Connect
- ESP32 → Pi with a USB **data** cable
- USB camera → Pi, pointing down at the line
- Motor battery ON

## 3. Install (Pi, first time)
```
pip install flask opencv-python numpy pyserial --break-system-packages
```

## 4. Run (Pi)
Place the robot on the line, then:
```
python3 line_follower.py
```

## 5. Watch
Get the Pi's IP with `hostname -I`, then open `http://<pi-ip>:5000` on a device on the same Wi-Fi.

## 6. Stop
Press **Ctrl + C**.

## Troubleshooting
| Problem | Fix |
|---|---|
| ESP32 not found | Use a data cable; check `ls /dev/ttyUSB*` |
| Line not detected | Adjust `BLACK_V_MAX` (line should be white in the mask preview) |
| Robot sways | Lower `KP` / `BASE_SPEED` |
| Misses sharp turns | Raise `KP` |
| Wheels don't move | Serial Monitor (115200), send `DRIVE,60,60` |

## Video demonstration : 
# Camera feed : https://youtube.com/watch?v=p2_DKqzTB_0&si=bFXAD-YwuVJujddm
# Top view: https://www.youtube.com/shorts/Rh3CJ0ApVTQ?si=gI3UBVRoJzcN31_Z
