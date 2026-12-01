# 13. Pinky Pro Screen (LCD) and LED Bar — Command Sheet

- This sheet lists the terminal commands typed in the video and the values entered on screen, in order. It follows [12. Pinky Pro Sensors](../12_pinky_sensors/README.md).

- The face images are the PNG files in `~/nvidia-dli-lecture/work/pinky_faces/`, made in Section 1 of Lesson 11 (angry · basic · bored · fun · happy · hello · interest · sad).

## 1. Setup

```bash
cd ~/isaacsim
./isaac-sim.sh
```

- `File > Open` → `~/nvidia-dli-lecture/work/pinky_gui.usd`

## 2. Click Order on Screen

### Screen (LCD)

| Step | Action | Value |
|---|---|---|
| 1 | Right-click `pinky > screen_mount` → `Create > Mesh > Plane` | |
| 2 | Double-click `Plane` → name | `LCD` |
| 3 | Translate | `0.0173`, `0`, `-0.0035` |
| 4 | Orient | `90`, `90`, `0` |
| 5 | Scale | `0.052`, `0.039`, `1` |
| 6 | With `LCD` selected, `Create > Materials > OmniPBR` | `World > Looks > OmniPBR` appears |
| 7 | Double-click `OmniPBR` → name | `LCD_Material` |
| 8 | Select `LCD_Material` → expand `Albedo` in Property → Albedo Map | the path below → Enter |
| 9 | Expand `Emissive` → check Enable Emission | |
| 10 | Emissive Color map | the same path → Enter |
| 11 | R · G · B of Emissive Color (`Ctrl` + click a number field, then type) | `1`, `1`, `1` |

- Image path (replace `myname` with your user name):

```text
/home/myname/nvidia-dli-lecture/work/pinky_faces/basic.png
```

### LED Bar

| Step | Action | Value |
|---|---|---|
| 12 | Click `pinky > robot_lamp > visuals` | |
| 13 | `Create > Materials > OmniPBR` → name of the new `OmniPBR` | `LED_Material` |
| 14 | Select `visuals` again → Materials on selected models in Property → Strength | `Stronger than Descendants` |
| 15 | Select `LED_Material` → expand `Emissive` → check Enable Emission | |
| 16 | R · G · B of Emissive Color (`Ctrl` + click) | `0`, `1`, `0.2` |
| 17 | Emissive Intensity | `2000` |
| 18 | Change the color: Emissive Color | `1`, `0`, `0` (red) |
| 19 | ▶ Play → ■ Stop → `Ctrl` + `S` | |

## 3. The Same Thing in Code

- Close the Isaac Sim window first, then run this.

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 13_pinky_lcd_led/pinky_face_led.py
```

```text
Screen: /World/pinky/screen_mount/LCD — 52 mm wide × 39 mm high, face basic
LED   : /World/pinky/robot_lamp/visuals ← /World/Looks/LED_Material, color (0, 1, 0.2)
Photo saved: /home/pw/nvidia-dli-lecture/work/pinky_face.png
Result: The screen shows the face and the LED bar is on.
```

- The robot photo is saved as `work/pinky_face.png`.

## 4. Try Changing Things

```bash
~/isaacsim/python.sh 13_pinky_lcd_led/pinky_face_led.py --face happy --led 1 0 0
~/isaacsim/python.sh 13_pinky_lcd_led/pinky_face_led.py --led 0 0 0
~/isaacsim/python.sh 13_pinky_lcd_led/pinky_face_led.py --show
~/isaacsim/python.sh 13_pinky_lcd_led/pinky_face_led.py --keyboard
```

| Option | Result |
|---|---|
| `--face NAME` | Changes the face (angry · basic · bored · fun · happy · hello · interest · sad) |
| `--led R G B` | LED color (0 ~ 1). `0 0 0` turns it off |
| `--show` | Opens a window and changes the 8 faces and the LED color every 2 seconds |
| `--keyboard` | Opens a window; drive with W A S D |

## Troubleshooting

| Symptom | Fix |
|---|---|
| `Face image not found` | Run Section 1 (Setup) of Lesson 11 first |
| The screen looks reddish | Emissive Color is at its default (1, 0.1, 0.1) → set it to (1, 1, 1) |
| The face lies on its side | Check that Orient of `LCD` is (`90`, `90`, `0`) |
| Cannot type into a number field | The color fields are sliders; `Ctrl` + click one to type a number directly |
| The LED color does not change | Check that Strength of `visuals` is `Stronger than Descendants` |

## All Options

| Option | Meaning |
|---|---|
| `--face NAME` | Face (default `basic`) |
| `--led R G B` | LED color (default `0 1 0.2`) |
| `--image PATH` | Path to save the robot photo to (default `work/pinky_face.png`) |
| `--show` | Cycles through the faces · LED colors (window) |
| `--keyboard` | Opens a window; drive with W A S D |
| `--gui` | Opens a window |
| `--save USD` | Saves the scene before Play |
