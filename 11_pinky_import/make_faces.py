"""Save one frame, the one that shows the face best, from each Pinky Pro face GIF (pinky_emotion/emotion/*.gif) as a PNG.

    ~/isaacsim/python.sh 11_pinky_import/make_faces.py ~/pinky_pro/src/pinky_pro/pinky_emotion/emotion work/pinky_faces

An Isaac Sim material cannot use an animated GIF as a texture, so each GIF becomes one PNG. (Uses only PIL, does not start Isaac Sim)
"""
import glob
import os
import sys

from PIL import Image

source, target = (os.path.abspath(os.path.expanduser(p)) for p in sys.argv[1:3])
os.makedirs(target, exist_ok=True)


def drawn_pixels(frame):
    """Number of pixels that are not the background (the most common color). Used to pick the frame where the face is drawn largest."""
    small = frame.convert("RGB").resize((100, 75))
    colors = small.getcolors(100 * 75)
    background = max(colors)[1]
    return sum(count for count, color in colors if color != background)


for path in sorted(glob.glob(os.path.join(source, "*.gif"))):
    image = Image.open(path)
    best, best_score = 0, -1
    for index in range(0, getattr(image, "n_frames", 1), 4):     # check every 4th frame (some GIFs start with a blank frame)
        image.seek(index)
        score = drawn_pixels(image)
        if score > best_score:
            best, best_score = index, score
    image.seek(best)
    name = os.path.splitext(os.path.basename(path))[0] + ".png"
    image.convert("RGB").save(os.path.join(target, name))
    print(f"  {name}  {image.size[0]} × {image.size[1]}  (frame {best + 1})")
