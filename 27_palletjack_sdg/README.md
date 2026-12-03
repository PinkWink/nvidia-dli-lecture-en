# 27. Making Synthetic Data: A Warehouse Pallet Jack Dataset with Replicator — Command Sheet

- The terminal commands typed in the video and their expected output, in order. It follows [26. Imitating HIL](../26_hil/README.md).

| File |
|---|
| [make_dataset.py](make_dataset.py) |

## 1. Synthetic Data (SDG)

### Why Make It

- Training an object detection model needs hundreds to thousands of "image + box around the object" pairs. Taking photos in a real warehouse and having a person draw the boxes takes a long time.
- The simulator already knows which pixel belongs to which object. So it can output the image and the label together. This is Synthetic Data Generation.
- Situations that are hard to collect in reality, such as dim lighting or scenes hidden behind objects, can also be made in any amount.

### Four Steps

### Domain Randomization

- Changing the conditions for every image is called **domain randomization**.
- If the lighting and the positions are always the same, the model memorizes "that position in that lighting". If the conditions keep changing, it learns the shape of the pallet jack itself.
- What this lesson changes: the camera position, the position · direction · color of the pallet jacks, the distractors, and the ceiling lights.

### Difference from Lesson 19

| | Lesson 19 (road masks) | Lesson 27 (pallet jack boxes) |
|---|---|---|
| Label | A road class for every pixel | One box per pallet jack |
| How the label was made | Computed directly from the distance image and the ground map | Replicator makes it from the semantic labels |
| Changed for every image | Camera position, sun | Camera, pallet jacks, distractors, lights |
| Saving | Directly as PNG | Replicator's Writer (KITTI format) |

### Relation to the NVIDIA Example

- The setup of this lesson follows the example published by NVIDIA, [synthetic_data_generation_training_workflow](https://github.com/NVIDIA-AI-IOT/synthetic_data_generation_training_workflow). The warehouse, the 3 pallet jack models, the distractors and the KITTI format are the same.
- The code of that example uses the names of Isaac Sim 4.x. `make_dataset.py` of this lesson is the same setup rewritten briefly with the names of Isaac Sim 5.1.
- The example makes 5,000 images. This lesson reduces it to 600.

## 2. Running

### 500 Images of the Warehouse with Distractors

```bash
cd ~/nvidia-dli-lecture
git pull
~/isaacsim/python.sh 27_palletjack_sdg/make_dataset.py
```

```text
Making 500 images in the warehouse → /home/user/nvidia-dli-lecture/work/palletjack_dataset/warehouse
Saved: 500 images, 1476 pallet jack boxes, 52 s
  Images showing 0 pallet jacks: 57
  Images showing 1 pallet jacks: 61
  Images showing 2 pallet jacks: 82
  Images showing 3 pallet jacks: 99
  Images showing 4 pallet jacks: 86
  Images showing 5 pallet jacks: 80
  Images showing 6 pallet jacks: 35
```

- Lesson PC (RTX 5060 Ti): 1 minute including the time Isaac Sim takes to start, folder size 345 MB.
- Even with the same seed, the number of boxes and images differed a little on every run on the lesson PC (three runs: 1,411 · 1,430 · 1,476 boxes). The 100 images below gave 290 boxes both times.
- The first run takes longer to prepare (156 s on the lesson PC).
- The warehouse and pallet jack models are fetched from the NVIDIA server. The first run takes longer because of the download. The times of the lesson PC were measured with everything already downloaded.
- The 57 images without a single pallet jack are needed too. The model learns "to answer none when there is none".

### 100 Images of the Warehouse without Distractors

```bash
~/isaacsim/python.sh 27_palletjack_sdg/make_dataset.py --count 100 --plain --seed 1 \
    --out work/palletjack_dataset/plain
```

```text
Making 100 images in the warehouse → /home/user/nvidia-dli-lecture/work/palletjack_dataset/plain
Saved: 100 images, 290 pallet jack boxes, 18 s
```

- `--plain` places no distractors. `--seed 1` changes the random seed so that the scenes differ from the 500 images.
- The next lesson compares a model trained on only these 100 images with a model trained on all 600.

### Watching with a Window

```bash
~/isaacsim/python.sh 27_palletjack_sdg/make_dataset.py --count 120 --gui --out work/palletjack_dataset/test
```

- The screen changes quickly. This is the camera · pallet jacks · distractors · lights being drawn anew for every image. The window closes by itself when everything is made.
- The white and blue carts are the pallet jacks, and the barrels · boxes · cones · signs are the distractors.
- This is only a check, so you may delete the `work/palletjack_dataset/test` folder afterwards.

## 3. Looking at the Result

### Folders

```bash
ls work/palletjack_dataset/warehouse work/palletjack_dataset/warehouse/Camera
```

```text
work/palletjack_dataset/warehouse:
Camera  metadata.txt

work/palletjack_dataset/warehouse/Camera:
depth  instance_segmentation  object_detection  rgb  semantic  semantic_segmentation
```

| Folder | Contents |
|---|---|
| `rgb/N.png` | Images used for training (960 × 544) |
| `object_detection/N.txt` | Box labels. One file per image |
| The rest | Saved along by KittiWriter. Not used in this lesson |

### One Label File

```bash
grep palletjack work/palletjack_dataset/warehouse/Camera/object_detection/3.txt
```

```text
palletjack 0.00 1 0.00 378 80 540 243 0.00 0.00 0.00 0.00 0.00 0.00 0.00
palletjack 0.00 0 0.00 156 450 253 543 0.00 0.00 0.00 0.00 0.00 0.00 0.00
palletjack 0.00 0 0.00 474 48 613 163 0.00 0.00 0.00 0.00 0.00 0.00 0.00
```

- This is the KITTI format. The first item is the name, and the four numbers from the fifth item on are the top left (x1, y1) and bottom right (x2, y2) pixels of the box. The rest is not used in this lesson.
- If you open the file without `grep`, there are also lines such as `pillar`, `wall` and `floor`. These are semantic labels that the warehouse model already had. The next lesson keeps only `palletjack`.

### A Picture with the Boxes Drawn

- The three boxes of the file above, drawn on image 3.

### Eight Images

- Bright scenes, dark scenes and colored lighting are mixed. The color of the pallet jacks also differs from image to image.
- Pallet jacks that are only partly visible have boxes too.

## 4. Reading the Code

- The important parts of `27_palletjack_sdg/make_dataset.py`.

### ① Scene and Semantic Labels

```python
omni.usd.get_context().open_stage(WAREHOUSE)

jacks = rep.create.group([rep.create.from_usd(path, semantics=[("class", "palletjack")], count=2)
                          for path in PALLETJACKS])
props = None if args.plain else rep.create.group([rep.create.from_usd(path, count=2) for path in DISTRACTORS])
camera = rep.create.camera(clipping_range=(0.1, 1000000))
```

- It opens the warehouse and places 2 each of the 3 pallet jack models. `semantics=[("class", "palletjack")]` is the **semantic label**. The `palletjack` in the label files comes from here.
- The 10 distractor models are placed 2 each, without a label. The model learns them as "things that are not a pallet jack".

### ② What Changes for Every Image

```python
with rep.trigger.on_frame(num_frames=args.count):
    with camera:
        rep.modify.pose(position=rep.distribution.uniform((-9.0, -11.0, 0.5), (7.0, 15.0, 4.0)), look_at=(0, 0, 0))
    with jacks:
        rep.modify.pose(position=rep.distribution.uniform(AREA_LOW, AREA_HIGH),
                        rotation=rep.distribution.uniform((0, 0, 0), (0, 0, 360)), scale=0.01)
    with rep.get.prims(path_pattern="SteerAxles"):
        rep.randomizer.color(colors=rep.distribution.uniform((0, 0, 0), (1, 1, 1)))
    with rep.get.prims(path_pattern="RectLight"):
        rep.modify.attribute("color", rep.distribution.uniform((0.3, 0.3, 0.3), (1, 1, 1)))
        rep.modify.attribute("intensity", rep.distribution.uniform(3000.0, 25000.0))
        rep.modify.visibility(rep.distribution.choice([True, True, False]))
```

- What is written inside `rep.trigger.on_frame` is drawn anew **for every image**.
- `rep.distribution.uniform(low, high)` draws evenly between the two values.
- The camera is placed anywhere in the warehouse and always looks at the middle `(0, 0, 0)`. Its height is 0.5 ~ 4 m.
- The pallet jack models are made in cm, so they are shrunk with `scale=0.01`.
- The ceiling lights change color and brightness, and about one in three is turned off.

### ③ Saving and Running

```python
writer = rep.WriterRegistry.get("KittiWriter")
writer.initialize(output_dir=str(OUT), omit_semantic_type=True)
writer.attach(rep.create.render_product(camera, (args.width, args.height)))
rep.orchestrator.run_until_complete(num_frames=args.count)
```

- `KittiWriter` saves the images and the box labels. `render_product` is "the result of drawing this camera at this size".
- `run_until_complete` repeats "change → draw → save" for the set number of images.

## 5. Summary

- **Synthetic data**: the simulator makes the image and the label together. Nobody draws boxes by hand.
- **Replicator**: attach semantic labels, define what changes for every image, attach a Writer and run.
- **Domain randomization**: the camera · objects · distractors · lights change for every image, so that the model does not memorize a single condition.
- What was made: 500 images with distractors (1,476 boxes) and 100 without (290 boxes).

### Limits

- 600 images is a small amount. The NVIDIA example makes 5,000 and also changes the materials of the floor and walls. This lesson does not change materials.
- The range of the light intensity (3,000 ~ 25,000) was chosen by looking at the resulting pictures. Too high and the image is washed out to white.

### Next Lesson

- A YOLO model is trained on this data and tested on photos of a real warehouse.
