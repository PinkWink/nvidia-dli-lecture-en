"""Lesson 20: Train a segmentation model that recognizes the road (uses the PyTorch bundled with Isaac Sim).

    ~/isaacsim/python.sh 20_road_segmentation/train.py                  # train (saved to work/road_model)
    ~/isaacsim/python.sh 20_road_segmentation/train.py --epochs 60      # train longer
    ~/isaacsim/python.sh 20_road_segmentation/train.py --data work/road_dataset --out work/road_model

Needs: the data from Lesson 19 (work/road_dataset). No simulator window opens - python.sh is used only as a Python launcher.

What it makes (work/road_model)
    road_seg.pt         The model at its best point (PyTorch)
    road_seg.onnx       The same model in a format other programs can use (read by the ROS 2 node of the next lesson)
    history.csv · training.png      Loss and accuracy for each epoch
    predictions.png     6 validation images: image | ground truth | model answer
"""
import argparse
import csv
import os
import time

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
NAMES = ["other", "sidewalk", "road", "center line", "crosswalk"]            # class numbers 0 ~ 4 (Lesson 19)
PALETTE = np.array([(40, 40, 48), (232, 150, 190), (90, 96, 110), (250, 204, 60), (255, 255, 255)], dtype=np.uint8)
WIDTH, HEIGHT = 320, 180              # size fed to the model (half of the original 640 × 360). Smaller is faster
MEAN, STD = 0.5, 0.25                 # input normalization: (pixel / 255 - MEAN) / STD


# ---------------------------------------------------------------- Data
def load_split(data, name):
    """Read all images and ground truth of a list file (train.txt · val.txt) at once and return tensors (400 images fit in memory)."""
    with open(os.path.join(data, name + ".txt")) as f:
        ids = f.read().split()
    images = np.stack([np.asarray(Image.open(os.path.join(data, "images", i + ".png")).convert("RGB").resize((WIDTH, HEIGHT), Image.BILINEAR)) for i in ids])
    masks = np.stack([np.asarray(Image.open(os.path.join(data, "masks", i + ".png")).resize((WIDTH, HEIGHT), Image.NEAREST)) for i in ids])
    return torch.from_numpy(images).permute(0, 3, 1, 2).contiguous(), torch.from_numpy(masks).long()       # (N, 3, H, W) uint8, (N, H, W)


def normalize(images):
    return (images.float() / 255.0 - MEAN) / STD


def augment(images, masks):
    """Change the images a little on every training step: horizontal flip, brightness · contrast · color changes."""
    flip = torch.rand(images.shape[0], device=images.device) < 0.5
    images = torch.where(flip[:, None, None, None], images.flip(-1), images)
    masks = torch.where(flip[:, None, None], masks.flip(-1), masks)
    x = images.float() / 255.0
    n = x.shape[0]
    x = x * torch.empty(n, 1, 1, 1, device=x.device).uniform_(0.7, 1.3)                    # brightness
    mean = x.mean(dim=(1, 2, 3), keepdim=True)
    x = (x - mean) * torch.empty(n, 1, 1, 1, device=x.device).uniform_(0.75, 1.25) + mean  # contrast
    x = x * torch.empty(n, 3, 1, 1, device=x.device).uniform_(0.9, 1.1)                    # color (per channel)
    x = x + torch.randn_like(x) * 0.02                                                      # noise
    return (x.clamp(0.0, 1.0) - MEAN) / STD, masks


# ---------------------------------------------------------------- Model: a small U-Net
def block(cin, cout):
    return nn.Sequential(nn.Conv2d(cin, cout, 3, padding=1, bias=False), nn.BatchNorm2d(cout), nn.ReLU(inplace=True),
                         nn.Conv2d(cout, cout, 3, padding=1, bias=False), nn.BatchNorm2d(cout), nn.ReLU(inplace=True))


class RoadNet(nn.Module):
    """Shrink the image to extract features (encoder), then enlarge it again to decide the class of every pixel (decoder). Features from before shrinking are skip-connected."""

    def __init__(self, classes=len(NAMES), width=16):
        super().__init__()
        w = width
        self.enc1, self.enc2, self.enc3, self.enc4 = block(3, w), block(w, w * 2), block(w * 2, w * 4), block(w * 4, w * 8)
        self.dec3, self.dec2, self.dec1 = block(w * 8 + w * 4, w * 4), block(w * 4 + w * 2, w * 2), block(w * 2 + w, w)
        self.head = nn.Conv2d(w, classes, 1)

    def forward(self, x):
        e1 = self.enc1(x)                                    # 1/1 size
        e2 = self.enc2(F.max_pool2d(e1, 2))                  # 1/2
        e3 = self.enc3(F.max_pool2d(e2, 2))                  # 1/4
        e4 = self.enc4(F.max_pool2d(e3, 2))                  # 1/8
        d3 = self.dec3(torch.cat([F.interpolate(e4, size=e3.shape[-2:], mode="bilinear", align_corners=False), e3], dim=1))
        d2 = self.dec2(torch.cat([F.interpolate(d3, size=e2.shape[-2:], mode="bilinear", align_corners=False), e2], dim=1))
        d1 = self.dec1(torch.cat([F.interpolate(d2, size=e1.shape[-2:], mode="bilinear", align_corners=False), e1], dim=1))
        return self.head(d1)                                 # (N, number of classes, H, W): a score per class for every pixel


# ---------------------------------------------------------------- Evaluation
def evaluate(model, images, masks, weight, batch=40):
    """Loss and per-class IoU on the validation data. IoU = (area where ground truth and model answer overlap) ÷ (area of their union)."""
    model.eval()
    inter, union, loss_sum = torch.zeros(len(NAMES)), torch.zeros(len(NAMES)), 0.0
    predictions = []
    with torch.no_grad():
        for i in range(0, len(images), batch):
            x, y = normalize(images[i:i + batch]), masks[i:i + batch]
            out = model(x)
            loss_sum += F.cross_entropy(out, y, weight=weight).item() * len(x)
            p = out.argmax(1)
            predictions.append(p.cpu())
            for c in range(len(NAMES)):
                inter[c] += ((p == c) & (y == c)).sum().item()
                union[c] += ((p == c) | (y == c)).sum().item()
    return loss_sum / len(images), (inter / union.clamp(min=1)).numpy(), torch.cat(predictions)


def save_predictions(path, images, masks, predictions, count=6):
    rows = []
    for i in np.linspace(0, len(images) - 1, count).astype(int):
        image = images[i].permute(1, 2, 0).cpu().numpy()
        rows.append(np.concatenate([image, PALETTE[masks[i].cpu().numpy()], PALETTE[predictions[i].numpy()]], axis=1))
    Image.fromarray(np.concatenate(rows, axis=0)).save(path)


def save_curves(path, history):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    epochs = [h["epoch"] for h in history]
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4))
    a.plot(epochs, [h["train_loss"] for h in history], label="train")
    a.plot(epochs, [h["val_loss"] for h in history], label="val")
    a.set_xlabel("epoch"); a.set_ylabel("loss"); a.set_yscale("log"); a.legend(); a.grid(alpha=0.3)
    labels = ["other", "sidewalk", "road", "lane line", "crosswalk"]
    for c, label in enumerate(labels):
        b.plot(epochs, [h[f"iou_{c}"] for h in history], label=label)
    b.plot(epochs, [h["miou"] for h in history], "k--", label="mean")
    b.set_xlabel("epoch"); b.set_ylabel("IoU (val)"); b.set_ylim(0, 1); b.legend(loc="lower right"); b.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", default=os.path.join(REPO, "work", "road_dataset"), help="data folder from Lesson 19")
    parser.add_argument("--out", default=os.path.join(REPO, "work", "road_model"), help="folder to save the model to")
    parser.add_argument("--epochs", type=int, default=40)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--lr", type=float, default=2e-3, help="learning rate")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    torch.manual_seed(args.seed)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    out = os.path.abspath(os.path.expanduser(args.out))
    os.makedirs(out, exist_ok=True)
    if not os.path.exists(os.path.join(args.data, "train.txt")):
        raise SystemExit(f"No data found: {args.data}\nRun this first:  ~/isaacsim/python.sh 19_road_dataset/collect_dataset.py")

    train_x, train_y = [t.to(device) for t in load_split(args.data, "train")]
    val_x, val_y = [t.to(device) for t in load_split(args.data, "val")]
    # Give larger weights to classes with fewer pixels (center line · crosswalk) so they are not missed
    share = torch.bincount(train_y.flatten(), minlength=len(NAMES)).float() / train_y.numel()
    weight = (1.0 / share.clamp(min=1e-4)).sqrt()
    weight = (weight / weight.mean()).to(device)
    model = RoadNet().to(device)
    parameters = sum(p.numel() for p in model.parameters())
    print(f"Device {device} ({torch.cuda.get_device_name(0) if device == 'cuda' else 'CPU'}), PyTorch {torch.__version__}", flush=True)
    print(f"Training {len(train_x)} images · validation {len(val_x)} images, input {WIDTH} × {HEIGHT}, model parameters {parameters:,}", flush=True)
    print("Pixel share per class → weight: " + ", ".join(f"{n} {s * 100:.1f}% → {w:.2f}" for n, s, w in zip(NAMES, share.tolist(), weight.tolist())), flush=True)

    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-4)
    steps = args.epochs * -(-len(train_x) // args.batch)                 # total number of training steps
    scheduler = torch.optim.lr_scheduler.OneCycleLR(optimizer, max_lr=args.lr, total_steps=steps)
    history, best, start = [], -1.0, time.time()
    print(f"{'Epoch':>5} {'TrainLoss':>9} {'ValLoss':>9} {'Mean IoU':>8}   " + "  ".join(f"{n}" for n in NAMES), flush=True)
    for epoch in range(1, args.epochs + 1):
        model.train()
        order, total = torch.randperm(len(train_x), device=device), 0.0
        for i in range(0, len(order), args.batch):
            index = order[i:i + args.batch]
            x, y = augment(train_x[index], train_y[index])
            loss = F.cross_entropy(model(x), y, weight=weight)
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            scheduler.step()
            total += loss.item() * len(index)
        val_loss, iou, predictions = evaluate(model, val_x, val_y, weight)
        row = {"epoch": epoch, "train_loss": total / len(train_x), "val_loss": val_loss, "miou": float(iou.mean())}
        row.update({f"iou_{c}": float(v) for c, v in enumerate(iou)})
        history.append(row)
        mark = ""
        if row["miou"] > best:
            best, mark = row["miou"], " ← saved"
            torch.save({"model": model.state_dict(), "width": WIDTH, "height": HEIGHT, "mean": MEAN, "std": STD, "names": NAMES}, os.path.join(out, "road_seg.pt"))
            save_predictions(os.path.join(out, "predictions.png"), val_x, val_y, predictions)
        if epoch == 1 or epoch % 5 == 0 or epoch == args.epochs or mark:
            print(f"{epoch:5d} {row['train_loss']:9.4f} {val_loss:9.4f} {row['miou']:8.3f}   " + "  ".join(f"{v:.3f}" for v in iou) + mark, flush=True)
    print(f"Training time {time.time() - start:.0f} s. Best mean IoU {best:.3f}", flush=True)

    with open(os.path.join(out, "history.csv"), "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(history[0]))
        writer.writeheader()
        writer.writerows(history)
    save_curves(os.path.join(out, "training.png"), history)

    # Reload the best model and export it to ONNX: input (1, 3, 180, 320) normalized RGB → output (1, 5, 180, 320) per-class scores
    model.load_state_dict(torch.load(os.path.join(out, "road_seg.pt"), map_location=device)["model"])
    model.eval()
    onnx_path = os.path.join(out, "road_seg.onnx")
    torch.onnx.export(model, torch.zeros(1, 3, HEIGHT, WIDTH, device=device), onnx_path, input_names=["image"], output_names=["scores"], opset_version=13)
    _, iou, _ = evaluate(model, val_x, val_y, weight)
    print("Per-class IoU of the saved model (validation):", flush=True)
    for name, v in zip(NAMES, iou):
        print(f"  {name:<12} {v:.3f}", flush=True)
    print(f"Saved: {out}/road_seg.pt, road_seg.onnx ({os.path.getsize(onnx_path) / 1e6:.1f} MB), training.png, predictions.png", flush=True)
