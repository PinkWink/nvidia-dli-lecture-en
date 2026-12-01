"""Lesson 54: A thin wrapper that calls four pretrained AI models in the same way. All of them run with Hugging Face transformers.

    Name        Model                                             Input → output
    Ask         Qwen/Qwen3-VL-2B-Instruct                         image + question → answer as text
    Segment     shi-labs/oneformer_ade20k_swin_tiny               image → what each pixel is
    Distance    depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf    one image → distance per pixel [m]
    Find        google/owlv2-base-patch16-ensemble                image + names of things to find → boxes

The models are downloaded on the first call (~/.cache/huggingface, about 5 GB for the four). After that the downloaded ones are used.
Images are passed as RGB arrays of shape (height, width, 3).
"""
import time

import numpy as np
import torch
from PIL import Image

DEVICE = "cuda" if torch.cuda.is_available() else "cpu"
try:                                                            # hides the long reports printed while a model is read (errors still appear)
    from huggingface_hub.utils import disable_progress_bars
    from transformers.utils import logging
    logging.set_verbosity_error()
    logging.disable_progress_bar()
    disable_progress_bars()
except ImportError:
    pass


class Model:
    """Common: remembers the time taken to load the model (loaded) and the time of the last call (took) [s]."""

    def __init__(self):
        started = time.monotonic()
        self.load()
        self.loaded, self.took = time.monotonic() - started, 0.0

    def __call__(self, *args, **kwargs):
        started = time.monotonic()
        with torch.no_grad():
            answer = self.run(*args, **kwargs)
        self.took = time.monotonic() - started
        return answer


class Ask(Model):
    """Ask in words: ask(image, "How many cups are there?") → answer (text)."""
    name = "Qwen/Qwen3-VL-2B-Instruct"

    def load(self):
        from transformers import AutoModelForImageTextToText, AutoProcessor
        self.processor = AutoProcessor.from_pretrained(self.name)
        self.model = AutoModelForImageTextToText.from_pretrained(self.name, dtype=torch.bfloat16 if DEVICE == "cuda" else torch.float32, device_map=DEVICE).eval()

    def run(self, image, question, words=64):
        chat = [{"role": "user", "content": [{"type": "image", "image": Image.fromarray(image)}, {"type": "text", "text": question}]}]
        inputs = self.processor.apply_chat_template(chat, tokenize=True, add_generation_prompt=True, return_dict=True, return_tensors="pt").to(DEVICE)
        output = self.model.generate(**inputs, max_new_tokens=words, do_sample=False)
        return self.processor.decode(output[0][inputs["input_ids"].shape[1]:], skip_special_tokens=True).strip()


class Segment(Model):
    """What each pixel is: segment(image) → [(name, share of the image)] largest first. The mask is kept in self.mask."""
    name = "shi-labs/oneformer_ade20k_swin_tiny"

    def load(self):
        from transformers import OneFormerForUniversalSegmentation, OneFormerProcessor
        self.processor = OneFormerProcessor.from_pretrained(self.name)
        self.model = OneFormerForUniversalSegmentation.from_pretrained(self.name).to(DEVICE).eval()

    def run(self, image):
        inputs = self.processor(images=Image.fromarray(image), task_inputs=["semantic"], return_tensors="pt").to(DEVICE)
        self.mask = self.processor.post_process_semantic_segmentation(self.model(**inputs), target_sizes=[image.shape[:2]])[0].cpu().numpy()
        kinds, counts = np.unique(self.mask, return_counts=True)
        return sorted(((self.model.config.id2label[int(kind)], count / self.mask.size) for kind, count in zip(kinds, counts)), key=lambda item: -item[1])


class Distance(Model):
    """Guess distance from one image: distance(image) → (height, width) array [m]. Uses only the color image, no depth sensor."""
    name = "depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf"

    def load(self):
        from transformers import pipeline
        self.pipe = pipeline("depth-estimation", model=self.name, device=0 if DEVICE == "cuda" else -1)

    def run(self, image):
        depth = self.pipe(Image.fromarray(image))["predicted_depth"]
        return torch.nn.functional.interpolate(depth[None, None].float(), size=image.shape[:2], mode="bilinear")[0, 0].cpu().numpy()


class Find(Model):
    """Find by name: find(image, ["a pink cup", "a person"]) → [(name, score, (x1, y1, x2, y2))] highest score first.

    Unlike YOLO with its fixed classes, it finds any name written as text (no training needed).
    """
    name = "google/owlv2-base-patch16-ensemble"

    def load(self):
        from transformers import Owlv2ForObjectDetection, Owlv2Processor
        self.processor = Owlv2Processor.from_pretrained(self.name)
        self.model = Owlv2ForObjectDetection.from_pretrained(self.name).to(DEVICE).eval()

    def run(self, image, names, threshold=0.15):
        height, width = image.shape[:2]
        inputs = self.processor(text=[list(names)], images=Image.fromarray(image), return_tensors="pt").to(DEVICE)
        side = max(height, width)                                      # this model looks at the image padded to a square. The boxes come back at that size too
        found = self.processor.image_processor.post_process_object_detection(self.model(**inputs), threshold=threshold, target_sizes=torch.tensor([[side, side]]))[0]
        rows = []
        for box, score, label in zip(found["boxes"].cpu().numpy(), found["scores"].cpu().numpy(), found["labels"].cpu().numpy()):
            x1, y1, x2, y2 = box
            rows.append((names[int(label)], float(score), (float(np.clip(x1, 0, width)), float(np.clip(y1, 0, height)), float(np.clip(x2, 0, width)), float(np.clip(y2, 0, height)))))
        return sorted(rows, key=lambda row: -row[1])
