"""ROS-independent wrapper around an Ultralytics detection model."""

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Iterable, Sequence


@dataclass(frozen=True)
class Detection2D:
    """One image-space detection, with pixel coordinates in the source image."""

    class_id: int
    class_name: str
    confidence: float
    xmin: float
    ymin: float
    xmax: float
    ymax: float


def _as_list(value: Any) -> list[Any]:
    """Convert torch/NumPy/list values exposed by Ultralytics to a Python list."""
    if hasattr(value, "detach"):
        value = value.detach()
    if hasattr(value, "cpu"):
        value = value.cpu()
    if hasattr(value, "tolist"):
        return value.tolist()
    return list(value)


class YoloDetectorBackend:
    """Load a YOLO model once and run filtered 2D inference.

    ``model`` is injectable so tests do not need Ultralytics or a model file.
    """

    def __init__(
        self,
        model_path: str,
        device: str = "cpu",
        image_size: int = 512,
        confidence_threshold: float = 0.50,
        target_classes: Sequence[str] | None = None,
        *,
        model: Any | None = None,
        model_loader: Callable[[str], Any] | None = None,
    ) -> None:
        self.model_path = str(model_path)
        self.device = str(device or "cpu")
        self.image_size = int(image_size)
        self.confidence_threshold = float(confidence_threshold)
        self.target_classes = {name for name in (target_classes or []) if name}

        if model is None:
            weights = Path(self.model_path)
            if not weights.is_file():
                raise FileNotFoundError(
                    f"YOLO weight file does not exist: {weights.resolve()}"
                )
            if model_loader is None:
                try:
                    from ultralytics import YOLO
                except ImportError as error:
                    raise RuntimeError(
                        "Cannot import ultralytics. Activate the Python environment "
                        "that provides it before starting rgbd_yolo_node."
                    ) from error
                model_loader = YOLO
            model = model_loader(str(weights))

        self.model = model
        names = getattr(self.model, "names", {})
        self.class_names = self._normalise_names(names)

    @staticmethod
    def _normalise_names(names: Any) -> dict[int, str]:
        if isinstance(names, dict):
            return {int(key): str(value) for key, value in names.items()}
        if isinstance(names, Iterable):
            return {index: str(value) for index, value in enumerate(names)}
        raise ValueError("YOLO model does not expose a usable model.names mapping")

    def infer(self, image: Any) -> list[Detection2D]:
        """Run inference and keep only configured classes and confidence values."""
        results = self.model.predict(
            image,
            imgsz=self.image_size,
            conf=self.confidence_threshold,
            device=self.device,
            verbose=False,
        )
        detections: list[Detection2D] = []
        for result in results:
            boxes = getattr(result, "boxes", None)
            if boxes is None:
                continue
            coordinates = _as_list(boxes.xyxy)
            confidences = _as_list(boxes.conf)
            class_ids = _as_list(boxes.cls)
            for xyxy, confidence, class_id in zip(
                coordinates, confidences, class_ids
            ):
                confidence = float(confidence)
                index = int(class_id)
                class_name = self.class_names.get(index, str(index))
                if confidence < self.confidence_threshold:
                    continue
                if self.target_classes and class_name not in self.target_classes:
                    continue
                if len(xyxy) != 4:
                    continue
                detections.append(
                    Detection2D(
                        class_id=index,
                        class_name=class_name,
                        confidence=confidence,
                        xmin=float(xyxy[0]),
                        ymin=float(xyxy[1]),
                        xmax=float(xyxy[2]),
                        ymax=float(xyxy[3]),
                    )
                )
        return detections
