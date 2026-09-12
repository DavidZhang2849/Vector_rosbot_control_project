from types import SimpleNamespace

from vector_rosbot_perception.detector_backend import YoloDetectorBackend


class FakeModel:
    names = {0: "apple", 1: "bowl", 2: "car"}

    def predict(self, image, **kwargs):
        del image, kwargs
        return [
            SimpleNamespace(
                boxes=SimpleNamespace(
                    xyxy=[[1, 2, 30, 40], [2, 3, 10, 12], [0, 0, 5, 5]],
                    conf=[0.9, 0.49, 0.95],
                    cls=[0, 1, 2],
                )
            )
        ]


def test_filters_model_names_and_confidence_without_real_weights():
    backend = YoloDetectorBackend(
        "not-used-by-mock.pt", confidence_threshold=0.5, target_classes=["apple"], model=FakeModel()
    )
    detections = backend.infer(object())
    assert len(detections) == 1
    detection = detections[0]
    assert (detection.class_name, detection.confidence, detection.xmax) == ("apple", 0.9, 30.0)
