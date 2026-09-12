import math

import pytest

from vector_rosbot_perception.evaluation import (
    DetectionSample,
    TruthPose,
    cluster_detection_samples,
    match_clusters_to_truth,
    truth_point_in_base,
)


def test_truth_point_is_transformed_from_world_to_rotated_base():
    half_sqrt_two = math.sqrt(0.5)
    truth = TruthPose(
        "apple_clone_0",
        "apple",
        (1.0, 2.0, 0.8),
        (0.0, 0.0, 0.0, 1.0),
        (0.0, 0.0, 0.1),
    )
    result = truth_point_in_base(
        truth,
        (1.0, 1.0, 0.0),
        (0.0, 0.0, half_sqrt_two, half_sqrt_two),
    )
    assert result == pytest.approx((1.0, 0.0, 0.9), abs=1e-8)


def test_detection_samples_cluster_by_class_and_position():
    samples = [
        DetectionSample(0, "apple", 0.9, (1.00, 0.00, 0.8)),
        DetectionSample(1, "apple", 0.8, (1.02, 0.00, 0.8)),
        DetectionSample(0, "bowl", 0.7, (1.01, 0.00, 0.8)),
    ]
    clusters = cluster_detection_samples(samples, 0.05)
    assert len(clusters) == 2
    apple = next(cluster for cluster in clusters if cluster.class_name == "apple")
    assert apple.hits == 2
    assert apple.position == pytest.approx((1.01, 0.0, 0.8))


def test_matching_reports_wrong_class_as_fp_and_expected_class_as_fn():
    clusters = cluster_detection_samples(
        [DetectionSample(0, "pudding_box", 0.8, (1.0, 0.0, 0.8))], 0.1
    )
    truth = [("coke_can", "coke_can", (1.0, 0.0, 0.8))]
    matches, false_positives, false_negatives = match_clusters_to_truth(
        clusters, truth, 0.15
    )
    assert matches == []
    assert len(false_positives) == 1
    assert false_negatives == truth


def test_matching_computes_planar_and_3d_error():
    clusters = cluster_detection_samples(
        [DetectionSample(0, "apple", 0.95, (1.03, 0.04, 0.88))], 0.1
    )
    truth = [("apple_clone_0", "apple", (1.0, 0.0, 0.80))]
    matches, false_positives, false_negatives = match_clusters_to_truth(
        clusters, truth, 0.15
    )
    assert matches[0]["planar_error"] == pytest.approx(0.05)
    assert matches[0]["error_3d"] == pytest.approx(math.sqrt(0.05**2 + 0.08**2))
    assert false_positives == []
    assert false_negatives == []
