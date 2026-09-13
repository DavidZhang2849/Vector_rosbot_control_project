"""Pure helpers for offline Gazebo-vs-perception accuracy evaluation."""

from dataclasses import dataclass, field
import math
from typing import Iterable, Sequence

import numpy as np


@dataclass(frozen=True)
class TruthPose:
    name: str
    class_name: str
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    local_surface_offset: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class DetectionSample:
    frame_index: int
    class_name: str
    confidence: float
    position: tuple[float, float, float]


@dataclass
class DetectionCluster:
    class_name: str
    samples: list[DetectionSample] = field(default_factory=list)

    @property
    def position(self) -> tuple[float, float, float]:
        values = np.asarray([sample.position for sample in self.samples], dtype=float)
        return tuple(float(value) for value in np.median(values, axis=0))

    @property
    def confidence(self) -> float:
        return float(np.median([sample.confidence for sample in self.samples]))

    @property
    def hits(self) -> int:
        return len({sample.frame_index for sample in self.samples})


def quaternion_rotation_matrix(
    quaternion: Sequence[float],
) -> np.ndarray:
    """Return a 3x3 rotation matrix for an xyzw quaternion."""
    if len(quaternion) != 4:
        raise ValueError("quaternion must contain x, y, z, w")
    x, y, z, w = (float(value) for value in quaternion)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 0.0 or not math.isfinite(norm):
        raise ValueError("quaternion must have a finite non-zero norm")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.asarray(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


def truth_point_in_base(
    truth: TruthPose,
    robot_position: Sequence[float],
    robot_orientation: Sequence[float],
) -> tuple[float, float, float]:
    """Transform a model-local evaluation point from Gazebo world to base."""
    model_rotation = quaternion_rotation_matrix(truth.orientation)
    robot_rotation = quaternion_rotation_matrix(robot_orientation)
    world_point = np.asarray(truth.position, dtype=float) + model_rotation @ np.asarray(
        truth.local_surface_offset, dtype=float
    )
    base_point = robot_rotation.T @ (world_point - np.asarray(robot_position, dtype=float))
    return tuple(float(value) for value in base_point)


def cluster_detection_samples(
    samples: Iterable[DetectionSample], maximum_distance: float
) -> list[DetectionCluster]:
    """Group repeated same-class observations by nearest 3D median position."""
    if maximum_distance <= 0.0:
        raise ValueError("maximum_distance must be positive")
    clusters: list[DetectionCluster] = []
    for sample in samples:
        candidates = [cluster for cluster in clusters if cluster.class_name == sample.class_name]
        best = None
        best_distance = maximum_distance
        for cluster in candidates:
            distance = math.dist(cluster.position, sample.position)
            if distance <= best_distance:
                best = cluster
                best_distance = distance
        if best is None:
            clusters.append(DetectionCluster(sample.class_name, [sample]))
        else:
            best.samples.append(sample)
    return clusters


def match_clusters_to_truth(
    clusters: Sequence[DetectionCluster],
    truth_points: Sequence[tuple[str, str, tuple[float, float, float]]],
    maximum_planar_error: float,
) -> tuple[list[dict], list[DetectionCluster], list[tuple[str, str, tuple[float, float, float]]]]:
    """Greedily match same-class clusters and truth points by planar distance."""
    if maximum_planar_error <= 0.0:
        raise ValueError("maximum_planar_error must be positive")
    candidate_pairs = []
    for cluster_index, cluster in enumerate(clusters):
        for truth_index, truth in enumerate(truth_points):
            _, class_name, position = truth
            if cluster.class_name != class_name:
                continue
            planar_error = math.dist(cluster.position[:2], position[:2])
            candidate_pairs.append((planar_error, cluster_index, truth_index))

    used_clusters = set()
    used_truth = set()
    matches = []
    for planar_error, cluster_index, truth_index in sorted(candidate_pairs):
        if planar_error > maximum_planar_error:
            continue
        if cluster_index in used_clusters or truth_index in used_truth:
            continue
        cluster = clusters[cluster_index]
        truth_name, class_name, truth_position = truth_points[truth_index]
        matches.append(
            {
                "class_name": class_name,
                "truth_model": truth_name,
                "detected_position": list(cluster.position),
                "truth_position": list(truth_position),
                "planar_error": planar_error,
                "error_3d": math.dist(cluster.position, truth_position),
                "confidence": cluster.confidence,
                "hits": cluster.hits,
            }
        )
        used_clusters.add(cluster_index)
        used_truth.add(truth_index)

    false_positives = [
        cluster for index, cluster in enumerate(clusters) if index not in used_clusters
    ]
    false_negatives = [
        truth for index, truth in enumerate(truth_points) if index not in used_truth
    ]
    return matches, false_positives, false_negatives
