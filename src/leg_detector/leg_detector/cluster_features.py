"""Geometric features used by the leg detector classifier."""

from math import atan2, hypot, pi, sqrt
from typing import List

import numpy as np

try:
    from .laser_processor import Sample, SampleSet
except ImportError:
    from laser_processor import Sample, SampleSet


class ClusterFeatures:
    """Calculate the feature vector expected by the trained classifier."""

    def calcClusterFeatures(self, cluster: SampleSet, scan) -> List[float]:
        samples = list(cluster)
        num_points = len(samples)
        if num_points == 0:
            return [0.0] * 18

        points = np.array([(sample.x, sample.y) for sample in samples], dtype=float)
        x_values = points[:, 0]
        y_values = points[:, 1]
        x_mean = float(np.mean(x_values))
        y_mean = float(np.mean(y_values))
        x_median = float(np.median(x_values))
        y_median = float(np.median(y_values))

        distance = hypot(x_median, y_median)
        if num_points > 1:
            std = sqrt(float(np.sum((points - [x_mean, y_mean]) ** 2)) / (num_points - 1))
        else:
            std = 0.0
        avg_median_dev = float(
            np.mean(np.hypot(x_values - x_median, y_values - y_median))
        )
        width = hypot(*(points[0] - points[-1]))

        centered = points - [x_mean, y_mean]
        _, singular_values, right_vectors = np.linalg.svd(centered, full_matrices=False)
        rotated = centered @ right_vectors.T
        linearity = float(np.sum(rotated[:, 1] ** 2)) if rotated.shape[1] > 1 else 0.0

        design = np.column_stack((-2.0 * x_values, -2.0 * y_values, np.ones(num_points)))
        values = -(x_values**2 + y_values**2)
        solution, _, _, _ = np.linalg.lstsq(design, values, rcond=None)
        xc, yc, circle_constant = solution
        radius_squared = max(0.0, xc * xc + yc * yc - circle_constant)
        radius = sqrt(radius_squared)
        circularity = float(
            np.sum(
                (
                    radius
                    - np.hypot(xc - x_values, yc - y_values)
                )
                ** 2
            )
        )

        boundary_segments = np.hypot(
            np.diff(x_values), np.diff(y_values)
        )
        if num_points > 1:
            boundary_length = float(np.sum(boundary_segments))
            boundary_regularity = self._sample_std(boundary_segments)
        else:
            boundary_length = 0.0
            boundary_regularity = 0.0

        mean_curvature = 0.0
        angle_difference = 0.0
        if num_points >= 3:
            for left, middle, right in zip(samples[2:], samples[1:-1], samples[:-2]):
                left_middle = np.array([left.x - middle.x, left.y - middle.y])
                right_middle = np.array([right.x - middle.x, right.y - middle.y])
                l_ml = np.linalg.norm(left_middle)
                l_mr = np.linalg.norm(right_middle)
                l_lr = hypot(left.x - right.x, left.y - right.y)
                if min(l_ml, l_mr, l_lr) == 0.0:
                    continue
                denominator = l_mr * l_mr
                a_value = float(np.dot(left_middle, right_middle) / denominator)
                b_value = float(
                    (left_middle[0] * right_middle[1] - left_middle[1] * right_middle[0])
                    / denominator
                )
                theta = atan2(b_value, a_value)
                if theta < 0.0:
                    theta += 2.0 * pi
                angle_difference += theta / num_points
                semiperimeter = 0.5 * (l_ml + l_mr + l_lr)
                area_squared = max(
                    0.0,
                    semiperimeter
                    * (semiperimeter - l_ml)
                    * (semiperimeter - l_mr)
                    * (semiperimeter - l_lr),
                )
                mean_curvature += (
                    4.0 * sqrt(area_squared)
                    / (l_ml * l_mr * l_lr * num_points)
                )

        iav = 0.0
        std_iav = 0.0
        if num_points > 2:
            angles = []
            first = samples[0]
            last = samples[-1]
            for middle in samples[1:-1]:
                first_middle = np.array([first.x - middle.x, first.y - middle.y])
                last_middle = np.array([last.x - middle.x, last.y - middle.y])
                denominator = float(np.dot(last_middle, last_middle))
                if denominator == 0.0:
                    continue
                a_value = float(np.dot(first_middle, last_middle) / denominator)
                b_value = float(
                    (first_middle[0] * last_middle[1] - first_middle[1] * last_middle[0])
                    / denominator
                )
                theta = atan2(b_value, a_value)
                angles.append(theta if theta >= 0.0 else theta + 2.0 * pi)
            if angles:
                iav = float(np.sum(angles) / num_points)
                if len(angles) > 1:
                    std_iav = self._sample_std(np.array(angles))

        occluded_left = self._occlusion(samples[0], samples[0].index - 1, scan)
        occluded_right = self._occlusion(samples[-1], samples[-1].index + 1, scan)

        return [
            float(num_points),
            std,
            avg_median_dev,
            width,
            linearity,
            circularity,
            radius,
            boundary_length,
            boundary_regularity,
            mean_curvature,
            angle_difference,
            iav,
            std_iav,
            distance,
            distance / num_points,
            occluded_right,
            occluded_left,
        ]

    def calc_cluster_features(self, cluster: SampleSet, scan) -> List[float]:
        return self.calcClusterFeatures(cluster, scan)

    @staticmethod
    def _sample_std(values: np.ndarray) -> float:
        if len(values) < 2:
            return 0.0
        return float(np.std(values, ddof=1))

    @staticmethod
    def _occlusion(sample: Sample, neighbor_index: int, scan) -> float:
        if neighbor_index < 0 or neighbor_index >= len(scan.ranges):
            return 1.0
        neighbor = Sample.Extract(neighbor_index, scan)
        if neighbor is None:
            return 1.0
        return 0.0 if sample.range < neighbor.range or neighbor.range < 0.01 else 1.0
