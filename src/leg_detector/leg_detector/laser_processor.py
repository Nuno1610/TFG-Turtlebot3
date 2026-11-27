"""Utilities for extracting and clustering points from a LaserScan."""

from dataclasses import dataclass
from math import asin, cos, hypot, sin
from typing import List, Optional

from geometry_msgs.msg import Point


@dataclass
class Sample:
	"""One valid point from a laser scan."""

	index: int
	range: float
	x: float
	y: float
	intensity: float = 0.0

	@staticmethod
	def Extract(index: int, scan) -> Optional["Sample"]:
		"""Create a sample from ``scan`` or return ``None`` for an invalid range."""
		sample_range = scan.ranges[index]
		if not scan.range_min < sample_range < scan.range_max:
			return None

		angle = scan.angle_min + index * scan.angle_increment
		return Sample(
			index=index,
			range=sample_range,
			x=cos(angle) * sample_range,
			y=sin(angle) * sample_range,
		)

	@staticmethod
	def extract(index: int, scan) -> Optional["Sample"]:
		"""Snake-case alias for :meth:`Extract`."""
		return Sample.Extract(index, scan)


class SampleSet:
	"""Samples ordered by scan index, like the C++ ``std::set``."""

	def __init__(self) -> None:
		self._samples: List[Sample] = []

	def __iter__(self):
		return iter(self._samples)

	def __len__(self) -> int:
		return len(self._samples)

	def __getitem__(self, index):
		return self._samples[index]

	def insert(self, sample: Sample) -> None:
		"""Insert a sample while preserving unique, ascending indices."""
		for position, current in enumerate(self._samples):
			if current.index == sample.index:
				return
			if current.index > sample.index:
				self._samples.insert(position, sample)
				return
		self._samples.append(sample)

	def add(self, sample: Sample) -> None:
		self.insert(sample)

	def erase(self, sample_or_index) -> None:
		"""Remove a sample by object or by scan index."""
		sample_index = (
			sample_or_index.index
			if isinstance(sample_or_index, Sample)
			else sample_or_index
		)
		self._samples = [
			sample for sample in self._samples if sample.index != sample_index
		]

	def clear(self) -> None:
		self._samples.clear()

	def getPosition(self) -> Point:
		point = Point()
		if not self._samples:
			return point

		point.x = sum(sample.x for sample in self._samples) / len(self)
		point.y = sum(sample.y for sample in self._samples) / len(self)
		point.z = 0.0
		return point

	def get_position(self) -> Point:
		return self.getPosition()


class ScanProcessor:
	"""Split valid laser samples into spatially connected clusters."""

	def __init__(self, scan) -> None:
		self.scan = scan
		cluster = SampleSet()
		for index in range(len(scan.ranges)):
			sample = Sample.Extract(index, scan)
			if sample is not None:
				cluster.insert(sample)
		self.clusters: List[SampleSet] = [cluster]

	def getClusters(self) -> List[SampleSet]:
		return self.clusters

	def get_clusters(self) -> List[SampleSet]:
		return self.clusters

	def removeLessThan(self, minimum_size: int) -> None:
		self.clusters = [
			cluster for cluster in self.clusters if len(cluster) >= minimum_size
		]

	def remove_less_than(self, minimum_size: int) -> None:
		self.removeLessThan(minimum_size)

	def splitConnected(self, threshold: float) -> None:
		split_clusters: List[SampleSet] = []
		for cluster in self.clusters:
			remaining = list(cluster)
			while remaining:
				first = remaining.pop(0)
				queue = [first]
				connected = SampleSet()
				connected.insert(first)

				queue_position = 0
				while queue_position < len(queue):
					current = queue[queue_position]
					queue_position += 1
					ratio = min(1.0, threshold / current.range)
					expand = int(asin(ratio) / self.scan.angle_increment)
					next_remaining = []
					for candidate in remaining:
						if candidate.index >= current.index + expand:
							next_remaining.append(candidate)
							continue
						if hypot(current.x - candidate.x, current.y - candidate.y) < threshold:
							queue.append(candidate)
							connected.insert(candidate)
						else:
							next_remaining.append(candidate)
					remaining = next_remaining

				split_clusters.append(connected)

		self.clusters = split_clusters

	def split_connected(self, threshold: float) -> None:
		self.splitConnected(threshold)
