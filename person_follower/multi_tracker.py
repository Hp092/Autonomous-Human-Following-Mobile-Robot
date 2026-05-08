# multi_tracker.py
# Custom multi-person tracker using Kalman filter + IoU matching + Hungarian algorithm
# Uses filterpy (MIT) and scipy (BSD) - no GPL dependencies

import numpy as np
from filterpy.kalman import KalmanFilter
from scipy.optimize import linear_sum_assignment


def iou(box_a, box_b):
    """Compute IoU between two boxes [x1, y1, x2, y2]."""
    xi1 = max(box_a[0], box_b[0])
    yi1 = max(box_a[1], box_b[1])
    xi2 = min(box_a[2], box_b[2])
    yi2 = min(box_a[3], box_b[3])

    inter = max(0, xi2 - xi1) * max(0, yi2 - yi1)
    if inter == 0:
        return 0.0

    area_a = (box_a[2] - box_a[0]) * (box_a[3] - box_a[1])
    area_b = (box_b[2] - box_b[0]) * (box_b[3] - box_b[1])
    return inter / (area_a + area_b - inter)


class KalmanBoxTracker:
    """
    Tracks a single bounding box using a Kalman filter.
    State: [x1, y1, x2, y2, vx1, vy1, vx2, vy2]
    """
    _id_counter = 0

    def __init__(self, box):
        self.kf = KalmanFilter(dim_x=8, dim_z=4)

        # State transition — constant velocity model
        self.kf.F = np.eye(8)
        for i in range(4):
            self.kf.F[i, i + 4] = 1.0

        # Measurement function — observe position only
        self.kf.H = np.zeros((4, 8))
        for i in range(4):
            self.kf.H[i, i] = 1.0

        self.kf.R *= 1.0    # measurement noise (trust YOLO detections at face value)
        self.kf.P *= 10.0   # initial uncertainty
        self.kf.Q *= 1.0    # process noise (let the filter respond to real motion)

        self.kf.x[:4] = np.array(box).reshape(4, 1)

        KalmanBoxTracker._id_counter += 1
        self.id = KalmanBoxTracker._id_counter
        self.hits = 1
        self.misses = 0

    def predict(self):
        self.kf.predict()
        return self.kf.x[:4].flatten()

    def update(self, box):
        self.kf.update(np.array(box).reshape(4, 1))
        self.hits += 1
        self.misses = 0

    def get_box(self):
        return self.kf.x[:4].flatten()


class MultiPersonTracker:
    """
    Manages multiple KalmanBoxTrackers.
    Matches detections to tracks using IoU + Hungarian algorithm.
    """
    def __init__(self, max_age=5, min_hits=2, iou_threshold=0.3):
        self.max_age = max_age
        self.min_hits = min_hits
        self.iou_threshold = iou_threshold
        self.tracks = []

    def update(self, detections):
        """
        detections: list of [x1, y1, x2, y2] boxes
        returns: list of (x1, y1, x2, y2, track_id) for confirmed tracks
        """
        # Predict all existing tracks forward one frame
        predicted = [t.predict() for t in self.tracks]

        # Match detections to existing tracks
        matched, unmatched_dets, unmatched_tracks = self._match(
            detections, predicted)

        # Update matched tracks with new detection
        for det_idx, trk_idx in matched:
            self.tracks[trk_idx].update(detections[det_idx])

        # Create new tracks for unmatched detections
        for det_idx in unmatched_dets:
            self.tracks.append(KalmanBoxTracker(detections[det_idx]))

        # Increment miss count for unmatched tracks
        for trk_idx in unmatched_tracks:
            self.tracks[trk_idx].misses += 1

        # Remove dead tracks that have been missing too long
        self.tracks = [t for t in self.tracks if t.misses <= self.max_age]

        # Return only confirmed tracks
        result = []
        for t in self.tracks:
            if t.hits >= self.min_hits:
                x1, y1, x2, y2 = t.get_box()
                result.append((x1, y1, x2, y2, t.id))

        return result

    def _match(self, detections, predicted):
        if len(predicted) == 0:
            return [], list(range(len(detections))), []
        if len(detections) == 0:
            return [], [], list(range(len(predicted)))

        # Build IoU matrix between all detections and all predictions
        iou_matrix = np.zeros((len(detections), len(predicted)))
        for d, det in enumerate(detections):
            for t, pred in enumerate(predicted):
                iou_matrix[d, t] = iou(det, pred)

        # Hungarian algorithm finds optimal assignment
        row_ind, col_ind = linear_sum_assignment(-iou_matrix)

        matched = []
        unmatched_dets = list(range(len(detections)))
        unmatched_tracks = list(range(len(predicted)))

        for r, c in zip(row_ind, col_ind):
            if iou_matrix[r, c] >= self.iou_threshold:
                matched.append((r, c))
                unmatched_dets.remove(r)
                unmatched_tracks.remove(c)

        return matched, unmatched_dets, unmatched_tracks