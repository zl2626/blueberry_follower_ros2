from __future__ import annotations

from collections.abc import Mapping, Sequence

from .control import TargetObservation


def select_target(
    boxes_xyxy: Sequence[Sequence[float]],
    confidences: Sequence[float],
    class_ids: Sequence[int],
    class_names: Mapping[int, str],
    target_class_name: str,
    confidence_threshold: float,
    image_width: int,
) -> TargetObservation | None:
    best_target: TargetObservation | None = None

    if image_width <= 0:
        return None

    half_width = image_width / 2.0

    for box, confidence, class_id in zip(boxes_xyxy, confidences, class_ids):
        if class_names.get(int(class_id)) != target_class_name:
            continue
        if float(confidence) < confidence_threshold:
            continue

        x1, y1, x2, y2 = [float(value) for value in box]
        width = max(0.0, x2 - x1)
        height = max(0.0, y2 - y1)
        area = width * height
        if area <= 0.0:
            continue

        center_x = (x1 + x2) / 2.0
        center_error = (center_x - half_width) / half_width
        target = TargetObservation(center_error=center_error, confidence=float(confidence), area=area)

        if best_target is None or target.area > best_target.area:
            best_target = target

    return best_target
