from blueberry_follower.detector import select_target


def test_select_target_filters_class_and_confidence_then_chooses_largest_area():
    target = select_target(
        boxes_xyxy=[
            [10.0, 10.0, 30.0, 30.0],
            [30.0, 20.0, 90.0, 80.0],
            [0.0, 0.0, 120.0, 120.0],
        ],
        confidences=[0.9, 0.8, 0.99],
        class_ids=[1, 1, 0],
        class_names={0: "blueberry_green", 1: "blueberry_ripe"},
        target_class_name="blueberry_ripe",
        confidence_threshold=0.45,
        image_width=100,
    )

    assert target is not None
    assert target.confidence == 0.8
    assert target.area == 3600.0
    assert target.center_error == 0.2


def test_select_target_returns_none_when_only_low_confidence_target_exists():
    target = select_target(
        boxes_xyxy=[[10.0, 10.0, 30.0, 30.0]],
        confidences=[0.2],
        class_ids=[1],
        class_names={1: "blueberry_ripe"},
        target_class_name="blueberry_ripe",
        confidence_threshold=0.45,
        image_width=100,
    )

    assert target is None


def test_select_target_returns_none_when_target_class_is_absent():
    target = select_target(
        boxes_xyxy=[[10.0, 10.0, 30.0, 30.0]],
        confidences=[0.9],
        class_ids=[0],
        class_names={0: "blueberry_green", 1: "blueberry_ripe"},
        target_class_name="blueberry_ripe",
        confidence_threshold=0.45,
        image_width=100,
    )

    assert target is None
