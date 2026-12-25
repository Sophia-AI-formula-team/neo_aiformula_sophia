"""Offline exercises for the OA replacement in the Concept decision loop."""
from dataclasses import replace

import cv2
import numpy as np
import pytest

from concept_candidates.rear_reference617 import RecoveryReference
from concept_drive.oa_adapter import ConceptOa, REFERENCE_CAMERA, band_observation, detection_layers
from concept_feasibility.response61515 import motor_profile
from concept_yolop.geometry import CX, CY, FX, FY, HEIGHT
from optimization_oa.geometry import GroundCamera


def no_detections():
    return dict(boxes=np.empty((0, 4)), labels=np.empty(0, int), scores=np.empty(0))


def supported_road():
    forward = np.linspace(-1.5, 9., 106)
    limit = np.full_like(forward, 3.)
    zero = np.zeros_like(forward)
    road = np.column_stack((forward, -limit, limit, zero, zero))
    return RecoveryReference(road, np.empty((0, 77)), 0., 0., .2, zero, None, None)


def straight_view():
    camera = GroundCamera(**REFERENCE_CAMERA)
    boundary = np.array([[.8, -2.], [.8, 2.], [9.5, 2.], [9.5, -2.]])
    uv, _ = camera.ground_to_image(boundary)
    road = np.zeros((360, 640), np.uint8)
    cv2.fillPoly(road, [np.rint(uv).astype(np.int32)], 1)
    image = np.full((360, 640, 3), (28, 64, 28), dtype=np.uint8)
    image[road != 0] = (82, 82, 82)
    return image, road != 0


def test_reference_image_matches_concept_metric_ground():
    camera = GroundCamera(**REFERENCE_CAMERA)
    forward, right = 3.5, .7
    uv, _ = camera.ground_to_image([[forward, -right]])
    np.testing.assert_allclose(uv[0], [CX + FX*right/forward, CY + FY*HEIGHT/forward])
    np.testing.assert_allclose(camera.image_to_ground(uv), [[forward, -right]])


def test_detectors_keep_traffic_light_out_of_obstacle_layer():
    detections = dict(boxes=np.array([[10, 190, 20, 215], [30, 190, 40, 215],
                                     [50, 190, 60, 215], [70, 190, 80, 215]]),
                      labels=np.array([91, 3, 1, 10]), scores=np.full(4, .9))
    mask, boxes = detection_layers(detections, (360, 640))
    assert [box['label'] for box in boxes] == ['orange_cone_candidate', 'vehicle', 'human']
    assert mask[200, [15, 35, 55]].all()
    assert not mask[200, 75]


def test_concept_command_envelope_uses_right_positive_coordinates():
    obs = supported_road()
    path = np.array([[1., .4, 0.], [3., .4, 0.]])
    clipped = band_observation(obs, path)
    assert clipped.road[-1, 0] == pytest.approx(3.)
    assert clipped.road[-1, 1] < -.4 < clipped.road[-1, 2] < .1
    np.testing.assert_array_equal(obs.road[0], clipped.road[0])
    assert len(clipped.road) == len(clipped.heading)


@pytest.mark.parametrize('controller', ['pure_pursuit', 'lya'])
@pytest.mark.parametrize('physical', [False, True])
def test_checked_band_drives_original_controller_and_camera_view(controller, physical):
    adapter = ConceptOa(controller, .5, 2.)
    image, road = straight_view()
    lane = np.zeros_like(road)
    obs = supported_road()
    with motor_profile(physical):
        result = adapter.step(image, road, lane, no_detections(), obs, (0., 0., 0.), 100_000_000, 2., 0.)
    assert result['oa_band_checked'], result['reason']
    assert len(result['selected_path']) > 1
    assert result['command_native'][0] > 0., result['reason']
    if physical:
        assert result['command_native'][0] == pytest.approx(.5)
    assert result['tracking_controller']['mode'] == controller
    assert result['tracking_controller']['active']
    annotated = adapter.render(image)
    assert annotated.shape == image.shape
    assert np.any(annotated != image)
    assert np.array_equal(image, straight_view()[0])

    no_support = replace(obs, road=obs.road[:0], heading=obs.heading[:0])
    result = adapter.step(image, road, lane, no_detections(), no_support, (0., 0., 0.), 200_000_000, 2., 0.)
    assert result['oa_band_checked']
    assert result['reason'] == 'oa_no_concept_road_support'
    assert result['command_native'] == [0., 0.]


def test_green_start_never_feeds_an_unchecked_path_to_the_gate():
    adapter = ConceptOa('pure_pursuit', .5, 2.)
    image, road = straight_view()
    image[road] = (25, 118, 32)
    result = adapter.step(image, road, np.zeros_like(road), no_detections(), supported_road(),
                          (0., 0., 0.), 100_000_000, 2., 0.)
    assert not result['oa_band_checked']
    assert not result['selected_path']
    assert result['command_native'] == [0., 0.]
