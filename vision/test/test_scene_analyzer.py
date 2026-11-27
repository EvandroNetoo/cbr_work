import math
from pathlib import Path
import sys
import threading
import time
from types import ModuleType, SimpleNamespace

import cv2
from geometry_msgs.msg import Pose, TransformStamped
from interfaces.action import AnalyzeScene
from interfaces.msg import (
    AprilTagStampedDetection, ContainerStampedDetection, TableSurfaceGrid,
)
import numpy as np
import pytest
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool
from tf2_ros import TransformException

try:
    import pupil_apriltags  # noqa: F401
except ModuleNotFoundError:
    pupil_apriltags = ModuleType('pupil_apriltags')
    pupil_apriltags.Detector = object
    sys.modules['pupil_apriltags'] = pupil_apriltags

from vision.constants import BLUE, RED
from vision.scene_analyzer import (  # noqa: E402
    _apriltag_minimum_y,
    _capture_request_succeeded,
    ContainerDebugFrame,
    SceneAnalyzer,
    Session,
)
import yaml


PACKAGE = Path(__file__).parents[1]


class _Logger:
    def info(self, *_args, **_kwargs):
        pass

    def warning(self, *_args, **_kwargs):
        pass

    def error(self, *_args, **_kwargs):
        pass


class _CompletedFuture:
    def __init__(self, response):
        self._response = response

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self._response


class _VisionLedClient:
    def __init__(self):
        self.requests = []

    def wait_for_service(self, timeout_sec):
        return True

    def call_async(self, request):
        self.requests.append(request.data)
        return _CompletedFuture(SetBool.Response(success=True, message='ok'))


def _analyzer_for_container() -> SceneAnalyzer:
    analyzer = object.__new__(SceneAnalyzer)
    analyzer.min_saturation = 80
    analyzer.min_value = 45
    analyzer.red_ranges = ((0, 12), (168, 179))
    analyzer.blue_range = (92, 138)
    analyzer.morphology_kernel = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (3, 3))
    analyzer.container_border_margin_px = 6
    analyzer.max_contour_fraction = 0.85
    analyzer.external_height = 0.073
    return analyzer


def _tag_item(tag_id, error, margin, hamming=0, stamp=0):
    item = AprilTagStampedDetection()
    item.id = tag_id
    item.pose_error = error
    item.decision_margin = margin
    item.hamming = hamming
    item.header.stamp.nanosec = stamp
    return item


def _container_item(color, x, y=0.0, z=0.40, yaw=0.0, frame='camera'):
    item = ContainerStampedDetection()
    item.header.frame_id = frame
    item.color = color
    item.pose.position.x = x
    item.pose.position.y = y
    item.pose.position.z = z
    item.pose.orientation.z = np.sin(yaw / 2.0)
    item.pose.orientation.w = np.cos(yaw / 2.0)
    item.mask_area_px = 7000.0
    return item














def test_one_public_action_owns_one_camera_session():
    source = (PACKAGE / 'vision' / 'scene_analyzer.py').read_text()
    assert "'vision/analyze_scene'" in source
    assert 'AnalyzeScene' in source
    assert 'AnalyzeAprilTags' not in source
    assert 'AnalyzeContainers' not in source
    assert 'self._create_inputs_locked()' in source
    assert 'self._destroy_inputs_locked()' in source
    assert 'self._set_vision_led(True)' in source
    assert 'self._wait_for_camera_capture(True)' in source
    assert source.count('self.apriltag_detector.detect(') == 1
    assert 'container_color_masks(bgr)' in source


def test_scene_is_closed_before_vision_led_is_turned_off():
    source = (PACKAGE / 'vision' / 'scene_analyzer.py').read_text()
    teardown = source.split('        finally:', 1)[1].split(
        '    def _feedback', 1)[0]

    assert teardown.index('self.session = None') < teardown.index(
        'self._set_vision_led(False)')


def test_goal_requires_a_known_nonempty_detector_mask():
    analyzer = object.__new__(SceneAnalyzer)
    analyzer.sessions_lock = threading.RLock()
    analyzer.state = 'idle'
    analyzer.get_logger = lambda: _Logger()
    analyzer._create_inputs_locked = lambda: None

    def request(mask):
        return SimpleNamespace(
            requested_detectors=mask,
            duration=SimpleNamespace(sec=1, nanosec=0),
            work_surface_height_m=0.125,
            table_search_x_min_m=-0.1,
            table_search_x_max_m=0.1,
            table_search_y_min_m=-0.3,
            table_search_y_max_m=-0.1,
            table_grid_resolution_m=0.01,
        )

    assert analyzer.goal_callback(request(0)).name == 'REJECT'
    assert analyzer.goal_callback(request(16)).name == 'REJECT'
    assert analyzer.goal_callback(request(AnalyzeScene.Goal.APRILTAGS)).name == 'ACCEPT'
    assert analyzer.state == 'activating'
    assert analyzer.goal_callback(request(AnalyzeScene.Goal.CONTAINERS_HSV)).name == 'REJECT'
    analyzer.state = 'idle'
    assert analyzer.goal_callback(request(8)).name == 'ACCEPT'


def test_goal_accepts_geometry_independent_white_table_grid():
    analyzer = object.__new__(SceneAnalyzer)
    analyzer.sessions_lock = threading.RLock()
    analyzer.state = 'idle'
    analyzer.get_logger = lambda: _Logger()
    analyzer._create_inputs_locked = lambda: None
    request = SimpleNamespace(
        requested_detectors=AnalyzeScene.Goal.TABLE_SURFACE,
        duration=SimpleNamespace(sec=1, nanosec=0),
        work_surface_height_m=0.125,
        table_search_x_min_m=-0.27,
        table_search_x_max_m=0.27,
        table_search_y_min_m=-0.35,
        table_search_y_max_m=-0.03,
        table_grid_resolution_m=0.01,
    )

    assert analyzer.goal_callback(request).name == 'ACCEPT'


def test_profile_combines_apriltag_and_measured_bin3_parameters():
    parameters = yaml.safe_load(
        (PACKAGE / 'config' / 'vision.yaml').read_text()
    )['scene_analyzer']['ros__parameters']
    assert parameters['tag_size_m'] == 0.032
    from vision.cube_color import CubeColorCriteria
    criteria = CubeColorCriteria(**{
        field: parameters[f'cube_color_{field}']
        for field in CubeColorCriteria.__dataclass_fields__
    })
    assert criteria.min_band_pixels > 0
    assert criteria.min_confirmed_frames > 0
    assert parameters['external_height_m'] == 0.073
    assert parameters['manage_camera_capture'] is True
    assert parameters['manage_vision_led'] is True
    assert parameters['container_border_margin_px'] == 6
    assert parameters['camera_stabilization_sec'] == 0.5
    assert 'container_warmup_sec' not in parameters
    assert parameters['nthreads'] == 3
    assert parameters['opencv_threads'] == 2
    assert parameters['apriltag_detection_rate_hz'] == 15.0
    assert parameters['apriltag_min_y_m'] == pytest.approx(-0.45)
    assert parameters['hsv_container_detection_rate_hz'] == 12.0
    assert parameters['table_surface_detection_rate_hz'] == 8.0
    for color in ('white', 'black'):
        for channel in ('value', 'saturation'):
            minimum = parameters[f'table_surface_{color}_min_{channel}']
            maximum = parameters[f'table_surface_{color}_max_{channel}']
            assert 0 <= minimum <= maximum <= 255
    assert not any(name.startswith('white_surface_') for name in parameters)


@pytest.mark.parametrize('max_depth_m,expected_min_y_m', [
    (0.24, -0.24),
    (0.40, -0.40),
    (0.0, -0.45),
])
def test_apriltag_goal_depth_resolves_to_inclusive_y_limit(
        max_depth_m, expected_min_y_m):
    assert _apriltag_minimum_y(max_depth_m, -0.45) == pytest.approx(
        expected_min_y_m)


def test_detector_rates_are_independent_and_all_wait_for_stabilization():
    analyzer = object.__new__(SceneAnalyzer)
    analyzer.detector_periods = {
        AnalyzeScene.Goal.APRILTAGS: 0.05,
        AnalyzeScene.Goal.CONTAINERS_HSV: 0.10,
        AnalyzeScene.Goal.TABLE_SURFACE: 0.20,
    }
    session = Session(
        goal_handle=SimpleNamespace(is_cancel_requested=False),
        duration=1.0,
        requested_detectors=(
            AnalyzeScene.Goal.APRILTAGS
            | AnalyzeScene.Goal.CONTAINERS_HSV
            | AnalyzeScene.Goal.TABLE_SURFACE),
    )
    session.started = 10.0

    assert analyzer._due_detectors(session, 9.0) == 0

    session.last_detector_times[AnalyzeScene.Goal.APRILTAGS] = 9.98
    due = analyzer._due_detectors(session, 10.0)
    assert not due & AnalyzeScene.Goal.APRILTAGS
    assert due & AnalyzeScene.Goal.CONTAINERS_HSV
    assert due & AnalyzeScene.Goal.TABLE_SURFACE


def test_apriltag_worker_does_not_wait_for_slow_container_worker():
    analyzer = object.__new__(SceneAnalyzer)
    analyzer.image_condition = threading.Condition()
    analyzer.pending_images = {
        AnalyzeScene.Goal.APRILTAGS: None,
        AnalyzeScene.Goal.CONTAINERS_HSV: None,
    }
    analyzer.image_worker_stopping = False
    container_started = threading.Event()
    release_container = threading.Event()
    apriltag_finished = threading.Event()

    def process(_message, detector):
        if detector == AnalyzeScene.Goal.CONTAINERS_HSV:
            container_started.set()
            release_container.wait(timeout=1.0)
        else:
            apriltag_finished.set()

    analyzer._process_image = process
    workers = [
        threading.Thread(target=analyzer._image_worker_loop, args=(detector,))
        for detector in analyzer.pending_images
    ]
    for worker in workers:
        worker.start()
    try:
        with analyzer.image_condition:
            for detector in analyzer.pending_images:
                analyzer.pending_images[detector] = Image()
            analyzer.image_condition.notify_all()

        assert container_started.wait(timeout=0.5)
        assert apriltag_finished.wait(timeout=0.5)
        assert not release_container.is_set()
    finally:
        release_container.set()
        with analyzer.image_condition:
            analyzer.image_worker_stopping = True
            analyzer.image_condition.notify_all()
        for worker in workers:
            worker.join(timeout=1.0)


def test_color_masks_separate_red_and_blue_regions():
    analyzer = _analyzer_for_container()
    image = np.zeros((100, 200, 3), dtype=np.uint8)
    cv2.rectangle(image, (10, 20), (80, 80), (0, 0, 255), -1)
    cv2.rectangle(image, (120, 20), (190, 80), (255, 0, 0), -1)

    masks = analyzer.container_color_masks(image)

    assert masks[RED][50, 40] == 255
    assert masks[RED][50, 150] == 0
    assert masks[BLUE][50, 150] == 255
    assert masks[BLUE][50, 40] == 0


















def test_container_debug_overlay_marks_only_cleaned_mask_pixels():
    from vision.debug_images import overlay_container_masks

    image = np.full((80, 80, 3), 30, dtype=np.uint8)
    blue_mask = np.zeros((80, 80), dtype=np.uint8)
    blue_mask[25:55, 25:55] = 255
    result = overlay_container_masks(image, {BLUE: blue_mask})

    assert np.array_equal(result[10, 10], image[10, 10])
    assert result[40, 40, 0] > image[40, 40, 0]
    assert np.array_equal(result[25, 40], (255, 255, 255))
    assert np.array_equal(image[40, 40], (30, 30, 30))


def test_debug_images_are_algorithm_specific():
    source = (PACKAGE / 'vision' / 'scene_analyzer.py').read_text()
    assert "'apriltags/debug_image'" in source
    assert "'containers/debug_image'" in source
    assert 'publish_final_debug_images' in source
    assert 'TRANSIENT_LOCAL' in source


def test_observation_fps_uses_recent_completed_frames():
    session = Session(
        goal_handle=SimpleNamespace(), duration=2.0,
        requested_detectors=AnalyzeScene.Goal.CONTAINERS_HSV,
    )
    session.recent_frame_times = [10.0, 10.25, 10.5]
    session.recent_detector_times[AnalyzeScene.Goal.CONTAINERS_HSV] = [
        10.0, 10.2, 10.4]

    assert SceneAnalyzer._observation_fps(session) == pytest.approx(4.0)
    assert SceneAnalyzer._detector_observation_fps(
        session, AnalyzeScene.Goal.CONTAINERS_HSV) == pytest.approx(5.0)


def test_final_summaries_use_each_detector_own_fps_frames_and_tf():
    session = Session(
        goal_handle=SimpleNamespace(), duration=2.0,
        requested_detectors=(
            AnalyzeScene.Goal.APRILTAGS | AnalyzeScene.Goal.CONTAINERS_HSV),
    )
    session.detector_frame_counts = {
        AnalyzeScene.Goal.APRILTAGS: 12,
        AnalyzeScene.Goal.CONTAINERS_HSV: 3,
    }
    session.detector_frames_with_base_transform = {
        AnalyzeScene.Goal.APRILTAGS: 10,
        AnalyzeScene.Goal.CONTAINERS_HSV: 2,
    }
    session.detector_first_frame_times = {
        AnalyzeScene.Goal.APRILTAGS: 10.0,
        AnalyzeScene.Goal.CONTAINERS_HSV: 10.0,
    }
    session.detector_last_frame_times = {
        AnalyzeScene.Goal.APRILTAGS: 11.0,
        AnalyzeScene.Goal.CONTAINERS_HSV: 11.0,
    }

    assert SceneAnalyzer._detector_summary(
        session, AnalyzeScene.Goal.APRILTAGS, 'FINAL'
    ) == 'FINAL 11.0fps F12 TF10/12'
    assert SceneAnalyzer._detector_summary(
        session, AnalyzeScene.Goal.CONTAINERS_HSV, 'FINAL'
    ) == 'FINAL 2.0fps F3 TF2/3'


def test_final_debug_uses_only_action_result_detections():
    analyzer = object.__new__(SceneAnalyzer)
    analyzer.tag_size_m = 0.032
    analyzer.latest_container_debug_frame = None
    tag_outputs = []
    container_outputs = []
    analyzer.debug_image_publisher = SimpleNamespace(publish=tag_outputs.append)
    analyzer.container_debug_image_publisher = SimpleNamespace(
        publish=container_outputs.append)

    image = np.zeros((240, 320, 3), dtype=np.uint8)
    transform = TransformStamped()
    transform.transform.rotation.w = 1.0
    frame = ContainerDebugFrame(
        header=Image().header,
        image=image,
        camera_matrix=np.array([
            [400.0, 0.0, 160.0],
            [0.0, 400.0, 120.0],
            [0.0, 0.0, 1.0],
        ]),
        camera_to_base=transform,
    )
    mask = np.zeros(image.shape[:2], dtype=np.uint8)
    mask[80:111, 80:111] = 255
    frame.container_masks = {BLUE: mask}
    session = Session(
        goal_handle=SimpleNamespace(), duration=2.0,
        requested_detectors=(
            AnalyzeScene.Goal.APRILTAGS | AnalyzeScene.Goal.CONTAINERS_HSV),
        started=time.monotonic() - 2.0,
        frames_processed=20,
        frames_with_base_transform=18,
        latest_debug_frame=frame,
    )
    tag = _tag_item(7, 0.4, 80.0)
    tag.pose.position.z = 0.5
    tag.pose.orientation.w = 1.0
    container = _container_item(RED, 0.0, z=0.5, frame='arm_base_link')
    container.observation_count = 12
    result = SimpleNamespace(
        best_apriltags_base=[tag],
        best_containers_base=[container],
        frames_processed=20,
        frames_with_base_transform=18,
    )

    analyzer.publish_final_debug_images(session, result, 'FINAL')

    assert len(tag_outputs) == 1
    assert len(container_outputs) == 1
    assert tag_outputs[0].encoding == 'bgr8'
    assert container_outputs[0].encoding == 'bgr8'
    assert analyzer.latest_container_debug_frame is not None
    assert np.count_nonzero(np.frombuffer(tag_outputs[0].data, np.uint8)) > 0
    assert np.count_nonzero(
        np.frombuffer(container_outputs[0].data, np.uint8)) > 0
    final_pixels = np.frombuffer(container_outputs[0].data, np.uint8).reshape(
        image.shape)
    assert final_pixels[95, 95, 0] > 0  # Final image retains the blue mask.

    empty_result = SimpleNamespace(
        best_apriltags_base=[],
        best_containers_base=[],
        frames_processed=20,
        frames_with_base_transform=18,
    )
    analyzer.publish_final_debug_images(session, empty_result, 'FINAL')
    assert len(tag_outputs) == 2
    assert len(container_outputs) == 2


def test_session_is_frozen_before_final_debug_is_published():
    analyzer = object.__new__(SceneAnalyzer)
    analyzer.sessions_lock = threading.RLock()
    analyzer.publish_debug_image = True
    analyzer.get_logger = lambda: _Logger()
    session = Session(
        goal_handle=SimpleNamespace(), duration=2.0,
        requested_detectors=AnalyzeScene.Goal.CONTAINERS_HSV,
    )
    analyzer.session = session
    expected = AnalyzeScene.Result()
    analyzer._result = lambda current, message: expected
    observed = []
    analyzer.publish_final_debug_images = (
        lambda current, result, status: observed.append(
            (analyzer.session, current, result, status)))

    result = analyzer._finish_session(session, 'done', 'FINAL')

    assert result is expected
    assert observed == [(None, session, expected, 'FINAL')]


def test_best_apriltag_order_is_preserved():
    best = {}
    SceneAnalyzer._update_best(best, _tag_item(4, 2.0, 80.0, 0, 10))
    SceneAnalyzer._update_best(best, _tag_item(4, 1.0, 20.0, 1, 20))
    assert best[4].pose_error == 1.0
    SceneAnalyzer._update_best(best, _tag_item(4, 1.0, 30.0, 0, 30))
    assert best[4].decision_margin == 30.0


def test_cube_color_votes_reach_scene_result_without_changing_best_pose():
    analyzer = object.__new__(SceneAnalyzer)
    analyzer.sessions_lock = threading.RLock()
    analyzer.base_frame = 'base_link'
    session = Session(goal_handle=SimpleNamespace(), duration=2.0,
                      requested_detectors=AnalyzeScene.Goal.APRILTAGS)
    camera = _tag_item(7, 0.4, 80.0)
    base = _tag_item(7, 0.4, 80.0)
    session.best_camera[7] = camera
    session.best_base[7] = base
    session.cube_color_votes[7] = [(RED, 0.9), (RED, 0.95)]

    result = analyzer._result(session, 'done')

    assert result.best_apriltags_camera[0].color == RED
    assert result.best_apriltags_base[0].color == RED
    assert result.best_apriltags_base[0].color_observation_count == 2
    assert result.best_apriltags_base[0].pose_error == 0.4
    assert session.best_base[7].color == 0
    published = SceneAnalyzer.detection_array(
        'base_link', Image(), result.best_apriltags_base)
    assert published.detections[0].color == RED
    assert published.detections[0].color_observation_count == 2


def test_usb_camera_and_vision_led_lifecycle_helpers_are_preserved():
    started = SimpleNamespace(success=False, message='Start Capturing')
    stopped = SimpleNamespace(success=False, message='Stop Capturing')
    assert _capture_request_succeeded(started, True)
    assert _capture_request_succeeded(stopped, False)

    analyzer = object.__new__(SceneAnalyzer)
    analyzer.manage_vision_led = True
    analyzer.vision_led_timeout = 0.1
    analyzer.vision_led_service = '/base_hardware/set_vision_led'
    analyzer.vision_led_client = _VisionLedClient()
    analyzer.get_logger = lambda: _Logger()
    assert analyzer._set_vision_led(True)
    assert analyzer._set_vision_led(False)
    assert analyzer.vision_led_client.requests == [True, False]


def test_analyze_scene_interface_contains_both_modalities():
    action = (
        PACKAGE.parent / 'interfaces' / 'action' / 'AnalyzeScene.action'
    ).read_text()
    assert 'uint8 APRILTAGS=1' in action
    assert 'uint8 CONTAINERS_HSV=8' in action
    assert 'uint8 TABLE_SURFACE=4' in action
    assert 'best_apriltags_base' in action
    assert 'best_containers_base' in action
    assert 'interfaces/TableSurfaceGrid table_surface_grid' in action
    assert 'table_candidate_poses_base' not in action
    assert 'table_footprint_half_extent' not in action
    grid = (
        PACKAGE.parent / 'interfaces' / 'msg' / 'TableSurfaceGrid.msg'
    ).read_text()
    assert 'uint8 FREE=1' in grid
    assert 'float64 resolution_m' in grid
    assert 'uint8[] cells' in grid
    assert 'bool continuous' in action


def _table_surface_analyzer() -> SceneAnalyzer:
    analyzer = object.__new__(SceneAnalyzer)
    analyzer.table_surface_white_min_value = 40
    analyzer.table_surface_white_max_value = 250
    analyzer.table_surface_white_min_saturation = 0
    analyzer.table_surface_white_max_saturation = 45
    analyzer.table_surface_black_min_value = 0
    analyzer.table_surface_black_max_value = 39
    analyzer.table_surface_black_min_saturation = 0
    analyzer.table_surface_black_max_saturation = 255
    analyzer.table_surface_min_matching_fraction = 0.95
    analyzer.table_surface_max_overexposed_fraction = 0.05
    return analyzer


def _table_surface_session() -> Session:
    return Session(
        goal_handle=SimpleNamespace(is_cancel_requested=False),
        duration=1.0,
        requested_detectors=AnalyzeScene.Goal.TABLE_SURFACE,
        work_surface_height_m=0.0,
        table_search_x_min_m=0.0,
        table_search_y_min_m=0.0,
        table_grid_resolution_m=0.10,
        table_grid_width=1,
        table_grid_height=1,
    )


def _downward_camera_transform() -> TransformStamped:
    transform = TransformStamped()
    transform.transform.translation.z = 1.0
    # Camera optical +Z points toward base -Z.
    transform.transform.rotation.x = 1.0
    transform.transform.rotation.w = 0.0
    return transform


def test_table_surface_grid_cell_requires_its_local_patch_to_be_white():
    analyzer = _table_surface_analyzer()
    session = _table_surface_session()
    matrix = np.array([[100.0, 0.0, 50.0],
                       [0.0, 100.0, 50.0],
                       [0.0, 0.0, 1.0]])
    image = np.full((100, 100, 3), 220, dtype=np.uint8)

    observed, confirmed, _debug = analyzer.evaluate_table_surface_grid(
        session, image, matrix, _downward_camera_transform())
    assert observed == [True]
    assert confirmed == [True]

    image[43:58, 43:58] = (0, 0, 180)
    _observed, confirmed, _debug = analyzer.evaluate_table_surface_grid(
        session, image, matrix, _downward_camera_transform())
    assert confirmed == [False]


def test_table_surface_grid_uses_all_pixels_inside_projected_cell():
    analyzer = _table_surface_analyzer()
    session = _table_surface_session()
    matrix = np.array([[100.0, 0.0, 50.0],
                       [0.0, 100.0, 50.0],
                       [0.0, 0.0, 1.0]])
    image = np.full((100, 100, 3), 220, dtype=np.uint8)

    # This stripe lies between the former 3x3 sample columns (45, 50, 55).
    # Rasterizing the complete projected cell must still detect it.
    image[45:56, 47:49] = (0, 0, 180)

    observed, confirmed, _debug = analyzer.evaluate_table_surface_grid(
        session, image, matrix, _downward_camera_transform())

    assert observed == [True]
    assert confirmed == [False]


def test_table_surface_accepts_black_and_white_but_rejects_color():
    analyzer = _table_surface_analyzer()
    session = _table_surface_session()
    matrix = np.array([[100.0, 0.0, 50.0],
                       [0.0, 100.0, 50.0],
                       [0.0, 0.0, 1.0]])
    image = np.full((100, 100, 3), 220, dtype=np.uint8)
    # Dark red has high saturation; only the low-value branch accepts it.
    image[43:58, 43:58] = (0, 0, 30)
    observed, confirmed, _ = analyzer.evaluate_table_surface_grid(
        session, image, matrix, _downward_camera_transform())
    assert observed == [True]
    assert confirmed == [True]
    image[43:58, 43:58] = (0, 0, 180)
    observed, confirmed, _ = analyzer.evaluate_table_surface_grid(
        session, image, matrix, _downward_camera_transform())
    assert observed == [True]
    assert confirmed == [False]


@pytest.mark.parametrize('value,saturation,expected', [
    (200, 40, True),   # white range
    (170, 40, False),  # below white minimum value
    (230, 40, False),  # above white maximum value
    (200, 10, False),  # below white minimum saturation
    (200, 70, False),  # above white maximum saturation
    (30, 80, True),    # black range
    (5, 80, False),    # below black minimum value
    (50, 80, False),   # above black maximum value
    (30, 10, False),   # below black minimum saturation
    (30, 170, False),  # above black maximum saturation
])
def test_table_surface_white_and_black_hsv_ranges_are_independent(
    value, saturation, expected,
):
    analyzer = _table_surface_analyzer()
    analyzer.table_surface_white_min_value = 180
    analyzer.table_surface_white_max_value = 220
    analyzer.table_surface_white_min_saturation = 20
    analyzer.table_surface_white_max_saturation = 60
    analyzer.table_surface_black_min_value = 10
    analyzer.table_surface_black_max_value = 40
    analyzer.table_surface_black_min_saturation = 30
    analyzer.table_surface_black_max_saturation = 150
    pixel = cv2.cvtColor(
        np.array([[[0, saturation, value]]], dtype=np.uint8),
        cv2.COLOR_HSV2BGR)[0, 0]
    image = np.tile(pixel, (100, 100, 1))
    matrix = np.array([[100.0, 0.0, 50.0],
                       [0.0, 100.0, 50.0],
                       [0.0, 0.0, 1.0]])

    _observed, confirmed, _debug = analyzer.evaluate_table_surface_grid(
        _table_surface_session(), image, matrix,
        _downward_camera_transform(), render_debug=False)

    assert confirmed == [expected]


@pytest.mark.parametrize('color,channel', [
    ('white', 'value'),
    ('white', 'saturation'),
    ('black', 'value'),
    ('black', 'saturation'),
])
def test_table_surface_rejects_inverted_hsv_limits(color, channel):
    parameters = yaml.safe_load(
        (PACKAGE / 'config' / 'vision.yaml').read_text()
    )['scene_analyzer']['ros__parameters']
    parameters[f'table_surface_{color}_min_{channel}'] = 200
    parameters[f'table_surface_{color}_max_{channel}'] = 100
    analyzer = object.__new__(SceneAnalyzer)
    analyzer.get_parameter = lambda name: SimpleNamespace(value=parameters[name])

    with pytest.raises(ValueError, match='0 <= min <= max <= 255'):
        analyzer._configure_table_surface_detector()


def test_table_surface_does_not_treat_clipped_highlights_as_free_space():
    analyzer = _table_surface_analyzer()
    session = _table_surface_session()
    matrix = np.array([[100.0, 0.0, 50.0],
                       [0.0, 100.0, 50.0],
                       [0.0, 0.0, 1.0]])
    image = np.full((100, 100, 3), 255, dtype=np.uint8)

    observed, confirmed, _debug = analyzer.evaluate_table_surface_grid(
        session, image, matrix, _downward_camera_transform())
    assert observed == [False]
    assert confirmed == [False]


def test_table_surface_result_requires_repeated_confirmation():
    analyzer = _table_surface_analyzer()
    analyzer.sessions_lock = threading.RLock()
    analyzer.base_frame = 'arm_base_link'
    analyzer.table_surface_min_confirmed_frames = 2
    analyzer.table_surface_min_confirmed_ratio = 0.60
    session = _table_surface_session()
    session.table_cell_observations = [3]
    session.table_cell_confirmations = [2]

    result = analyzer._result(session, 'ok')

    assert list(result.table_surface_grid.cells) == [TableSurfaceGrid.FREE]

    session.table_cell_confirmations = [1]
    result = analyzer._result(session, 'ok')
    assert list(result.table_surface_grid.cells) == [TableSurfaceGrid.BLOCKED]


def test_table_surface_live_debug_reports_current_grid_and_session_counts():
    analyzer = _table_surface_analyzer()
    analyzer.table_surface_min_confirmed_frames = 2
    analyzer.table_surface_min_confirmed_ratio = 0.60
    output = []
    labels = []
    analyzer.table_surface_debug_image_publisher = SimpleNamespace(
        publish=output.append)
    analyzer._draw_debug_text = (
        lambda _image, label, _origin, **_kwargs: labels.append(label))
    session = _table_surface_session()
    session.table_cell_observations = [3]
    session.table_cell_confirmations = [2]
    session.detector_frame_counts[AnalyzeScene.Goal.TABLE_SURFACE] = 3
    session.detector_frames_with_base_transform[
        AnalyzeScene.Goal.TABLE_SURFACE] = 2
    source = Image()
    source.header.stamp.sec = 12
    debug = np.full((100, 100, 3), 220, dtype=np.uint8)

    analyzer.publish_table_surface_debug_image(
        source, debug, session, [True], [False])

    assert labels == ['LIVE 0.0fps F3 TF2/3', 'GRID OBS1 OK0 FREE1 BLOCK0 UNK0']
    assert len(output) == 1
    assert output[0].header.stamp.sec == 12
    assert output[0].encoding == 'bgr8'
    assert np.frombuffer(output[0].data, np.uint8).reshape(100, 100, 3)[
        0, 0].tolist() == [0, 0, 0]


def test_table_surface_gets_its_own_final_debug_summary():
    analyzer = _table_surface_analyzer()
    outputs = []
    analyzer.table_surface_debug_image_publisher = SimpleNamespace(
        publish=outputs.append)
    session = _table_surface_session()
    session.detector_frame_counts[AnalyzeScene.Goal.TABLE_SURFACE] = 5
    session.detector_frames_with_base_transform[
        AnalyzeScene.Goal.TABLE_SURFACE] = 4
    session.detector_first_frame_times[
        AnalyzeScene.Goal.TABLE_SURFACE] = 10.0
    session.detector_last_frame_times[
        AnalyzeScene.Goal.TABLE_SURFACE] = 11.0
    image = np.full((100, 100, 3), 220, dtype=np.uint8)
    frame = ContainerDebugFrame(
        header=Image().header,
        image=image,
        camera_matrix=np.array([
            [100.0, 0.0, 50.0],
            [0.0, 100.0, 50.0],
            [0.0, 0.0, 1.0],
        ]),
        camera_to_base=_downward_camera_transform(),
    )
    session.latest_debug_frames[AnalyzeScene.Goal.TABLE_SURFACE] = frame
    grid = TableSurfaceGrid()
    grid.cells = [TableSurfaceGrid.FREE]
    result = SimpleNamespace(table_surface_grid=grid)

    analyzer.publish_final_debug_images(session, result, 'FINAL')

    assert len(outputs) == 1
    assert outputs[0].encoding == 'bgr8'
    assert np.count_nonzero(np.frombuffer(outputs[0].data, np.uint8)) > 0


def test_hsv_result_requires_three_stable_frames_and_keeps_fixed_top_height():
    from vision.hsv_container import Blob, PixelObservation, PixelTrack

    analyzer = object.__new__(SceneAnalyzer)
    analyzer.hsv_min_frames = 3
    analyzer.hsv_center_tolerance = 6.0
    observations = []
    for frame, x in enumerate((40.0, 42.0, 41.0), 1):
        camera = ContainerStampedDetection()
        camera.color = RED
        camera.pose.position.x = x / 100.0
        camera.pose.position.z = 0.30
        camera.pose.orientation.w = 1.0
        base = ContainerStampedDetection()
        base.color = RED
        base.pose.position.x = x / 100.0
        base.pose.position.z = 0.173
        base.pose.orientation.w = 1.0
        observations.append(PixelObservation(
            frame, Blob(RED, (x, 30.0), 8000, False), camera, base))
    track = PixelTrack(RED, observations)
    assert analyzer._confirmed_hsv_container_results([
        PixelTrack(RED, observations[:2])]) == ([], [])
    camera, base = analyzer._confirmed_hsv_container_results([track])
    assert len(camera) == len(base) == 1
    assert base[0].observation_count == 3
    assert base[0].pose.position.x == pytest.approx(0.41)
    assert base[0].pose.position.z == pytest.approx(0.173)
    assert base[0].color == RED


def test_hsv_image_callback_returns_confirmed_base_pose_from_pixel_only():
    analyzer = _analyzer_for_container()
    analyzer.base_frame = 'base_link'
    analyzer.floor_frame = 'base_footprint'
    analyzer.sessions_lock = threading.RLock()
    analyzer.session = Session(
        goal_handle=SimpleNamespace(is_cancel_requested=False),
        duration=2.0, requested_detectors=AnalyzeScene.Goal.CONTAINERS_HSV,
        work_surface_height_m=0.10)
    analyzer.last_detection_time = float('-inf')
    analyzer.detection_period = 0.0
    analyzer.publish_debug_image = False
    analyzer.hsv_min_areas = (100, 100, 100)
    analyzer.hsv_min_partial_areas = (100, 100, 100)
    analyzer.hsv_min_frames = 3
    analyzer.hsv_center_tolerance = 5.0
    analyzer.camera_info = SimpleNamespace(
        p=[400.0, 0.0, 160.0, 0.0, 0.0, 400.0, 120.0, 0.0,
           0.0, 0.0, 1.0, 0.0],
        header=SimpleNamespace(frame_id='camera'))
    transform = TransformStamped()
    transform.header.frame_id = 'base_link'
    transform.child_frame_id = 'camera'
    transform.transform.translation.z = 0.5
    transform.transform.rotation.x = 1.0
    transform.transform.rotation.w = 0.0
    floor_transform = TransformStamped()
    floor_transform.transform.translation.z = -0.097
    analyzer.tf_buffer = SimpleNamespace(
        lookup_transform=lambda _target, source, *_args, **_kwargs:
        floor_transform if source == 'base_footprint' else transform)
    outputs = []
    analyzer.container_detection_publisher = SimpleNamespace(
        publish=outputs.append)
    analyzer.container_camera_detection_publisher = SimpleNamespace(
        publish=lambda *_args: None)
    image = np.zeros((240, 320, 3), np.uint8)
    cv2.rectangle(image, (180, 130), (219, 169), (255, 0, 0), -1)
    message = Image()
    message.header.frame_id = 'camera'
    message.height, message.width = image.shape[:2]
    message.encoding = 'bgr8'
    message.step = message.width * 3
    message.data = image.tobytes()
    for frame in range(3):
        message.header.stamp.nanosec = frame + 1
        analyzer.image_callback(message)
    assert len(outputs) == 3
    assert len(outputs[-1].detections) == 1
    _camera, confirmed = analyzer._confirmed_hsv_container_results(
        analyzer.session.hsv_container_tracks)
    assert len(confirmed) == 1
    assert confirmed[0].color == BLUE
    assert confirmed[0].observation_count == 3
    assert confirmed[0].pose.position.z == pytest.approx(0.076)
    assert confirmed[0].pose.position.x == pytest.approx(
        (199.5 - 160) / 400 * (0.5 - 0.076))


def test_hsv_area_parameter_names_match_height_bands():
    parameters = yaml.safe_load((PACKAGE / 'config' / 'vision.yaml').read_text())[
        'scene_analyzer']['ros__parameters']
    assert parameters['hsv_container_min_area_le_7_5cm_px'] == 4000
    assert parameters['hsv_container_min_area_le_12_5cm_px'] == 6500
    assert parameters['hsv_container_min_area_gt_12_5cm_px'] == 9000
    assert parameters['hsv_container_min_partial_area_le_7_5cm_px'] == 1800
    assert parameters['hsv_container_min_partial_area_le_12_5cm_px'] == 2500
    assert parameters['hsv_container_min_partial_area_gt_12_5cm_px'] == 5000


@pytest.mark.parametrize('initially_on', [False, True])
@pytest.mark.parametrize('hold_led_off', [False, True])
def test_vision_only_releases_resources_it_enabled(initially_on, hold_led_off):
    analyzer = object.__new__(SceneAnalyzer)
    analyzer.sessions_lock = threading.RLock()
    analyzer.image_condition = threading.Condition()
    analyzer.pending_images = {}
    analyzer.manage_vision_led = True
    analyzer._hold_led_off = hold_led_off
    analyzer.manage_camera_capture = True
    analyzer.vision_led_state_client = object()
    analyzer.camera_state_client = object()
    analyzer.vision_led_state_service = '/base_hardware/get_vision_led'
    analyzer.camera_state_service = '/camera/get_capture'
    analyzer.vision_led_timeout = 0.1
    analyzer.camera_capture_timeout = 0.1
    analyzer.camera_stabilization = 0.0
    analyzer.feedback_period = 1e20
    analyzer.capture_condition = threading.Condition()
    analyzer.input_lifecycle_guard = SimpleNamespace(trigger=lambda: None)
    analyzer._resource_state = lambda *_args: initially_on
    commands = []
    analyzer._set_vision_led = lambda value: commands.append(('led', value)) or True
    analyzer._wait_for_camera_capture = (
        lambda value: commands.append(('camera', value)) or True)
    analyzer._finish_session = lambda *_args: SimpleNamespace()
    goal = SimpleNamespace(
        request=SimpleNamespace(
            duration=SimpleNamespace(sec=0, nanosec=10_000_000),
            requested_detectors=AnalyzeScene.Goal.APRILTAGS,
            work_surface_height_m=0.1,
            table_grid_resolution_m=0.01,
            table_search_x_min_m=0.0,
            table_search_x_max_m=0.0,
            table_search_y_min_m=0.0,
            table_search_y_max_m=0.0,
        ),
        is_cancel_requested=False,
        is_active=True,
        executing=lambda: None,
        abort=lambda _result: None,
        publish_feedback=lambda _feedback: None,
    )

    analyzer.execute_callback(goal)

    if initially_on:
        assert commands == []
    elif hold_led_off:
        assert commands == [('camera', True), ('camera', False)]
    else:
        assert commands == [
            ('led', True), ('camera', True),
            ('camera', False), ('led', False),
        ]


def _apriltag_frame_fixture():
    from sensor_msgs.msg import CameraInfo
    goal = AnalyzeScene.Goal(requested_detectors=AnalyzeScene.Goal.APRILTAGS)
    session = Session(goal_handle=SimpleNamespace(request=goal, is_cancel_requested=False),
                      duration=1, requested_detectors=goal.requested_detectors, work_surface_height_m=0)
    analyzer = object.__new__(SceneAnalyzer)
    analyzer.session = session
    analyzer.sessions_lock = threading.Lock()
    info = CameraInfo()
    info.header.frame_id = 'camera'
    info.p = [100., 0., 50., 0., 0., 100., 50., 0., 0., 0., 1., 0.]
    analyzer.camera_info = info
    transform = TransformStamped()
    transform.transform.rotation.w = 1.
    analyzer.tf_buffer = SimpleNamespace(lookup_transform=lambda *_a, **_k: transform)
    analyzer.last_detection_time = 0
    analyzer.detection_period = 0
    analyzer.publish_debug_image = False
    analyzer.base_frame = 'arm_base_link'
    analyzer.tag_frame_prefix = 'tag'
    analyzer.tag_size_m = .02
    analyzer.max_hamming = 0
    analyzer.min_decision_margin = 10
    analyzer.red_ranges = ((0, 12), (168, 179))
    analyzer.blue_range = (92, 138)
    analyzer.min_saturation = 80
    analyzer.min_value = 45
    analyzer.image_to_bgr8 = lambda _m: np.zeros((100, 100, 3), dtype=np.uint8)
    detections = [SimpleNamespace(tag_id=1, tag_family=b'tag36h11', hamming=0, decision_margin=50.,
              pose_t=np.array([[0.], [0.], [z]]), pose_R=np.eye(3), pose_err=.01,
              corners=np.array([[40., 40.], [60., 40.], [60., 60.], [40., 60.]])) for z in (.02, .07)]
    analyzer.apriltag_detector = SimpleNamespace(detect=lambda *_a, **_k: detections)
    publisher = SimpleNamespace(publish=lambda _v: None)
    analyzer.camera_pose_publisher = publisher
    analyzer.camera_detection_publisher = publisher
    analyzer.pose_publisher = publisher
    analyzer.detection_publisher = publisher
    transforms = []
    analyzer.tf_broadcaster = SimpleNamespace(sendTransform=transforms.extend)
    message = Image()
    message.header.frame_id = 'camera'
    return analyzer, session, message, detections, transform, transforms


def test_frame_merges_equal_ids_regardless_of_height():
    analyzer, session, message, _, _, _ = _apriltag_frame_fixture()
    analyzer._process_image(message)
    assert session.frames_with_base_transform == 1
    assert len(session.best_base) == len(session.best_camera) == 1


@pytest.mark.parametrize('empty_reason', ['no_tags', 'rejected_tags'])
def test_apriltag_negative_observation_validates_tf_without_detected_poses(empty_reason):
    analyzer, session, message, detections, transform, _ = _apriltag_frame_fixture()
    if empty_reason == 'no_tags':
        detections.clear()
    else:
        for detection in detections:
            detection.decision_margin = 0.0
    lookups = []
    def lookup(*args, **kwargs):
        lookups.append(args)
        return transform
    analyzer.tf_buffer = SimpleNamespace(lookup_transform=lookup)

    analyzer._process_image(message)

    assert session.frames_processed == 1
    assert session.frames_with_base_transform == 1
    assert not session.best_base
    assert not session.best_camera
    assert len(lookups) == 1
    assert lookups[0][:2] == ('arm_base_link', 'camera')
    assert lookups[0][2] == message.header.stamp


def test_empty_apriltag_frame_with_unavailable_tf_is_not_a_valid_negative_observation():
    analyzer, session, message, detections, transform, _ = _apriltag_frame_fixture()
    detections.clear()
    assert session.last_base_transform is None
    lookups = []
    def unavailable(*args, **kwargs):
        lookups.append(args)
        raise TransformException('TF indisponível no timestamp da imagem')
    analyzer.tf_buffer = SimpleNamespace(lookup_transform=unavailable)

    analyzer._process_image(message)

    assert len(lookups) == 2
    assert session.frames_processed == 1
    assert session.frames_with_base_transform == 0
    assert not session.best_base



@pytest.mark.parametrize('fallback', ['latest', 'session'])
@pytest.mark.parametrize('empty', [False, True])
def test_apriltag_only_frame_uses_tf_fallback_without_enabling_other_detectors(fallback, empty):
    analyzer, session, message, detections, transform, _ = _apriltag_frame_fixture()
    message.header.stamp.sec = 123
    transform.transform.translation.x = .012
    if empty:
        detections.clear()
    if fallback == 'session':
        # Acquire the cached transform from a real earlier frame of this goal.
        analyzer._process_image(message)
    lookups = []
    def lookup(*args, **kwargs):
        lookups.append(args)
        if len(lookups) == 1 or fallback == 'session':
            raise TransformException('TF temporariamente indisponível')
        return transform
    analyzer.tf_buffer = SimpleNamespace(lookup_transform=lookup)

    analyzer._process_image(message)

    assert session.requested_detectors == AnalyzeScene.Goal.APRILTAGS
    assert len(lookups) == 2
    assert lookups[0][2] == message.header.stamp
    assert lookups[1][2].nanoseconds == 0
    assert session.frames_with_base_transform == (2 if fallback == 'session' else 1)
    if empty:
        assert not session.best_base
    else:
        assert session.best_base[1].pose.position.x == pytest.approx(.012)
    assert session.last_base_transform == transform


def test_new_apriltag_session_does_not_inherit_previous_goal_tf():
    analyzer, previous, message, _detections, _transform, _ = _apriltag_frame_fixture()
    analyzer._process_image(message)
    assert previous.last_base_transform is not None
    current = Session(goal_handle=previous.goal_handle, duration=1,
                      requested_detectors=AnalyzeScene.Goal.APRILTAGS)
    analyzer.session = current
    def unavailable(*_args, **_kwargs):
        raise TransformException('no TF')
    analyzer.tf_buffer = SimpleNamespace(lookup_transform=unavailable)

    analyzer._process_image(message)

    assert current.frames_processed == 1
    assert current.frames_with_base_transform == 0
    assert current.last_base_transform is None
    assert not current.best_base

def test_frame_preserves_distinct_ids_at_the_same_height():
    analyzer, session, message, detections, _, transforms = _apriltag_frame_fixture()
    detections[1].tag_id = 2
    detections[1].pose_t = detections[0].pose_t.copy()
    analyzer._process_image(message)
    assert set(session.best_base) == {1, 2}
    assert {item.child_frame_id for item in transforms} == {
        'tag_tag36h11_1', 'tag_tag36h11_2'}


@pytest.mark.parametrize('local_y,limit,expected', [
    (-0.30, -0.35, 1),
    (-0.35, -0.35, 1),
    (-0.350001, -0.35, 0),
    (-0.40, -0.45, 1),
])
def test_apriltag_workspace_filters_duplicate_before_ranking_and_color_votes(
        monkeypatch, local_y, limit, expected):
    analyzer, session, message, detections, transform, transforms = (
        _apriltag_frame_fixture())
    session.apriltag_min_y_m = limit
    # Camera coordinates alone would accept both; apply the base translation.
    transform.transform.translation.y = -0.20
    detections[0].pose_t[1, 0] = local_y + 0.20
    detections[1].pose_t[1, 0] = -0.60 + 0.20
    # The distant duplicate would win pose ranking and overwrite the color vote.
    detections[0].pose_err = 0.02
    detections[1].pose_err = 0.001
    colors = iter([(RED, 0.9), (BLUE, 0.99)])
    monkeypatch.setattr('vision.scene_analyzer.classify_cube_color',
                        lambda *_args: next(colors))
    outputs = {}
    for name in ('camera_pose_publisher', 'camera_detection_publisher',
                 'pose_publisher', 'detection_publisher'):
        setattr(analyzer, name, SimpleNamespace(
            publish=lambda value, key=name: outputs.setdefault(key, value)))

    analyzer._process_image(message)

    assert len(session.best_base) == len(session.best_camera) == expected
    assert len(session.latest_camera) == len(session.latest_base) == expected
    assert len(transforms) == expected
    assert len(outputs['camera_pose_publisher'].poses) == expected
    assert len(outputs['pose_publisher'].poses) == expected
    assert len(outputs['camera_detection_publisher'].detections) == expected
    assert len(outputs['detection_publisher'].detections) == expected
    if expected:
        selected = next(iter(session.best_base.values()))
        assert selected.pose.position.y == pytest.approx(local_y)
        assert selected.pose_error == 0.02
        assert session.cube_color_votes == {1: [(RED, 0.9)]}
    else:
        assert session.cube_color_votes == {}


def test_apriltag_workspace_rejects_tags_without_base_tf():
    analyzer, session, message, _, _, transforms = _apriltag_frame_fixture()

    def missing_transform(*_args, **_kwargs):
        raise TransformException('no TF')

    analyzer.tf_buffer.lookup_transform = missing_transform
    analyzer._process_image(message)

    assert session.frames_with_base_transform == 0
    assert session.best_camera == session.best_base == {}
    assert session.latest_camera == session.latest_base == []
    assert session.cube_color_votes == {}
    assert transforms == []
