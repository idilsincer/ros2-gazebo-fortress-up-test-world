"""Colour verification and range estimation for the visual servo.

These helpers only need OpenCV/NumPy and are unit tested without ROS.
"""

import numpy as np


def image_to_bgr(msg):
    """Convert sensor_msgs/Image data to an HxWx3 BGR numpy array."""
    encoding = (msg.encoding or '').lower()
    channels = 4 if encoding in ('rgba8', 'bgra8') else 3
    if msg.width <= 0 or msg.height <= 0:
        raise ValueError('empty image')
    row_bytes = int(msg.step) if msg.step else msg.width * channels
    minimum = row_bytes * msg.height
    data = np.frombuffer(msg.data, dtype=np.uint8, count=minimum)
    rows = data.reshape(msg.height, row_bytes)
    image = rows[:, :msg.width * channels].reshape(
        msg.height, msg.width, channels)
    if channels == 4:
        image = image[:, :, :3]
    image = np.ascontiguousarray(image)
    if encoding.startswith('rgb'):
        return image[:, :, ::-1]
    return image


def red_pixel_stats(bgr, bbox, max_hue=2, min_saturation=60, min_value=60):
    """Count pure-red and red-like pixels inside a bbox.

    The pure-red band is narrower than the candidate band used for the
    purity ratio. The ratio helps reject orange-red surfaces.
    """
    import cv2

    x, y, width, height = bbox
    h, w = bgr.shape[:2]
    x0 = max(0, int(round(x)))
    y0 = max(0, int(round(y)))
    x1 = min(w, int(round(x + width)))
    y1 = min(h, int(round(y + height)))
    if x1 - x0 < 2 or y1 - y0 < 2:
        return 0, 0, 0.0
    patch = bgr[y0:y1, x0:x1]
    hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)

    pure = (((hsv[:, :, 0] <= max_hue) | (hsv[:, :, 0] >= 180 - max_hue)) &
            (hsv[:, :, 1] >= min_saturation) &
            (hsv[:, :, 2] >= min_value))
    like = (((hsv[:, :, 0] <= 10) | (hsv[:, :, 0] >= 170)) &
            (hsv[:, :, 1] >= 60) & (hsv[:, :, 2] >= 40))
    pure_count = int(np.count_nonzero(pure))
    like_count = int(np.count_nonzero(like))
    ratio = pure_count / float(like_count) if like_count else 0.0
    return pure_count, like_count, ratio


def bbox_to_range(bbox, image_width, horizontal_fov, panel_width):
    """Range [m] from the apparent width of the panel (pinhole model)."""
    width_px = max(1.0, float(bbox[2]))
    focal = 0.5 * image_width / np.tan(0.5 * horizontal_fov)
    return focal * panel_width / width_px


def panel_from_scan(bbox, image_width, horizontal_fov, panel_width, scan,
                    camera_x=0.438):
    """Estimate a red panel's centre and face distance in camera coordinates.

    The image identifies the panel. Its matched lidar returns define a line
    in the horizontal plane. When a panel edge is outside the image, infer
    the centre from the visible edge and the known panel width.
    """
    x, _, width, _ = bbox
    focal = 0.5 * image_width / np.tan(0.5 * horizontal_fov)
    ranges = np.asarray(scan.ranges)
    angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
    valid = (ranges > scan.range_min) & (ranges < scan.range_max)
    camera_depth = ranges[valid] * np.cos(angles[valid]) - camera_x
    lateral = ranges[valid] * np.sin(angles[valid])
    columns = image_width / 2 - focal * lateral / np.maximum(0.1, camera_depth)
    in_box = ((camera_depth > 0.2) & (columns > x + width * 0.18) &
              (columns < x + width * 0.82))
    points = np.column_stack((camera_depth[in_box], lateral[in_box]))
    if len(points) < 6:
        return None
    centre = np.median(points, axis=0)
    # Remove isolated returns before fitting the panel face.
    points = points[np.linalg.norm(points - centre, axis=1) < panel_width * 0.60]
    if len(points) < 6:
        return None
    centre = points.mean(axis=0)
    _, spread, axes = np.linalg.svd(points - centre, full_matrices=False)
    if spread[0] < 0.15 or spread[1] > 0.10 * spread[0]:
        return None
    normal, tangent = axes[1], axes[0]
    if tangent[1] < 0:
        tangent = -tangent
    signed_distance = float(centre @ normal)
    def point_from_column(column):
        ray = np.array((1.0, (image_width / 2 - column) / focal))
        denominator = ray @ normal
        if abs(denominator) < 0.15:
            return None
        return ray * (signed_distance / denominator)

    left = point_from_column(x) if x > 2 else None
    right = point_from_column(x + width - 1) if x + width < image_width - 2 else None
    # Image-left points toward the positive lateral axis.
    if left is not None and right is not None:
        if not 0.65 * panel_width < np.linalg.norm(left - right) < 1.25 * panel_width:
            return None
        target = (left + right) / 2
    elif left is not None:
        target = left - tangent * panel_width / 2
    elif right is not None:
        target = right + tangent * panel_width / 2
    else:
        return None
    if target[0] <= 0.2:
        return None
    offset = -2 * focal / image_width * target[1] / target[0]
    return float(offset), abs(signed_distance)
