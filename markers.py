# ECE 5725 | ArUco detection
import cv2


def make_detector(dictionary):
    if hasattr(cv2.aruco, "ArucoDetector"):
        return cv2.aruco.ArucoDetector(dictionary)
    return dictionary


def find_markers(frame, detector):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if hasattr(cv2.aruco, "ArucoDetector"):
        corners, ids, _ = detector.detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, detector)
    if ids is None:
        return []
    results = []
    for marker, corners_for_marker in zip(ids.flatten(), corners):
        points = corners_for_marker.reshape(4, 2)
        offset = points[:, 0].mean() - frame.shape[1] / 2
        results.append((int(marker), offset, points))
    return results
