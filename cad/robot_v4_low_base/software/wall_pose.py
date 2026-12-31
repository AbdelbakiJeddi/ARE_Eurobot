#!/usr/bin/env python3
"""Find the wall in front of the robot and measure how it stands.

Each stone carries an ArUco 4x4 tag, number 13, 80 mm wide, on each long face (rules 2027).
Input:  one undistorted camera picture, the camera matrix K, and where the camera sits on the robot.
Output: distance, sideways offset and yaw of the wall in the robot's axes, and what to do next.

Robot axes: x forward, y left, z up, mm, origin on the table under the wheel axle.
"""
import numpy as np
import cv2

TAG_ID, TAG = 13, 80.0
LENS = np.array([117.0, 0.0, 328.5])     # measure yours after calibration
TILT = 29.0                              # degrees down
GRIP_X = 160.0                           # near face of the wall when the boxes sit on the rubber rails of the head
MAX_YAW, MAX_SIDE = 2.0, 10.0            # degrees, mm. The side arms centre the stack: 4 degrees and 20 mm worked in simulation

_det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
                               cv2.aruco.DetectorParameters())
_det_params = _det.getDetectorParameters()
_det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
_det.setDetectorParameters(_det_params)
_OBJ = np.array([[-TAG/2, TAG/2, 0], [TAG/2, TAG/2, 0], [TAG/2, -TAG/2, 0], [-TAG/2, -TAG/2, 0]], np.float32)


def cam_to_robot(tilt=TILT):
    """columns: the camera's x (right), y (down), z (forward) written in robot axes"""
    t = np.radians(tilt)
    return np.array([[0, -np.sin(t), np.cos(t)], [-1, 0, 0], [0, -np.cos(t), -np.sin(t)]])


def find_tags(gray, K):
    corners, ids, _ = _det.detectMarkers(gray)
    out = []
    if ids is None:
        return out
    R = cam_to_robot()
    for c, i in zip(corners, ids.ravel()):
        if i != TAG_ID:
            continue
        ok, rv, tv = cv2.solvePnP(_OBJ, c.reshape(4, 2), K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if ok:
            pts = (cv2.Rodrigues(rv)[0] @ _OBJ.T + tv).T @ R.T + LENS
            up = pts[0] - pts[3]
            out.append({'centre': pts.mean(0), 'corners': pts, 'px': c.reshape(4, 2), 'up': up/np.linalg.norm(up)})
    return out


def wall_pose(gray, K):
    """returns a dict with x, y, yaw, stones, lying, action"""
    tags = find_tags(gray, K)
    if not tags:
        return {'stones': 0, 'action': 'no tag: end face or empty, look from another side'}
    # tags of one wall share x and y; keep the group nearest to the robot
    near = min(t['centre'][0] for t in tags)
    tags = [t for t in tags if t['centre'][0] < near + 60]
    # a stone may be stacked upside down: number the corners from the upper left again
    for t in tags:
        if t['up'][2] < -0.5:
            t['px'] = np.roll(t['px'], 2, axis=0)
    # one plane through all tag corners: refine on the picture itself, x, y and yaw together
    img = np.concatenate([t['px'] for t in tags]).astype(float)
    z = [t['centre'][2] for t in tags]
    row = [int(np.clip(round((q - 55)/110), 0, 2)) for q in z]
    standing = np.median([abs(t['up'][2]) for t in tags]) < 0.5      # tag turned a quarter: the stone stands on its end
    x, y = np.median([t['centre'][0] for t in tags]), np.median([t['centre'][1] for t in tags])
    R = cam_to_robot()

    def project(p):
        c, s = np.cos(p[2]), np.sin(p[2])
        P = []
        for r, t in zip(row, tags):
            for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
                P.append([p[0] - s*a*TAG/2, p[1] + c*a*TAG/2, 55 + 110*r + b*TAG/2])
        q = (np.array(P) - LENS) @ R
        return np.c_[K[0, 0]*q[:, 0]/q[:, 2] + K[0, 2], K[1, 1]*q[:, 1]/q[:, 2] + K[1, 2]]
    p = np.array([x, y, 0.0])
    if not standing:
        for _ in range(15):
            r = (img - project(p)).ravel()
            J = np.array([(project(p + d) - project(p)).ravel()/h for d, h in
                          ((np.array([.01, 0, 0]), .01), (np.array([0, .01, 0]), .01), (np.array([0, 0, 1e-5]), 1e-5))]).T
            dp = np.linalg.lstsq(J, r, rcond=None)[0]
            p = p + dp
            if np.abs(dp).max() < 1e-6:
                break
    yaw = float(np.degrees(p[2]))
    res = {'x': float(p[0]), 'y': float(p[1]), 'yaw': yaw, 'stones': len(set(row)), 'standing': bool(standing)}
    if standing:
        res['action'] = 'stone stands on its end: not a wall, skip'
    elif len(set(row)) < 3:
        res['action'] = 'fewer than 3 tags: move back 30 mm and look again'
    elif abs(yaw) > MAX_YAW or abs(p[1]) > MAX_SIDE:
        res['action'] = 'turn and shift the robot, then look again'
    else:
        res['action'] = f'open the arms and drive {p[0] - GRIP_X:.0f} mm forward'
    return res
