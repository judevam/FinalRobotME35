
import cv2
import math
import numpy as np

marker_size = 10

cam = cv2.VideoCapture(0)

dictionary = cv2.aruco.getPredefinedDictionary(
    cv2.aruco.DICT_4X4_50
)

detector = cv2.aruco.ArucoDetector(
    dictionary, cv2.aruco.DetectorParameters()
)

try:
    while True:
        ret, frame = cam.read()

        if not ret:
            continue

        corners, ids, _ = detector.detectMarkers(frame)

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            centers = {}

            for i, marker_id in enumerate(ids.flatten()):
                center = corners[i][0].mean(axis=0)
                centers[marker_id] = center

                cv2.circle(
                    frame,
                    tuple(center.astype(int)),
                    5,
                    (0, 0, 255),
                    -1
                )

            # Need all three markers
            if 0 in centers and 1 in centers and 2 in centers:

                p0 = centers[0]
                p1 = centers[1]
                p2 = centers[2]

                # Direction from ID 0 to ID 1
                x_axis = p1 - p0
                axis_length = np.linalg.norm(x_axis)

                if axis_length > 0:

                    x_axis = x_axis / axis_length

                    # Perpendicular Y-axis
                    y_axis = np.array([-x_axis[1], x_axis[0]])

                    # Position of ID 2 relative to ID 0
                    relative_position = p2 - p0

                    x_pixels = np.dot(relative_position, x_axis)
                    y_pixels = np.dot(relative_position, y_axis)

                    # Estimate pixel-to-cm scale using ID 0
                    marker_corners = corners[
                        list(ids.flatten()).index(0)
                    ][0]

                    width_pixels = np.linalg.norm(
                        marker_corners[1] - marker_corners[0]
                    )

                    pixels_per_cm = width_pixels / marker_size

                    x_cm = x_pixels / pixels_per_cm
                    y_cm = y_pixels / pixels_per_cm

                    print(
                        f"ID 2 Position: X={x_cm:.2f} cm, "
                        f"Y={y_cm:.2f} cm"
                    )

                    # Draw coordinate axes
                    cv2.arrowedLine(
                        frame,
                        tuple(p0.astype(int)),
                        tuple(p1.astype(int)),
                        (255, 0, 0),
                        2
                    )

        cv2.imshow("aruco", frame)
        cv2.waitKey(1)

except KeyboardInterrupt:
    print("Stopping camera...")

finally:
    cam.release()
    cv2.destroyAllWindows()
