import cv2
import numpy as np
import math

lower_hsv = (15, 100, 50)  # 黄色下界
upper_hsv = (35, 255, 255)  # 黄色上界


def img_preprocess(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, lower_hsv, upper_hsv)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    output_img = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return output_img


def fit_line(points):
    if len(points) < 2:
        return None
    pts = np.array(points, dtype=np.int32)
    vx, vy, x0, y0 = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01)
    return vx.item(), vy.item(), x0.item(), y0.item()


def get_lane_lines(binary_img, orig_img):
    img_copy = orig_img.copy()
    height, width = binary_img.shape

    contours = cv2.findContours(binary_img, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[
        -2
    ]
    if not contours:
        return None, img_copy

    largest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(largest) < 1000:
        return None, img_copy

    left_points = []
    right_points = []

    for point in largest:
        x, y = point[0]
        if x < width // 2:
            left_points.append((x, y))
        else:
            right_points.append((x, y))

    left_line = fit_line(left_points)
    right_line = fit_line(right_points)

    if left_line and right_line:
        y_base = height - 1

        # 分别解包
        lvx, lvy, lx0, ly0 = left_line
        rvx, rvy, rx0, ry0 = right_line

        lx = int((y_base - ly0) * (lvx / lvy) + lx0)
        rx = int((y_base - ry0) * (rvx / rvy) + rx0)
        cx = (lx + rx) // 2

        for vx, vy, x0, y0, color in [
            (lvx, lvy, lx0, ly0, (255, 0, 0)),
            (rvx, rvy, rx0, ry0, (0, 0, 255)),
        ]:
            pt1 = (int(x0 - vx * 1000), int(y0 - vy * 1000))
            pt2 = (int(x0 + vx * 1000), int(y0 + vy * 1000))
            cv2.line(img_copy, pt1, pt2, color, 2)

        cv2.circle(img_copy, (cx, y_base), 5, (0, 255, 0), -1)
        cv2.line(img_copy, (cx, y_base), (width // 2, y_base), (0, 255, 255), 2)

        dx = cx - width // 2
        focal_length = width / 2
        angle = math.degrees(math.atan2(dx, focal_length))
        return angle, img_copy

    return None, img_copy


def main():
    img = cv2.imread("src/vision4horse/scripts/1111.jpeg")
    if img is not None:
        processed_img = img_preprocess(img)
        angle, result_img = get_lane_lines(processed_img, img)
        if angle is not None:
            print(f"Track offset angle: {angle:.2f} degrees")
        else:
            print("Could not detect track lines.")
        cv2.imshow("Track Detection", result_img)
        cv2.waitKey(0)
        cv2.destroyAllWindows()
    else:
        print("Failed to load image.")


if __name__ == "__main__":
    main()
