import cv2
import numpy as np

count_threshold = 0.2
# 读取图片
roi = cv2.imread('/home/hust-robocon/Robocon/HUST_R3_ROS2/granary_6.png')


# 转换为HSV
hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

# 红色掩码
red_mask1 = cv2.inRange(hsv, (0, 43, 46), (10, 255, 255))
red_mask2 = cv2.inRange(hsv, (156, 43, 46), (180, 255, 255))
red_mask = cv2.bitwise_or(red_mask1, red_mask2)
# cv2.imshow('red_mask', red_mask)
# cv2.waitKey(0)

# 蓝色掩码
blue_mask = cv2.inRange(hsv, (100, 43, 46), (124, 255, 255))

# 紫色掩码
purple_mask = cv2.inRange(hsv, (125, 43, 46), (155, 255, 255))

# 判断球的颜色
pixel_count = roi.shape[0] * roi.shape[1]
purple_count = cv2.countNonZero(purple_mask) / pixel_count
blue_count = cv2.countNonZero(blue_mask) / pixel_count
red_count = cv2.countNonZero(red_mask) / pixel_count

print(purple_count, blue_count, red_count)


if blue_count > count_threshold:
    ball_color = 1
elif red_count > count_threshold:
    ball_color = 2
else:
    ball_color = 0