import cv2
import numpy as np
import time 
import os.path as osp
import sys
import struct
import math



def pack_point(point):
    """锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷为2锟街节ｏ拷x锟斤拷y锟斤拷1锟街节ｏ拷"""
    x, y = point
    return struct.pack('HH', int(x), int(y))

# 摄像头标定参数（示例数值，需替换）
camera_matrix = np.array([[800, 0, 320],
                          [0, 800, 240],
                          [0, 0, 1]], dtype=np.float32)
dist_coeffs = np.array([-0.3, 0.1, 0, 0], dtype=np.float32)

# 打开摄像头
cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 30)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))  # 提升 USB 传输效率


prev_time = time.time()
fps = 0

N = 500                 # 圆周总采样点数
step_per_frame = 1      # 每帧描几个点，可调
frame_count = 0  

while True:
    ret, frame = cap.read()
    if not ret:
        break
    
    current_time = time.time()
    fps = 1.0 / (current_time - prev_time)
    prev_time = current_time

    # Step 1: 去畸变
    #undistorted = cv2.undistort(frame, camera_matrix, dist_coeffs)

    # Step 2: 灰度 + 高斯滤波
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)

    # Step 3: 边缘检测
    edges = cv2.Canny(blurred, 50, 120)
# 定义膨胀操作的核
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        # 对边缘检测后的图像进行膨胀操作
    dilated_img = cv2.dilate(edges, kernel, iterations=1)
    #cv2.imshow("Dilated Image", dilated_img)
    # Step 4: 查找轮廓
    contours, _ = cv2.findContours(dilated_img, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    # Step 5: 筛选最大面积闭合四边形
    max_area = 0
    best_rect = None
    best_approx = None

    for cnt in contours:
        perimeter = cv2.arcLength(cnt, True)
        approx = cv2.approxPolyDP(cnt, 0.02 * perimeter, True)
 
        if len(approx) == 4 and cv2.isContourConvex(approx):
            area = cv2.contourArea(approx)
            if area > max_area:
                max_area = area
                best_rect = approx.reshape(4, 2)
                best_approx = approx

    if best_rect is not None:
        # Step 6: 四点排序
        pts = best_rect
        rect = np.zeros((4, 2), dtype="float32") 
        s = pts.sum(axis=1)
        rect[0] = pts[np.argmin(s)]
        rect[2] = pts[np.argmax(s)]
        diff = np.diff(pts, axis=1)
        rect[1] = pts[np.argmin(diff)]
        rect[3] = pts[np.argmax(diff)]

        # 绘制轮廓和角点
        cv2.drawContours(frame, [best_approx], -1, (0, 255, 0), 2)
        for i, pt in enumerate(rect):
            cv2.circle(frame, tuple(pt.astype(int)), 6, (255, 0, 0), -1)
            cv2.putText(frame, f"P{i}", tuple(pt.astype(int) + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

                # Step 7: 计算对角线交点
        def line_intersection(p1, p2, p3, p4):
            A = np.array([[p2[0] - p1[0], p3[0] - p4[0]],
                          [p2[1] - p1[1], p3[1] - p4[1]]], dtype=float)
            b = np.array([p3[0] - p1[0], p3[1] - p1[1]], dtype=float)

            if abs(np.linalg.det(A)) < 1e-6:  # 判断A是否接近奇异
                # 用四个角点的平均值作为中心点
                return (p1 + p2 + p3 + p4) / 4.0

            t = np.linalg.solve(A, b)
            return p1 + t[0] * (p2 - p1)

        intersection = line_intersection(rect[0], rect[2], rect[1], rect[3])
        x, y, w, h = cv2.boundingRect(rect.astype(np.int32))
        bounding_area = w * h//1000
        print("外接矩形面积:", bounding_area)
        cv2.circle(frame, tuple(intersection.astype(int)), 8, (0, 0, 255), -1)
        cv2.putText(frame, "Center", tuple(intersection.astype(int) + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        cv2.putText(frame, f"FPS: {fps:.2f}", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

        #cv2.polylines(frame, [rect.astype(int)], True, (255,0,0), 2)
        #print(f"FPS: {fps:.2f}")
        #print("四个角点坐标（顺时针）：", rect.astype(int))
        #print("对角线交点坐标：", intersection.astype(int))
        # Step 8: 透视变换矫正图像

        # Step 8: 透视矫正为标准 A4 比例

        # A4纸比例：长边29.7cm，短边21cm，按像素缩放为 210×297 或其他分辨率
        output_width = 297
        output_height = 210 

        # 注意：你之前已将 rect 排序为 [左上, 右上, 右下, 左下] 顺时针
        src_pts = rect.astype(np.float32)

        # 目标标准矩形顶点（同样顺时针：左上、右上、右下、左下）
        dst_pts = np.array([
            [0, 0],
            [output_width - 1, 0],
            [output_width - 1, output_height - 1],
            [0, output_height - 1]
        ], dtype="float32")

        # 获取透视变换矩阵
        M = cv2.getPerspectiveTransform(src_pts, dst_pts)

        # 应用透视变换
        warped = cv2.warpPerspective(frame, M, (output_width, output_height))

        # Step 9: 在矫正图上绘制圆

        # 计算每厘米的像素数
        px_per_cm_x = output_width / 21.0
        px_per_cm_y = output_height / 29.7

        # 计算图像中心点（即对角线交点）
        center_x = output_width // 2
        center_y = output_height // 2

        # 6cm 半径 → 像素，取平均缩放更稳定
        radius_px = int((px_per_cm_x + px_per_cm_y) / 2 * 6)

        # 画红色圆圈（BGR格式）
        cv2.circle(warped, (center_x, center_y), radius_px, (0, 0, 255), 2)
        
        # Step 10: 逆变换，将圆从 A4 标准图像还原回原图中

        # 1. 获取逆透视变换矩阵
        M_inv = cv2.getPerspectiveTransform(dst_pts, src_pts)

        # 2. 将画完圆的矫正图像透视变换回原图坐标
        # 注意：输出尺寸应为原始帧的大小（frame.shape[1], frame.shape[0]）
        warped_back = cv2.warpPerspective(warped, M_inv, (frame.shape[1], frame.shape[0]))

        # 3. 创建掩码：只保留非黑色（即圆）部分，避免覆盖原图背景
        mask = cv2.cvtColor(warped_back, cv2.COLOR_BGR2GRAY)
        _, mask_bin = cv2.threshold(mask, 10, 255, cv2.THRESH_BINARY)

        # 将圆反映射回拍摄图像上（图像融合）
        frame[mask_bin > 0] = warped_back[mask_bin > 0]

        
        # 显示矫正后的图像
        cv2.imshow("Warped A4 Rectified", warped)

         ### === 整合：帧同步圆点输出 ===

        # Step 11: 每帧输出圆上的一个（或多个）透视点
        # 说明：为降低运算量，重用已算的参数（如 center_x, center_y, radius_px, M_inv）

        circle_points = []
        for i in range(N):
            theta = 2 * math.pi * i / N - math.pi / 2  # 从顶部开始逆时针
            x = center_x + radius_px * math.cos(theta)
            y = center_y + radius_px * math.sin(theta)
            circle_points.append([[x, y]])
        circle_points = np.array(circle_points, dtype=np.float32)

        # 透视映射圆上的点回原图
        transformed_points = cv2.perspectiveTransform(circle_points, M_inv)

        # 当前帧应输出的点索引
        current_index = (frame_count * step_per_frame) % N
        laser_point = transformed_points[current_index][0]

        # 显示或发送当前点（如用于激光控制）
        # 在原图上画当前激光点（绿色小圆）
        cv2.circle(frame, (int(laser_point[0]), int(laser_point[1])), 5, (0, 255, 0), -1)

        print("当前帧激光点：({:.2f}, {:.2f}) -> 第 {} 个点".format(laser_point[0], laser_point[1], current_index))

        # 若你要发送数据，可在此调用串口函数：
        # send_center_via_uart(ser, laser_point)

        frame_count += 1  # 帧序号更新

        ### === 结束 ===

    # 显示处理结果
    cv2.imshow("Detected Frame", frame)
    #cv2.imshow("Blurred", blurred)
    cv2.imshow("Edges", edges)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
