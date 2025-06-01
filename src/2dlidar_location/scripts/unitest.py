import math
import random


# ====== 模拟版 read_target_angle 函数 ======
def read_target_angle(angle):
    """
    模拟读取目标角度的距离值。
    距离=基础值+角度相关变化+随机噪声
    """
    base_distance = 100
    distance = base_distance + (angle * 0.5) + random.uniform(-2, 2)  # 加一点随机波动
    return distance


# ====== 要测试的 record_current_location 函数 ======
def record_current_location(target_angle):
    """
    更新当前位置，动态左右扩展直到找到满足条件的距离
    加入最大扩展角度限制
    """
    global last_loc, current_loc, premited_distance, angle_threshold, max_expand_angle
    distance = []

    for idx, angle in enumerate(target_angle):
        temp = read_target_angle(angle)
        minus = abs(temp - last_loc[idx])

        if minus <= premited_distance:
            # 直接记录
            distance.append(temp)
        else:
            # 超过阈值，需要左右扩展
            offset = 1  # 初始偏移倍数
            found = False
            while not found:
                expand_angle = offset * angle_threshold
                if expand_angle > max_expand_angle:
                    print(f"Warning: Angle {angle} 扩展超出最大限制，使用初始值")
                    distance.append(temp)  # 使用初始 temp
                    break

                # 向左偏移
                temp_left = read_target_angle(angle - expand_angle)
                minus_left = abs(
                    temp_left * math.cos(math.radians(expand_angle)) - last_loc[idx]
                )

                # 向右偏移
                temp_right = read_target_angle(angle + expand_angle)
                minus_right = abs(
                    temp_right * math.cos(math.radians(expand_angle)) - last_loc[idx]
                )

                # 判断左右是否符合条件
                if minus_left <= premited_distance:
                    distance.append(temp_left)
                    found = True
                elif minus_right <= premited_distance:
                    distance.append(temp_right)
                    found = True
                else:
                    offset += 1  # 继续扩展

    # 更新全局变量 current_loc
    current_loc = distance


# ====== 全局变量初始化 ======
last_loc = [100.0, 120.0, 145.0]  # 上次记录的位置
current_loc = []  # 当前记录
premited_distance = 2.0  # 允许最大偏差
angle_threshold = 5  # 每次扩展5°
max_expand_angle = 30  # 最多扩展到30°

# ====== 设定测试角度 ======
target_angle = [0, 45, 90]

# ====== 开始测试 ======
if __name__ == "__main__":
    print("初始 last_loc:", last_loc)
    print("开始采集新的位置数据...")

    record_current_location(target_angle)

    print("采集完成！")
    print("更新后的 current_loc:", current_loc)
