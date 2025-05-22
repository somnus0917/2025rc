import numpy as np
import math
import matplotlib.pyplot as plt # 导入matplotlib

# calculate_angle_between_vectors 函数 (与之前相同)
def calculate_angle_between_vectors(v1, v2):
    """Calculates the angle in degrees between two vectors v1 and v2."""
    dot_product = np.dot(v1, v2)
    norm_v1 = np.linalg.norm(v1)
    norm_v2 = np.linalg.norm(v2)
    if norm_v1 == 0 or norm_v2 == 0:
        return 0
    cos_theta = np.clip(dot_product / (norm_v1 * norm_v2), -1.0, 1.0)
    angle_rad = np.arccos(cos_theta)
    return np.degrees(angle_rad)

# detect_corners_from_scan 函数 (与之前相同)
def detect_corners_from_scan_improved(scan_data,
                                    window_size=10,
                                    angle_threshold_min=80,
                                    angle_threshold_max=100,
                                    min_dist_between_points=0.05,
                                    wall_dist_threshold=0.2,
                                    min_separation_dist=0.5,
                                    # 新增参数
                                    consistency_check_range=3,
                                    max_distance_variation=0.15,
                                    min_consistent_points=4,
                                    max_reasonable_distance=3.5):
    
    ranges_np = np.array(scan_data['ranges'])
    angle_min = scan_data['angle_min']
    angle_increment = scan_data['angle_increment']
    range_min_sensor = scan_data['range_min']
    range_max_sensor = scan_data['range_max']
    num_scan_points = len(ranges_np)
    
    # 转换为笛卡尔坐标（保持原有代码）
    cartesian_points = [None] * num_scan_points
    for i in range(num_scan_points):
        r = ranges_np[i]
        if np.isfinite(r) and r > range_min_sensor and r < range_max_sensor:
            current_angle = angle_min + i * angle_increment
            x = r * np.cos(current_angle)
            y = r * np.sin(current_angle)
            cartesian_points[i] = np.array([x, y])
    
    corners_info = []
    
    for i in range(window_size, num_scan_points - window_size):
        p_curr_idx = i
        p_prev_idx = i - window_size
        p_next_idx = i + window_size
        
        p_curr_cart = cartesian_points[p_curr_idx]
        p_prev_cart = cartesian_points[p_prev_idx]
        p_next_cart = cartesian_points[p_next_idx]
        r_curr = ranges_np[p_curr_idx]
        
        if p_curr_cart is None or p_prev_cart is None or p_next_cart is None:
            continue
            
        if r_curr < wall_dist_threshold:
            continue
        
        # **新增过滤条件1：距离合理性检查**
        if r_curr > max_reasonable_distance:
            continue
            
        if np.linalg.norm(p_curr_cart - p_prev_cart) < min_dist_between_points or \
           np.linalg.norm(p_next_cart - p_curr_cart) < min_dist_between_points:
            continue
        
        # **新增过滤条件2：邻近点一致性检查**
        consistent_readings = 0
        for j in range(-consistency_check_range, consistency_check_range + 1):
            check_idx = i + j
            if (0 <= check_idx < num_scan_points and 
                np.isfinite(ranges_np[check_idx]) and
                abs(ranges_np[check_idx] - r_curr) < max_distance_variation):
                consistent_readings += 1
        
        if consistent_readings < min_consistent_points:
            continue
        
        # **新增过滤条件3：局部平滑度检查**
        local_gradient = []
        for j in range(-2, 3):
            if 0 <= i + j < num_scan_points and np.isfinite(ranges_np[i + j]):
                local_gradient.append(ranges_np[i + j])
        
        if len(local_gradient) >= 3:
            gradient_variation = np.std(local_gradient)
            if gradient_variation > 0.3:  # 如果局部变化太大，可能是噪声
                continue
        
        vec1 = p_curr_cart - p_prev_cart
        vec2 = p_next_cart - p_curr_cart
        
        if np.linalg.norm(vec1) < 1e-6 or np.linalg.norm(vec2) < 1e-6:
            continue
        
        turning_angle = calculate_angle_between_vectors(vec1, vec2)
        
        if angle_threshold_min <= turning_angle <= angle_threshold_max:
            cross_product_z = vec1[0] * vec2[1] - vec1[1] * vec2[0]
            if cross_product_z > 0:
                # **新增过滤条件4：向量长度合理性检查**
                vec1_length = np.linalg.norm(vec1)
                vec2_length = np.linalg.norm(vec2)
                length_ratio = max(vec1_length, vec2_length) / min(vec1_length, vec2_length)
                
                if length_ratio > 3.0:  # 如果两个向量长度差异太大，可能不是真正的角落
                    continue
                
                internal_angle_approx = 180.0 - turning_angle
                corners_info.append({
                    'original_index': p_curr_idx,
                    'x': p_curr_cart[0],
                    'y': p_curr_cart[1],
                    'range_at_corner': r_curr,
                    'turning_angle_deg': turning_angle,
                    'approx_internal_angle_deg': internal_angle_approx,
                    'prev_point_index': p_prev_idx,
                    'next_point_index': p_next_idx,
                    'consistency_score': consistent_readings,  # 新增评分
                    'vector_length_ratio': length_ratio,       # 新增评分
                })
    
    if not corners_info:
        return []
    
    # 保持原有的分离距离过滤逻辑
    corners_info.sort(key=lambda c: c['original_index'])
    filtered_corners = []
    
    if corners_info:
        last_accepted_corner = corners_info[0]
        filtered_corners.append(last_accepted_corner)
        
        for i in range(1, len(corners_info)):
            current_potential_corner = corners_info[i]
            dist_to_last_accepted = np.sqrt(
                (current_potential_corner['x'] - last_accepted_corner['x'])**2 +
                (current_potential_corner['y'] - last_accepted_corner['y'])**2
            )
            
            if dist_to_last_accepted > min_separation_dist:
                filtered_corners.append(current_potential_corner)
                last_accepted_corner = current_potential_corner
            else:
                # **改进的选择逻辑：综合考虑多个因素**
                current_score = (
                    abs(current_potential_corner['approx_internal_angle_deg'] - 90.0) * (-1) +  # 角度越接近90度越好
                    current_potential_corner['consistency_score'] * 2 +                        # 一致性得分
                    current_potential_corner['vector_length_ratio'] * (-1)                     # 长度比越小越好
                )
                
                last_score = (
                    abs(last_accepted_corner['approx_internal_angle_deg'] - 90.0) * (-1) +
                    last_accepted_corner['consistency_score'] * 2 +
                    last_accepted_corner['vector_length_ratio'] * (-1)
                )
                
                if current_score > last_score:
                    filtered_corners[-1] = current_potential_corner
                    last_accepted_corner = current_potential_corner
    
    return filtered_corners
def additional_corner_filtering(corners_list, scan_data):
    """
    对检测到的角落进行额外的过滤
    """
    if not corners_list:
        return []
    
    filtered_corners = []
    ranges_np = np.array(scan_data['ranges'])
    
    for corner in corners_list:
        # 过滤条件1：检查角落周围的扫描质量
        idx = corner['original_index']
        valid_nearby_points = 0
        
        for j in range(-5, 6):  # 检查前后5个点
            check_idx = idx + j
            if (0 <= check_idx < len(ranges_np) and 
                np.isfinite(ranges_np[check_idx]) and
                ranges_np[check_idx] > 0.1):
                valid_nearby_points += 1
        
        if valid_nearby_points < 8:  # 至少需要8个有效点
            print(f"过滤角落 {corner['original_index']}: 周围有效点不足")
            continue
        
        # 过滤条件2：检查是否在合理的室内环境范围内
        distance = corner['range_at_corner']
        if distance < 0.3 or distance > 4.0:  # 室内环境的合理距离范围
            print(f"过滤角落 {corner['original_index']}: 距离不合理 ({distance:.2f}m)")
            continue
        
        # 过滤条件3：检查角度是否足够接近90度
        internal_angle = corner['approx_internal_angle_deg']
        if abs(internal_angle - 90.0) > 5.0:  # 允许5度误差
            print(f"过滤角落 {corner['original_index']}: 角度偏差过大 ({internal_angle:.1f}°)")
            continue
        
        # 过滤条件4：检查是否与其他角落形成合理的几何关系
        geometry_valid = True
        for other_corner in filtered_corners:
            distance_between = np.sqrt(
                (corner['x'] - other_corner['x'])**2 + 
                (corner['y'] - other_corner['y'])**2
            )
            
            # 角落之间距离不能太近也不能太远
            if distance_between < 0.8 or distance_between > 6.0:
                geometry_valid = False
                break
        
        if not geometry_valid:
            print(f"过滤角落 {corner['original_index']}: 几何关系不合理")
            continue
        
        # 通过所有过滤条件
        filtered_corners.append(corner)
    
    return filtered_corners

# --- 新增的可视化函数 ---
def visualize_scan_and_corners(scan_data, detected_corners_list):
    """
    使用 Matplotlib 可视化LIDAR扫描数据和检测到的角落。
    """
    ranges_vis = np.array(scan_data['ranges'])
    angle_min_vis = scan_data['angle_min']
    angle_increment_vis = scan_data['angle_increment']
    
    # 转换所有有效的扫描点为笛卡尔坐标用于绘图
    scan_points_x = []
    scan_points_y = []
    for i, r_val in enumerate(ranges_vis):
        # 使用传感器的 range_min 和 range_max 作为基础的有效性判断
        if np.isfinite(r_val) and r_val > scan_data['range_min'] and r_val < scan_data['range_max']:
            current_angle = angle_min_vis + i * angle_increment_vis
            x_coord = r_val * np.cos(current_angle)
            y_coord = r_val * np.sin(current_angle)
            scan_points_x.append(x_coord)
            scan_points_y.append(y_coord)

    # 提取检测到的角落的坐标
    corner_points_x = [c['x'] for c in detected_corners_list]
    corner_points_y = [c['y'] for c in detected_corners_list]

    plt.figure(figsize=(12, 12)) # 设置图像大小
    
    # 绘制所有扫描点
    plt.scatter(scan_points_x, scan_points_y, s=5, c='blue', label='扫描点 (Scan Points)')
    
    # 绘制检测到的角落
    if corner_points_x: # 只有在检测到角落时才绘制
        plt.scatter(corner_points_x, corner_points_y, s=80, c='red', marker='X', label='检测到的角落 (Detected Corners)')
    
    # 绘制机器人（LIDAR）的位置
    plt.scatter(0, 0, s=100, c='green', marker='P', label='机器人/LIDAR (Robot/LIDAR)')
    
    # 为每个检测到的角落添加编号文本
    for idx, corner in enumerate(detected_corners_list):
        plt.text(corner['x'] + 0.1, corner['y'] + 0.1, str(idx+1), color="magenta", fontsize=10)


    plt.xlabel("X 坐标 (米)")
    plt.ylabel("Y 坐标 (米)")
    plt.title("LIDAR扫描数据及检测到的角落")
    plt.legend() # 显示图例
    plt.grid(True) # 显示网格
    plt.axis('equal') # 保持X,Y轴等比例，避免图像变形
    plt.show() # 显示图像



# --- 示例数据 (使用你之前提供的数据结构) ---
scan_data_from_prompt = {
    "header": {
        "seq": 2288,
        "stamp": {"secs": 1747834045, "nsecs": 895333573},
        "frame_id": "laser"
    },
    "angle_min": -3.1415927410125732,
    "angle_max": 3.1415927410125732,
    "angle_increment": 0.011899972334504128,
    "time_increment": 0.0,
    "scan_time": 0.0,
    "range_min": 0.0,
    "range_max": 100.0,
    "ranges": [ # 请确保这里是你完整的 ranges 列表
        math.inf, 0.8169999718666077, 0.8180000185966492, 0.8209999799728394, 0.8209999799728394, 
        0.8180000185966492, 0.8180000185966492, 0.8220000267028809, 0.8240000009536743, 
        0.824999988079071, 0.8230000138282776, 0.824999988079071, 0.828000009059906, 
        0.8339999914169312, 0.8360000252723694, 0.8370000123977661, 0.8379999995231628, 
        0.8389999866485596, 0.8460000157356262, 0.8479999899864197, 0.8489999771118164, 
        0.8510000109672546, 0.8539999723434448, 0.8619999885559082, 0.8610000014305115, 
        0.8619999885559082, 0.8690000176429749, 0.8690000176429749, 0.8740000128746033, 
        0.8809999823570251, 0.8859999775886536, 0.8870000243186951, 0.890999972820282, 
        0.8980000019073486, 0.9010000228881836, 0.906000018119812, 0.9129999876022339, 
        0.9190000295639038, 0.9240000247955322, 0.9290000200271606, 0.9359999895095825, 
        0.9369999766349792, 0.9520000219345093, 0.9559999704360962, 0.9599999785423279, 
        0.9649999737739563, 0.9789999723434448, 0.9789999723434448, 0.9959999918937683, 
        1.0, 1.003000020980835, 1.0119999647140503, 1.0230000019073486, 1.0329999923706055, 
        1.0399999618530273, 1.0520000457763672, 1.065000057220459, 1.0729999542236328, 
        1.0839999914169312, 1.097000002861023, 1.1009999513626099, 1.1200000047683716, 
        1.1360000371932983, 1.1490000486373901, 1.1619999408721924, 1.1710000038146973, 
        1.1920000314712524, 1.2020000219345093, 1.215999960899353, 1.2319999933242798, 
        1.253000020980835, 1.2519999742507935, 1.2419999837875366, 1.2319999933242798, 
        1.2170000076293945, 1.2079999446868896, 1.1950000524520874, 1.187000036239624, 
        1.1749999523162842, 1.1660000085830688, 1.1540000438690186, 1.1480000019073486, 
        1.1399999856948853, 1.128000020980835, 1.11899995803833, 1.1089999675750732, 
        math.inf, 1.0980000495910645, 1.0889999866485596, 1.0759999752044678, 
        1.0700000524520874, 1.062999963760376, 1.0570000410079956, 1.0499999523162842, 
        1.0490000247955322, 1.0429999828338623, 1.0299999713897705, 1.0290000438690186, 
        1.027999997138977, 1.0210000276565552, 1.0130000114440918, 1.00600004196167, 
        1.003999948501587, 1.00600004196167, 0.9980000257492065, 0.9950000047683716, 
        0.9940000176429749, 0.9829999804496765, 0.9810000061988831, 0.9789999723434448, 
        0.9810000061988831, 0.9789999723434448, 0.9760000109672546, 0.9679999947547913, 
        0.9629999995231628, 0.9610000252723694, 0.9599999785423279, 0.9559999704360962, 
        0.9549999833106995, 0.953000009059906, 0.9539999961853027, 0.9509999752044678, 
        0.949999988079071, 0.949999988079071, 0.953000009059906, 0.9449999928474426, 
        0.9520000219345093, 0.953000009059906, 0.949999988079071, 0.9449999928474426, 
        0.9490000009536743, 0.9399999976158142, 0.9459999799728394, 0.9430000185966492, 
        0.9430000185966492, 0.9449999928474426, 0.9449999928474426, 0.9470000267028809, 
        0.949999988079071, 0.9490000009536743, 0.9509999752044678, 0.9509999752044678, 
        0.9509999752044678, 0.953000009059906, 0.9559999704360962, 0.9549999833106995, 
        0.9610000252723694, 0.9610000252723694, 0.9629999995231628, 0.9620000123977661, 
        0.9639999866485596, 0.9679999947547913, 0.9739999771118164, 0.9750000238418579, 
        0.9750000238418579, 0.9800000190734863, 0.9819999933242798, 0.984000027179718, 
        0.9900000095367432, 0.9909999966621399, 1.0, 1.0, 1.00600004196167, 
        1.0110000371932983, 1.0190000534057617, 1.0260000228881836, 1.0260000228881836, 
        1.0360000133514404, 1.0449999570846558, 1.0499999523162842, 1.0520000457763672, 
        1.0640000104904175, 1.0709999799728394, 1.0800000429153442, 1.0809999704360962, 
        1.093000054359436, 1.0980000495910645, 1.1059999465942383, 1.1169999837875366, 
        0.6729999780654907, 0.6539999842643738, 0.6430000066757202, 0.6380000114440918, 
        0.6320000290870667, 0.6309999823570251, 0.625, 0.621999979019165, 
        0.6200000047683716, 0.6119999885559082, 0.6069999933242798, 0.6050000190734863, 
        0.6029999852180481, 0.5989999771118164, 0.5899999737739563, 0.5849999785423279, 
        0.5809999704360962, 0.5860000252723694, 0.5809999704360962, 0.578000009059906, 
        0.5759999752044678, 0.5720000267028809, 0.5669999718666077, 0.5640000104904175, 
        0.5630000233650208, 0.5619999766349792, 0.5609999895095825, 0.5590000152587891, 
        0.5519999861717224, 0.550000011920929, 0.546999990940094, 0.5460000038146973, 
        0.5400000214576721, 0.5440000295639038, 0.5379999876022339, 0.5370000004768372, 
        0.5379999876022339, 0.5370000004768372, 0.5350000262260437, 0.5350000262260437, 
        0.5329999923706055, 0.5350000262260437, 0.5329999923706055, 0.5339999794960022, 
        0.5379999876022339, 0.5339999794960022, 0.5410000085830688, 0.5709999799728394, 
        0.6539999842643738, 0.7099999785423279, 0.777999997138977, 2.4010000228881836, 
        2.4649999141693115, 2.5280001163482666, 2.6019999980926514, 2.690999984741211, 
        2.7769999504089355, 2.874000072479248, 2.9660000801086426, 3.0759999752044678, 
        3.180999994277954, 0.7149999737739563, 0.7129999995231628, 0.7210000157356262, 
        3.7869999408721924, 3.936000108718872, 2.9189999103546143, 2.8910000324249268, 
        2.878000020980835, 2.874000072479248, 2.888000011444092, 1.0230000019073486, 
        1.0460000038146973, 1.0449999570846558, 10.434000015258789, 10.954000473022461, 
        3.128000020980835, 3.1070001125335693, 8.937999725341797, 8.937000274658203, 
        8.973999977111816, 4.434999942779541, 10.442000389099121, 4.2179999351501465, 
        4.242000102996826, 2.559000015258789, 2.5510001182556152, 4.3460001945495605, 
        3.013000011444092, 3.005000114440918, 4.814000129699707, 4.638000011444092, 
        4.307000160217285, 4.072999954223633, 4.0279998779296875, 4.677000045776367, 
        0.5600000023841858, 0.5730000138282776, 0.5410000085830688, 0.5339999794960022, 
        0.5450000166893005, 0.5320000052452087, math.inf, 5.433000087738037, 
        5.446000099182129, math.inf, 4.396999835968018, math.inf, 3.453000068664551, 
        5.39900016784668, 0.8709999918937683, 1.090000033378601, 2.7799999713897705, 
        0.8740000128746033, 2.872999906539917, 3.3299999237060547, 3.2230000495910645, 
        0.5989999771118164, 0.6489999890327454, 0.8230000138282776, 0.8230000138282776, 
        0.8270000219345093, 0.8389999866485596, 0.8529999852180481, 2.8239998817443848, 
        0.8050000071525574, 0.7870000004768372, 0.7760000228881836, 0.8149999976158142, 
        0.8100000023841858, 0.8349999785423279, 0.890999972820282, 0.8820000290870667, 
        0.8759999871253967, 0.8650000095367432, 0.8650000095367432, 0.8600000143051147, 
        0.843999981880188, 0.843999981880188, 0.8410000205039978, 0.8360000252723694, 
        0.8220000267028809, 0.8190000057220459, 0.8130000233650208, 0.8119999766349792, 
        0.8109999895095825, 0.8180000185966492, 0.8209999799728394, 0.8479999899864197, 
        0.5419999957084656, 0.49300000071525574, 0.49799999594688416, 0.4869999885559082, 
        0.47999998927116394, 0.4749999940395355, 0.46700000762939453, 0.4659999907016754, 
        0.46700000762939453, 0.46799999475479126, 0.4690000116825104, 0.4690000116825104, 
        0.4790000021457672, 0.4819999933242798, 0.4869999885559082, 0.49000000953674316, 
        0.503000020980835, 0.5220000147819519, 2.4749999046325684, 2.428999900817871, 
        0.7720000147819519, 0.7519999742507935, 0.7450000047683716, 0.75, 
        0.7599999904632568, 0.921999990940094, 0.9089999794960022, 0.9110000133514404, 
        0.9290000200271606, 2.299999952316284, 2.2730000019073486, 2.240999937057495, 
        2.256999969482422, 0.7680000066757202, 0.746999979019165, 0.7450000047683716, 
        0.7540000081062317, 0.8059999942779541, 0.8700000047683716, 0.8769999742507935, 
        1.8040000200271606, 1.8209999799728394, 2.299999952316284, 2.2899999618530273, 
        1.2430000305175781, 1.2519999742507935, 1.2580000162124634, 2.305999994277954, 
        2.3350000381469727, 2.3510000705718994, 2.3399999141693115, 2.3389999866485596, 
        2.367000102996826, 2.365000009536743, 2.3949999809265137, 2.4119999408721924, 
        1.5210000276565552, 1.5399999618530273, 2.4670000076293945, 2.4070000648498535, 
        2.4779999256134033, 2.51200008392334, 2.563999891281128, 2.562999963760376, 
        2.5859999656677246, 2.578000068664551, 2.611999988555908, 2.621999979019165, 
        2.617000102996826, 2.6080000400543213, 2.6110000610351562, 2.6510000228881836, 
        2.634000062942505, 2.680999994277954, 2.739000082015991, 2.691999912261963, 
        2.750999927520752, 2.759999990463257, 2.740999937057495, 2.8410000801086426, 
        2.7829999923706055, 2.75, 2.765000104904175, 2.6730000972747803, 
        2.6740000247955322, 2.7070000171661377, 2.7139999866485596, 2.7079999446868896, 
        2.74399995803833, 2.86899995803833, 2.816999912261963, 2.9549999237060547, 
        2.88700008392334, 2.796999931335449, 2.7209999561309814, 2.628000020980835, 
        2.5339999198913574, 2.4579999446868896, 2.372999906539917, 2.305999994277954, 
        2.239000082015991, 2.171999931335449, 2.109999895095825, 2.059000015258789, 
        2.006999969482422, 1.9539999961853027, 1.906000018119812, 1.8619999885559082, 
        1.8179999589920044, 1.7699999809265137, 1.7269999980926514, 1.6950000524520874, 
        1.6579999923706055, 1.6260000467300415, 1.5950000286102295, 1.565999984741211, 
        1.534999966621399, 1.50600004196167, 1.4780000448226929, 1.4470000267028809, 
        1.4249999523162842, 1.4010000228881836, 1.38100004196167, 1.3550000190734863, 
        1.3359999656677246, 1.3070000410079956, 1.284999966621399, 1.2680000066757202, 
        1.25, 1.2300000190734863, 1.2139999866485596, 1.1979999542236328, 
        1.184000015258789, 1.1690000295639038, 1.156999945640564, 1.1449999809265137, 
        1.1319999694824219, 1.11899995803833, 1.1130000352859497, 1.100000023841858, 
        1.090999960899353, 1.0779999494552612, 1.069000005722046, 1.0570000410079956, 
        1.0470000505447388, 1.034999966621399, 1.0290000438690186, 1.0190000534057617, 
        1.0019999742507935, 0.9890000224113464, 0.9800000190734863, 0.9739999771118164, 
        0.9670000076293945, 0.9570000171661377, 0.9520000219345093, 0.9470000267028809, 
        0.9380000233650208, 0.9300000071525574, 0.925000011920929, 0.9160000085830688, 
        0.9110000133514404, 0.9070000052452087, 0.9039999842643738, 0.8980000019073486, 
        0.890999972820282, 0.8870000243186951, 0.8820000290870667, 0.8759999871253967, 
        0.871999979019165, 0.871999979019165, 0.8650000095367432, 0.8659999966621399, 
        0.859000027179718, 0.8500000238418579, 0.8519999980926514, 0.8489999771118164, 
        0.8460000157356262, 0.8429999947547913, 0.8389999866485596, 0.843999981880188, 
        0.8379999995231628, 0.8379999995231628, 0.8370000123977661, 0.8360000252723694, 
        0.8349999785423279, 0.8349999785423279, 0.8240000009536743, 0.828000009059906, 
        0.8230000138282776, 0.8230000138282776, 0.8209999799728394, 0.8199999928474426, 
        0.8209999799728394, 0.8209999799728394, 0.8169999718666077, 0.8220000267028809, 
        0.8209999799728394, 0.8199999928474426, 0.8190000057220459, math.inf
    ],
    "intensities": [0.0] * 529 # 假设与ranges等长，且内容不影响此处的角落检测
}

# --- 可调参数 ---
WINDOW = 25
ANGLE_THRESH_MIN = 87
ANGLE_THRESH_MAX = 93
MIN_DIST_VECTORS = 0.3
WALL_DIST_THRESH = 0.5
MIN_CORNER_SEP = 1.0

# 调用角落检测函数
detected_corners = detect_corners_from_scan_improved(
    scan_data_from_prompt,
    window_size=25,                    # 增大窗口
    angle_threshold_min=87,            # 更严格的角度范围
    angle_threshold_max=93,
    min_dist_between_points=0.3,       # 增大最小距离
    wall_dist_threshold=0.4,           # 提高墙面距离阈值
    min_separation_dist=1.0,           # 增大分离距离
    consistency_check_range=4,         # 检查前后4个点
    max_distance_variation=0.12,       # 允许12cm的距离变化
    min_consistent_points=6,           # 至少需要6个一致的点
    max_reasonable_distance=3.2        # 最大合理距离3.2米
)

# 进一步过滤
final_corners = additional_corner_filtering(detected_corners, scan_data_from_prompt)

print(f"初步检测到 {len(detected_corners)} 个角落")
print(f"最终过滤后 {len(final_corners)} 个角落:")

for i, corner in enumerate(final_corners):
    print(f"  角落 {i+1}:")
    print(f"    坐标 (x, y): ({corner['x']:.2f}, {corner['y']:.2f}) m")
    print(f"    距离: {corner['range_at_corner']:.2f} m")
    print(f"    内角: {corner['approx_internal_angle_deg']:.1f}°")
    if 'consistency_score' in corner:
        print(f"    一致性得分: {corner['consistency_score']}")
    print("-" * 20)

# 可视化最终结果
visualize_scan_and_corners(scan_data_from_prompt, final_corners)