# QTimer回调，每50ms更新一次
#根据当前功能更新点云显示图，点云显示或鼠标模拟或安防
    def update_pointCloud(self):
        """更新点云数据"""
        frame_count = self.lidar.get_latest_frame()
        if frame_count is None:
            logging.error("读取数据失败，请检查雷达连接。")
            return
        # 更新点云显示
        #print(f"读取到帧数: {frame_count}, start_angle:{self.lidar.point_cloud[0][1] if self.lidar.point_cloud else 'N/A'} last_angle: {self.lidar.point_cloud[-1][1] if self.lidar.point_cloud else 'N/A'}")
        x, y, intensities, dists_m = self.lidar.polar_to_cartesian(self.rotation_angle)
        if self.lidar.point_cloud:
            if self.isMouseSimulating:
                filtered_points = self.filter_points(x, y, dists_m)  #自定义点云过滤函数
                if len(filtered_points) > 0:
                    n= filtered_points.shape[0]
                    x_arr, y_arr = filtered_points.T
                    #logging.info(f"检测到 {n} 个点云数据，开始处理触摸点。")
                    brush = pg.mkBrush('r')   # 触摸点云设置红色
                    centroid = self.detect_touch_point(filtered_points)
                    # 更新点云显示
                    if len(filtered_points) > 0:
                        self.point_cloud.setData(x_arr, y_arr, symbolSize=5, symbolBrush=brush)
                    else:
                        self.point_cloud.setData([], [])
                    if centroid is not None:
                        smoothed = self.smooth_position(centroid)
                        # 更新质心显示
                        self.centroid.setData([smoothed[0]], [smoothed[1]])

                        # 将质心位置转换为屏幕坐标
                        screen_x, screen_y = self.map_to_screen(smoothed[0], smoothed[1])

                        # 更新鼠标位置
                        pyautogui.moveTo(screen_x, screen_y)

                        # 处理触摸事件（点击/拖动）
                        self.handle_touch_event(smoothed, screen_x, screen_y)

                        # 更新状态标签
                        self.phyPosition_label.setText(f"检测位置: ({smoothed[0]:.2f}, {smoothed[1]:.2f}) m")
                        self.mousePosition_label.setText(f"鼠标位置: ({screen_x}, {screen_y}) pixels")
                        self.mouseStatus_label.setText(f"状态: {self.get_touch_status_text()}")
                        self.mouseStatus_label.setStyleSheet("color: blue; font-weight: bold;")
                    else:
                        # 无检测点时重置触摸状态
                        self.on_touch_lost()

            elif self.security_active:
                # 安防模式下，显示所有点云数据
                colors = np.full(len(x), pg.mkBrush(0, 0, 255, 120))

                # 先将calibration_data中的点设为绿色
                if self.calibration_data is not None and len(self.calibration_data.get('x', [])) > 0:
                    calib_x = np.array(self.calibration_data['x'])
                    calib_y = np.array(self.calibration_data['y'])
                    grid_size = 0.1  # 5cm网格，与check_anomalies保持一致
                    for i in range(len(x)):
                        x_grid = np.round(x[i] / grid_size) * grid_size
                        y_grid = np.round(y[i] / grid_size) * grid_size
                        # 检查当前点是否在calibration_data中
                        in_calib = np.any((np.abs(calib_x - x_grid) < grid_size/2) & (np.abs(calib_y - y_grid) < grid_size/2))
                        if in_calib:
                            colors[i] = pg.mkBrush(0, 255, 0, 200)  # 绿色表示calibration_data中的点

                # 检查异常点
                anomaly_indices = None
                if self.calibration_data is not None:
                    anomaly_indices = self.check_anomalies(x, y)
                    colors[anomaly_indices] = pg.mkBrush(255, 0, 0, 120)#布尔花式索引，将异常点的颜色设为红色
                
                self.point_cloud.setData(x, y, pen=None, 
                                        symbolSize=5, symbolBrush=colors)
                

            else:   
            # 根据强度设置颜色
                colors = []
                if self.lidar.cfg['has_intensity']:
                    for i in intensities:
                        if i > 200:
                            colors.append((255, 50, 50, 200))   # 红色
                        elif i > 100:
                            colors.append((50, 255, 50, 150))   # 绿色
                        else:
                            colors.append((50, 150, 255, 100))  # 蓝色
                else:
                    colors = np.full(len(x), pg.mkBrush(50, 150, 255, 100))  # 无强度信息时，全部设置为蓝色
                self.point_cloud.setData(x, y, pen=None, 
                                        symbolSize=5, symbolBrush=colors)
                

    def start_calibration(self):
        """开始大屏鼠标应用屏幕校准"""
        if not self.lidarConnect:
            QMessageBox.warning(self, "警告", "请先连接雷达设备！")
            return
        if self.security_active:
            QMessageBox.warning(self, "警告", "请先关闭安防功能！")
            return

        self.isMouseSimulating = False
        self.mouseStart_btn.setEnabled(True)
        self.isCalibration = False
        self.screen_area.setData([],[])#清理旧痕迹
        if self.calibration_step == 0:
            for m in self.calibration_markers:
                m.setData([], [])

        self.calibration_mode = True
        self.calibration_step = 0
        self.calibration_points = []
        self.mouseStatus_label.setText("校准状态: 请点击物理空间中的左上角")
        self.mouseStatus_label.setStyleSheet("color: blue; font-weight: bold;")
    
    def mousePressEvent(self, event):
        """处理鼠标点击事件（用于校准）"""
        if not (self.calibration_mode and event.button() == Qt.LeftButton):
            return

        # 1. 场景坐标
        scene_pos = self.physical_plot.mapFrom(self, event.pos())
        vb = self.physical_plot.plotItem.vb
        if not vb.sceneBoundingRect().contains(scene_pos):
            return
        # 2. ViewBox 坐标 → 物理坐标
        pos = vb.mapSceneToView(scene_pos)
        x, y = pos.x(), pos.y()
        # 3. 记录 & 显示
        self.calibration_points.append([x, y])
        self.calibration_markers[self.calibration_step].setData([x], [y])

        # 4. 状态机
        self.calibration_step += 1
        if self.calibration_step < 4:
            self.mouseStatus_label.setText(
                f"校准状态: 请点击物理空间中的 {self.calibration_labels[self.calibration_step]}"
            )
        else:
            self.finish_calibration()
    
    def finish_calibration(self):
        """完成大屏鼠标应用屏幕校准过程"""
        # 提取x和y坐标
        x_coords = [p[0] for p in self.calibration_points]
        y_coords = [p[1] for p in self.calibration_points]
        
        # 计算屏幕范围
        self.screen_range_x = [min(x_coords), max(x_coords)]
        self.screen_range_y = [min(y_coords), max(y_coords)]
        
        # 更新屏幕区域显示
        # 按顺序获取四个点
        tl = self.calibration_points[0]  # 左上
        tr = self.calibration_points[1]  # 右上
        br = self.calibration_points[2]  # 右下
        bl = self.calibration_points[3]  # 左下
            
            # 绘制屏幕区域
        screen_x = [tl[0], tr[0], br[0], bl[0], tl[0]]
        screen_y = [tl[1], tr[1], br[1], bl[1], tl[1]]
        self.screen_area.setData(screen_x, screen_y)

        #清除标记点
        for m in self.calibration_markers:
            m.setData([], [])
        
        # 重置校准状态
        self.calibration_mode = False
        self.calibration_step = 0
        self.mouseStatus_label.setText("状态: 校准完成!")
        self.mouseStatus_label.setStyleSheet("color: green; font-weight: bold;")
        self.calibration_label.setText(f"校准范围: X({self.screen_range_x[0]:.2f}-{self.screen_range_x[1]:.2f}m), "
                                      f"Y({self.screen_range_y[0]:.2f}-{self.screen_range_y[1]:.2f}m)")
        now_str = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        self.calibrationDate_label.setText(f"校准时间: {now_str}")
        # 保存校准结果到配置文件
        self.appConfig['mouse_screen'] = {
            'x_min': round(self.screen_range_x[0], 2),
            'x_max': round(self.screen_range_x[1], 2),
            'y_min': round(self.screen_range_y[0], 2),
            'y_max': round(self.screen_range_y[1], 2),
            'tl': {'x': round(tl[0], 2), 'y': round(tl[1], 2)},
            'tr': {'x': round(tr[0], 2), 'y': round(tr[1], 2)},
            'br': {'x': round(br[0], 2), 'y': round(br[1], 2)},
            'bl': {'x': round(bl[0], 2), 'y': round(bl[1], 2)},
            'calibration_date': now_str,
            'calibration_version': 1
        }
        try:
            # 确保目录存在
            with open("app.json", 'w') as f:
                json.dump(self.appConfig, f, indent=4)
            logging.info("校准结果已保存到 app.json")
        except IOError as e:
            logging.error(f"保存校准结果失败: {e}")
        
        self.isCalibration = True
        
    def start_mouseSimulation(self):
        """开始鼠标模拟"""
        if not self.lidarConnect:
            QMessageBox.warning(self, "警告", "请先连接雷达设备！")
            return
        if not self.isCalibration:
            QMessageBox.warning(self, "警告", "请先完成屏幕校准！")
            return
        if self.security_active:
            QMessageBox.warning(self, "警告", "请先关闭安防功能！")
            return

        # 绘制屏幕区域
        self.screen_area.setData([],[])# 清除旧痕迹
        screen_x = [self.screen_range_x[0], self.screen_range_x[1], 
                   self.screen_range_x[1], self.screen_range_x[0], 
                   self.screen_range_x[0]]
        screen_y = [self.screen_range_y[0], self.screen_range_y[0], 
                   self.screen_range_y[1], self.screen_range_y[1], 
                   self.screen_range_y[0]]
        self.screen_area.setData(screen_x, screen_y)

        self.isMouseSimulating = True
        self.mouseStart_btn.setEnabled(False)
        self.mouseStop_btn.setEnabled(True)
        self.mouseStatus_label.setText("状态: 鼠标模拟已启动")
        self.mouseStatus_label.setStyleSheet("color: green; font-weight: bold;")

    def stop_mouseSimulation(self):
        """停止鼠标模拟"""
        logging.info("停止鼠标模拟")
        self.screen_area.setData([],[])#清理旧痕迹
        self.isMouseSimulating = False
        self.mouseStart_btn.setEnabled(True)
        self.mouseStop_btn.setEnabled(False)
        self.mouseStatus_label.setText("状态: 鼠标模拟已停止")
        self.mouseStatus_label.setStyleSheet("color: red; font-weight: bold;")

        # 清除质心数据
        self.centroid.setData([], [])
        
        # 重置触摸状态
        self.on_touch_lost()

    def filter_points(self, x, y , dists_m):
        """过滤点云数据"""
        x = np.asarray(x)
        y = np.asarray(y)
        #intensities = np.asarray(intensities)
        dists_m = np.asarray(dists_m)

        #min_intensity = self.appConfig.get('mouse_filter', {}).get('min_intensity', 0)  # 最小强度阈值
        max_distance = self.appConfig.get('mouse_filter', {}).get('max_distance', 0)  # 最大距离阈值



        #mask_int   = intensities >= min_intensity
        # 非零且非 NaN
        mask_nonzero = (dists_m > 0) & (~np.isnan(dists_m))
        # 距离范围
        mask_dist  = dists_m <= max_distance
        # 屏幕物理范围
        mask_x     = (x >= self.screen_range_x[0]) & (x <= self.screen_range_x[1])
        mask_y     = (y >= self.screen_range_y[0]) & (y <= self.screen_range_y[1])

        # 合并掩码（同时剔除0点）
        mask = mask_nonzero & mask_dist & mask_x & mask_y

        if np.count_nonzero(mask) == 0:
            # 返回形状为 (0,2) 的空数组，避免后续解包出错
            return np.empty((0, 2))
        
        # 返回 N×2 数组
        return np.column_stack((x[mask], y[mask]))

    def detect_touch_point(self, points):
        """检测触控点"""
        if len(points) < self.appConfig.get('min_touch_points', 3):
            return None
        
        # 使用DBSCAN聚类
        clustering = DBSCAN(eps=self.appConfig.get('esp',0.15), min_samples=self.appConfig.get('min_samples',3)).fit(points)
        labels = clustering.labels_
        
        # 找出最大的簇
        unique_labels, counts = np.unique(labels[labels >= 0], return_counts=True)
        if len(unique_labels) == 0:
            return None
            
        largest_cluster_idx = unique_labels[np.argmax(counts)]
        touch_points = points[labels == largest_cluster_idx]
        
        # 计算质心
        centroid = np.mean(touch_points, axis=0)
        
        return centroid

    def smooth_position(self, new_position):
        """平滑位置数据"""

        new_pos = np.array(new_position)
        if len(self.position_history) == 0:
            self.position_history.append(new_pos)
            return new_pos
        
        # 死区检测 (1cm = 0.01m)
        last_pos = self.position_history[-1]
        distance = np.linalg.norm(new_pos - last_pos)
        if distance < 0.01:  # 小于1cm的移动忽略
            return last_pos

        # 简单加权平均
        smoothed = np.array(new_position) * self.smoothing_factor + \
                  np.array(self.position_history[-1]) * (1 - self.smoothing_factor)
        
        self.position_history.append(smoothed)
        return smoothed

    def map_to_screen(self, physical_x, physical_y):
        """将物理坐标映射到屏幕坐标"""
        # 线性映射
        screen_x = np.interp(physical_x, self.screen_range_x, [0, self.screen_width])
        screen_y = np.interp(physical_y, self.screen_range_y, [self.screen_height, 0])
        return int( screen_x), int(screen_y)

    def handle_touch_event(self, physical_pos, screen_x, screen_y):
        """处理触摸事件状态机 (点击/拖动)
        
        时间节点：
        - 0ms: 触摸开始
        - 1.5s: 执行单击
        - 2.5s: 开始拖动
        - 4.0s: 释放鼠标
        """
        from time import time as get_time
        
        # 读取配置
        touch_cfg = self.appConfig.get('touch_settings', {})
        click_duration = touch_cfg.get('click_duration_ms', 1500)
        drag_duration = touch_cfg.get('drag_start_duration_ms', 2500)
        release_duration = touch_cfg.get('drag_release_duration_ms', 4000)
        position_threshold = touch_cfg.get('position_stability_threshold_m', 0.05) #5cm
        
        if self.touch_start_position is None:
            # 首次检测到触摸
            self.touch_start_position = np.array(physical_pos)
            self.touch_start_time = get_time()
            self.touch_state = 'idle'
            self.is_mouse_pressed = False
            return
        
        # 计算位置变化和持续时间
        position_change = np.linalg.norm(
            np.array(physical_pos) - self.touch_start_position
        )
        elapsed_time = (get_time() - self.touch_start_time) * 1000  # 毫秒
        
        # 如果位置变化过大，重置（防止误触）
        if position_change > position_threshold: 
            self.touch_start_position = np.array(physical_pos)
            self.touch_start_time = get_time()
            if self.touch_state == 'clicking' or self.touch_state == 'released':
                self.touch_state = 'idle'
                self.is_mouse_pressed = False
                pyautogui.mouseUp()  # 释放鼠标
                logging.info(f"位置变化过大，重置触摸状态，释放鼠标")
            return
        
        # 状态机逻辑
        if self.touch_state == 'idle':
            if elapsed_time >= click_duration:  # click_duration秒后进入clicking状态
                self.touch_state = 'clicking'
                pyautogui.mouseDown()  # 按下鼠标
                pyautogui.mouseUp()  # 立即释放鼠标，完成单击动作
                self.is_mouse_pressed = True
                #self.drag_start_time = get_time()
                logging.info(f"执行单击 (已按下鼠标)")
        
        elif self.touch_state == 'clicking':
            #drag_elapsed = (get_time() - self.drag_start_time) * 1000  # 拖动开始后的时间
            if elapsed_time >= drag_duration:  # 总共drag_duration秒进入dragging状态
                pyautogui.mouseDown()  # 按下鼠标，准备拖动
                self.touch_state = 'dragging'
                self.touch_start_time = get_time() # 重置开始时间用于释放计时
                logging.info(f"准备拖动 (按下鼠标保持)")
                return
        elif self.touch_state == 'dragging':
            # 在拖动状态，鼠标一直保持按下，跟随物理坐标移动
            if elapsed_time >= release_duration:  # 总共1.5秒释放
                self.touch_state = 'released'
                pyautogui.mouseUp()  # 释放鼠标
                self.is_mouse_pressed = False
                logging.info(f"释放鼠标 (拖动完成)")

    def on_touch_lost(self):
        """触摸点丢失时的处理"""
        if self.is_mouse_pressed:
            pyautogui.mouseUp()  # 释放鼠标
            self.is_mouse_pressed = False
            logging.info(f"触摸结束，释放鼠标")
        
        # 重置状态
        self.touch_state = 'idle'
        self.touch_start_position = None
        self.touch_start_time = None
        self.drag_start_time = None

    def get_touch_status_text(self):
        """获取触摸状态的显示文本"""
        from time import time as get_time
        
        if self.touch_start_position is None:
            return "检测到触摸点"
        
        # 读取配置
        touch_cfg = self.appConfig.get('touch_settings', {})
        click_duration = touch_cfg.get('click_duration_ms', 1500)
        drag_duration = touch_cfg.get('drag_start_duration_ms', 2500)
        release_duration = touch_cfg.get('drag_release_duration_ms', 4000)
        
        elapsed_time = (get_time() - self.touch_start_time) * 1000
        
        if self.touch_state == 'idle':
            progress = min(100, int(elapsed_time / click_duration * 100))
            return f"触摸检测中 ({progress}%) - {click_duration/1000:.1f}s 执行单击"
        elif self.touch_state == 'clicking':
            progress = min(100, int(elapsed_time / drag_duration * 100))
            return f"已单击，准备拖动 ({progress}%) - {drag_duration/1000:.1f}s 开始拖动"
        elif self.touch_state == 'dragging':
            progress = min(100, int(elapsed_time / release_duration * 100))
            return f"正在拖动 ({progress}%) - {release_duration/1000:.1f}s 释放"
        elif self.touch_state == 'released':
            return "拖动已完成"
        else:
            return "检测到触摸点"

