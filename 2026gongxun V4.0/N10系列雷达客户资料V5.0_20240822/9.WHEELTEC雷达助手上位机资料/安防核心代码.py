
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
                filtered_points = self.filter_points(x, y, dists_m)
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

    def choose_SecurityAudio(self):
        """选择安防警报音频"""
        fileName, _ = QFileDialog.getOpenFileName(self, '选择警报音频', '', 'Audio Files (*.wav *.mp3)')
        if fileName:
            self.SecurityAudio_lineEdit.setText(fileName)
            self.appConfig['security_audioFile'] = fileName
            try:
            # 确保目录存在
                with open("app.json", 'w') as f:
                    json.dump(self.appConfig, f, indent=4)
                logging.info("音频路径已保存到 app.json")
            except IOError as e:
                logging.error(f"音频路径保存失败: {e}")
            
    def play_audio(self):
        """播放安防警报音频（循环播放直到 alarm_active 为 False)"""
        if not self.appConfig.get('security_audioFile') or not os.path.exists(self.appConfig['security_audioFile']):
            logging.warning("警报音频文件未配置或不存在")
            return

        try:
            # 初始化 pygame 混音器
            if not pygame.mixer.get_init():
                pygame.mixer.init()
        
            audio_file = self.appConfig['security_audioFile']
        
            try:
                # 加载音频文件（支持 WAV 和 MP3）
                pygame.mixer.music.load(audio_file)
            
                # 获取音频长度（秒）
                try:
                    sound = pygame.mixer.Sound(audio_file)
                    duration_ms = int(sound.get_length() * 1000)
                except:
                    duration_ms = 1000  # 默认 1 秒
            
                #logging.info(f"开始循环播放警报音频，音频时长: {duration_ms/1000}s")
            
                # 循环播放直到 alarm_active 为 False
                while self.alarm_active:
                    # 播放音频
                    pygame.mixer.music.play()
                
                    # 监控播放进程，每 100ms 检查一次 alarm_active 状态
                    import time
                    elapsed = 0
                    while elapsed < duration_ms and self.alarm_active:
                        time.sleep(0.1)
                        elapsed += 100
            
                # 停止播放
                pygame.mixer.music.stop()
                logging.info("警报音频播放已停止")
            
            except pygame.error as e:
                logging.error(f"pygame 音频加载错误: {e}")
        
        except Exception as e:
            logging.error(f"音频播放致命错误: {e}")
    
        finally:
            self.audio_thread = None
        # 可选：退出 pygame 混音器（如果需要释放资源）
        # pygame.mixer.quit()

    def test_SecurityAudio(self):
        """测试安防警报音频"""
        if not self.appConfig['security_audioFile']:
            print('请先选择警报音频文件')
            return

        if not os.path.exists(self.appConfig['security_audioFile']):
            print('警报音频文件不存在')
            return

        # 临时设置alarm_active为True以播放音频
        original_alarm_active = self.alarm_active
        self.alarm_active = True

        # 创建新线程播放音频
        if not self.audio_thread:
            self.audio_thread = threading.Thread(target=self.play_audio)
            self.audio_thread.start()

        # 2秒后恢复原始alarm_active状态
        QTimer.singleShot(2000, lambda: setattr(self, 'alarm_active', original_alarm_active))

    def toggle_alarm(self):
        """切换安防警报状态"""
        self.alarm_enable = not self.alarm_enable
        self.SecurityAudio_alarmBtn.setText('关闭报警' if self.alarm_enable else '开启报警')

    def toggle_record(self):
        """切换安防录制状态"""
        #if not self.alarm_active:
        #    QMessageBox.warning(self, "警告", "请先开启报警！")
        #    return

        self.record_active = not self.record_active
        if self.record_active:
            self.SecurityRecord_btn.setText('关闭异常点录制')
            self.SecurityRecord_combo.setEnabled(False)
        else:
            self.SecurityRecord_btn.setText('开启异常点录制')
            self.SecurityRecord_combo.setEnabled(True)

    def start_Security(self):
        """开始安防应用"""
        if not self.lidarConnect:
            QMessageBox.warning(self, "警告", "请先连接雷达设备！")
            return
        if self.isMouseSimulating:
            QMessageBox.warning(self, "警告", "请先关闭鼠标模拟！")
            return

        self.security_active = True

        # 加载安防区域
        self.load_security_area()

        # 加载标定点
        self.calibration_data = self.appConfig.get('calibration_data', {})

        self.SecurityStart_btn.setEnabled(False)
        self.SecurityStop_btn.setEnabled(True)

    
    def stop_Security(self):

        self.security_active = False
        self.security_rect.setData([], [])
        self.SecurityStatus_label.setText("状态: 安防已停止")
        #self.alarm_enable = False
        self.alarm_active = False
        self.recording = False
        if self.audio_thread:
            self.audio_thread.join()
        if self.temp_wav_file and os.path.exists(self.temp_wav_file):
            os.remove(self.temp_wav_file)
        
        self.frame_buffer.clear()
        self.SecurityStart_btn.setEnabled(True)
        self.SecurityStop_btn.setEnabled(False)


    def update_record_time(self):
        """更新最大录制时长到app.json"""
        self.max_buffer_size = int(self.SecurityRecord_combo.currentText()) * 20
        self.appConfig['security_bufferSize'] = self.max_buffer_size
        try:
            # 确保目录存在
            with open("app.json", 'w') as f:
                json.dump(self.appConfig, f, indent=4)
            logging.info("最大录制时长已保存到 app.json")
        except IOError as e:
            logging.error(f"最大录制时长保存失败: {e}")

    def update_securitySensitivity(self):
        """更新安防灵敏度到 app.json"""
        sensitivity = self.sensitivity_slider.value()
        self.sensitivity_label.setText(str(sensitivity))
        self.appConfig['security_sensitivity'] = sensitivity
        try:
            # 确保目录存在
            with open("app.json", 'w') as f:
                json.dump(self.appConfig, f, indent=4)
            logging.info(f"安防灵敏度已保存到 app.json: {sensitivity}")
        except IOError as e:
            logging.error(f"安防灵敏度保存失败: {e}")

    def toggle_areaSelect(self):
        """切换安防区域框选状态"""
        self.area_active = not self.area_active
        if self.area_active:
            self.security_rect.setData([], [])
            self.SecurityStatus_label.setText('状态：请框选安防区域')
            self.SecurityStatus_label.setStyleSheet('color: red')
            self.physical_plot.scene().installEventFilter(self) #安装事件过滤器，实现框选功能
            self.SecuritySelect_btn.setText('完成框选')
        else:
            if self.selection_rect is None:
                QMessageBox.warning(self, "警告", "请先框选区域！")
                self.area_active = not self.area_active
                return
            self.physical_plot.scene().removeEventFilter(self)
            # 获取选择矩形的边界
            rect = self.selection_rect.parentBounds()

            #重新生成矩形
            x_min , x_max =rect.left(),rect.right()
            y_min,  y_max =rect.top(),rect.bottom()

            self.physical_plot.removeItem(self.selection_rect)
            
            # 绘制屏幕区域
            area_x = [x_min, x_max, x_max, x_min, x_min]
            area_y = [y_max, y_max, y_min, y_min, y_max]
            self.security_rect.setData(area_x, area_y)

            # 保存校准结果到配置文件
            self.appConfig['security_rect'] = {
                'x_min': round(x_min, 2),
                'x_max': round(x_max, 2),
                'y_min': round(y_min, 2),
                'y_max': round(y_max, 2),
                'tl': {'x': round(x_min, 2), 'y': round(y_max, 2)},
                'tr': {'x': round(x_max, 2), 'y': round(y_max, 2)},
                'br': {'x': round(x_max, 2), 'y': round(y_min, 2)},
                'bl': {'x': round(x_min, 2), 'y': round(y_min, 2)},
            }
            try:
                # 确保目录存在
                with open("app.json", 'w') as f:
                    json.dump(self.appConfig, f, indent=4)
                logging.info("框选结果已保存到 app.json")
            except IOError as e:
                logging.error(f"保存框选结果失败: {e}")

            self.security_area = self.appConfig['security_rect']
            self.SecurityStatus_label.setText('状态：已保存安放区域')
            self.SecurityStatus_label.setStyleSheet('color: green')
            self.SecuritySelect_btn.setText('重新框选安防区域')

    # -------------- 事件过滤器 -----------------
    def eventFilter(self, obj, ev):
        """事件过滤器，实现安防区域框选功能"""
        if not self.area_active:
            return super().eventFilter(obj, ev)

        etype = ev.type()
        viewBox=self.physical_plot.getViewBox()
        if etype == ev.GraphicsSceneMousePress and ev.button() == Qt.LeftButton:

            # 1. 场景坐标 → ViewBox 坐标
            #self.reset_selection()
            self.dragging = True
            pos = viewBox.mapSceneToView(ev.scenePos())
            self.start_pos = pos
            if self.selection_rect is None:
                self.selection_rect = pg.RectROI(
                    [pos.x(), pos.y()], [0, 0],
                    pen=pg.mkPen('r', width=2), movable=False
                )
                self.physical_plot.addItem(self.selection_rect)
            else:
                if self.selection_rect not in self.physical_plot.items():
                    self.physical_plot.addItem(self.selection_rect)
                self.selection_rect.setPos([pos.x(), pos.y()])
                self.selection_rect.setSize([0, 0])
            return True

        elif etype == ev.GraphicsSceneMouseMove and self.dragging:
            pos = viewBox.mapSceneToView(ev.scenePos())
            start_x, start_y = self.start_pos.x(), self.start_pos.y()
            width = pos.x() - start_x
            height = pos.y() - start_y

            # 计算矩形左上角和宽高（允许负值）
            self.selection_rect.setPos([start_x, start_y])
            self.selection_rect.setSize([width, height])
            return super().eventFilter(obj, ev)

        elif etype == ev.GraphicsSceneMouseRelease and ev.button() == Qt.LeftButton and self.area_active:
            self.dragging = False
            # 完成选择
            self.SecurityStatus_label.setText('安防区域已选择，请点击完成框选按钮保存！')
            self.SecurityStatus_label.setStyleSheet('color: green')


            #self.stop_selection()
            return True
        return super().eventFilter(obj, ev)
    
    def load_security_area(self):
        """加载安防区域"""
        if self.appConfig.get('security_rect') is None:
            self.SecurityStatus_label.setText('状态：请先设置安防区域！')
            self.SecurityStatus_label.setStyleSheet('color: red')
            self.SecuritySelect_btn.setText('框选安防区域')
            return
        self.security_area = self.appConfig['security_rect']

        # 绘制屏幕区域
        area_x = [self.security_area['x_min'], self.security_area['x_max'], self.security_area['x_max'], self.security_area['x_min'], self.security_area['x_min']]
        area_y = [self.security_area['y_max'], self.security_area['y_max'], self.security_area['y_min'], self.security_area['y_min'], self.security_area['y_max']]

        self.security_rect.setData(area_x, area_y)
        self.SecurityStatus_label.setText('状态：安防区域已设置')
        self.SecurityStatus_label.setStyleSheet('color: green')
        self.SecuritySelect_btn.setText('重新框选')

    def set_SecurityCalibration(self):
        """设置安防标定点"""
        if self.security_area is None:
            self.SecurityStatus_label.setText('状态：请先设置安防区域！')
            self.SecurityStatus_label.setStyleSheet('color: red')
            self.SecuritySelect_btn.setText('框选安防区域')
            return
        
        import time
        pts_list = []
        for _ in range(15):
            # 更新队列到 self.lidar.point_cloud
            try:
                self.lidar.get_latest_frame()
            except Exception:
                pass

            x, y, _, dists = self.lidar.polar_to_cartesian(self.rotation_angle)
            if not isinstance(x, np.ndarray) or x.size == 0:
                time.sleep(float(0.05))
                continue

            # 累积（保留对应距离用于后续有效性判断）
            pts = np.column_stack((x, y, dists))
            pts_list.append(pts)

            time.sleep(float(0.05))
        if not pts_list:
            self.SecurityStatus_label.setText('状态：未采集到有效标定点，请重试')
            self.SecurityStatus_label.setStyleSheet('color: red')
            return
        
        all_pts = np.vstack(pts_list)

        # 统一筛选：在安全区域内且距离有效 (>0 且非NaN)
        in_area = (all_pts[:,0] >= self.security_area['x_min']) & (all_pts[:,0] <= self.security_area['x_max']) & \
                (all_pts[:,1] >= self.security_area['y_min']) & (all_pts[:,1] <= self.security_area['y_max'])
        valid_dist = (all_pts[:,2] > 0) & (~np.isnan(all_pts[:,2]))
        mask = in_area & valid_dist
        filtered = all_pts[mask][:, :2]  # 只保留 x,y

        if filtered.size == 0:
            self.SecurityStatus_label.setText('状态：（警告）框选区域无有效点，敏感度设置会失效，请增大或调整区域')
            self.SecurityStatus_label.setStyleSheet('color: red')
            #return

        # 去重：按 dedup_tol 四舍五入
        decimals = max(0, int(np.ceil(-np.log10(float(0.005)))))
        rounded = np.round(filtered, decimals=decimals)
        uniq = np.unique(rounded, axis=0)

        x = uniq[:,0].tolist()
        y = uniq[:,1].tolist()
        if len(x) >=0:
            self.calibration_data = {'x': x, 'y': y}
            self.appConfig['calibration_data'] = self.calibration_data
            try:
                # 确保目录存在
                with open("app.json", 'w') as f:
                    json.dump(self.appConfig, f, indent=4)
                logging.info("标定结果已保存到 app.json")
            except IOError as e:
                logging.error(f"保存标定结果失败: {e}")
        
        # 直接传递 all_pts（包含所有采样点）
        self.export_calibration_image(all_pts)

    def check_anomalies(self, current_x, current_y):
        """检测安防区域内的异常点"""
        if not self.calibration_data or not self.security_area:
            return np.array([], dtype=bool)

        # 创建网格以进行点匹配
        grid_size = 0.1  # 5cm网格
        current_x = np.asarray(current_x)
        current_y = np.asarray(current_y)
        
        x_grid = np.round(current_x / grid_size) * grid_size
        y_grid = np.round(current_y / grid_size) * grid_size

        # 获取calibration_data中的点（网格化）
        calib_x = np.array(self.calibration_data['x'])
        calib_y = np.array(self.calibration_data['y'])
        calib_x_grid = np.round(calib_x / grid_size) * grid_size
        calib_y_grid = np.round(calib_y / grid_size) * grid_size
        calib_points = set(zip(calib_x_grid, calib_y_grid))

        # 检查每个点是否在security_area内
        in_security_area = (current_x >= self.security_area['x_min']) & \
                          (current_x <= self.security_area['x_max']) & \
                          (current_y >= self.security_area['y_min']) & \
                          (current_y <= self.security_area['y_max']) & \
                          (current_x != 0) & (current_y != 0)

        # 检查每个点是否为异常点（不在calibration_data中）
        #current_grid_points = set(zip(x_grid, y_grid))
        is_anomaly = np.array([p not in calib_points for p in zip(x_grid, y_grid)])

        # 异常点 = 在security_area内 且 不在calibration_data中
        anomaly_mask = in_security_area & is_anomaly

        # 计算异常点比例
        anomaly_count = np.count_nonzero(anomaly_mask)
        area_point_count = np.count_nonzero(in_security_area)

        # 判断是否应该报警（由外层处理超时逻辑）
        if area_point_count > 0 and anomaly_count > 0:
            anomaly_ratio = (anomaly_count / area_point_count) * 100
            if anomaly_ratio > (100 - self.sensitivity_slider.value()):
                self.check_anomaly_status(True)
                if self.record_active:
                    self.update_frame_buffer(current_x, current_y, None, anomaly_mask)
                self.SecurityStatus_label.setText('状态：检测到入侵！')
                self.SecurityStatus_label.setStyleSheet('color: red')
            else:
                self.check_anomaly_status(False)
                self.SecurityStatus_label.setText(f'状态：检测到异常点，但未超过阈值 ({anomaly_ratio:.2f}%)')
                self.SecurityStatus_label.setStyleSheet('color: green')
        else:
            self.check_anomaly_status(False)
            if self.record_active:
                self.save_video()  # 保存视频缓存
            self.SecurityStatus_label.setText('状态：无异常点')
            self.SecurityStatus_label.setStyleSheet('color: green')
        return anomaly_mask

    def check_anomaly_status(self, has_anomaly):
        """检查异常点状态并管理警报超时、异常点录制
        
        Args:
            has_anomaly: 当前帧是否检测到异常点
        """
        if not self.alarm_enable:
            return
        
        if has_anomaly:
            # 有异常点 - 触发警报
            if not self.anomaly_detected:
                self.anomaly_detected = True
                self.trigger_alarm()
            
            # 取消任何待执行的超时任务
            if self.anomaly_timer:
                self.anomaly_timer.stop()
                self.anomaly_timer = None
        else:
            # 无异常点 - 启动超时计时器
            if self.anomaly_detected:
                if not self.anomaly_timer:
                    self.anomaly_timer = QTimer()
                    self.anomaly_timer.setSingleShot(True)
                    self.anomaly_timer.timeout.connect(self.cancel_alarm_on_timeout)
                    self.anomaly_timer.start(self.anomaly_timeout)
                    logging.info(f"异常点消失，{self.anomaly_timeout / 1000}秒后自动取消警报")

    def cancel_alarm_on_timeout(self):
        """超时自动取消警报"""
        if not self.anomaly_detected:
            return
        
        logging.info("异常点超时，自动取消警报")
        self.anomaly_detected = False
        self.anomaly_timer = None
        
        # 取消报警
        if self.alarm_active:
            self.alarm_active = False
            #self.SecurityAudio_alarmBtn.setText('开启报警')

    def trigger_alarm(self):
        """触发安防警报"""
        # 检查警报是否已激活，避免重复触发
        if self.alarm_active:
            return
        
        # 检查音频文件是否存在
        audio_file = self.appConfig.get('security_audioFile')
        if not audio_file or not os.path.exists(audio_file):
            logging.warning("警报音频文件不存在或未配置，跳过播放")
            return
        
        # 检查是否已有音频线程在运行
        if self.audio_thread and self.audio_thread.is_alive():
            return
        
        # 激活警报并启动音频播放线程
        self.alarm_active = True
        self.SecurityAudio_alarmBtn.setText('关闭报警')
        self.audio_thread = threading.Thread(target=self.play_audio, daemon=True)
        self.audio_thread.start()
        logging.info("安防警报已触发，开始播放警报音频")

    
    def on_rot_slider(self, val):
        '''更新旋转角度数值'''
        self.rot_label.setText(str(val))
        self.rotation_angle = val

    def update_frame_buffer(self, x, y, colors, anomaly_indices):
        """更新帧缓存，用于视频录制"""

        #读取视频帧大小配置
        frame_size = self.appConfig.get('security_video_frameSize', {'width': 1024, 'height': 768})

        # 创建帧图像（标准的图像高度×宽度×3）
        frame = np.zeros((frame_size['height'], frame_size['width'], 3), dtype=np.uint8)
        
        # 图像像素尺寸
        img_h, img_w = frame.shape[:2]

        # 物理映射区间（与点云可视化区域对应，默认 -5..5m）
        x_min, x_max = -5.0, 5.0
        y_min, y_max = -5.0, 5.0
        x_range = x_max - x_min
        y_range = y_max - y_min
        
        # 防护：确保 x,y 为 numpy 数组
        x = np.asarray(x)
        y = np.asarray(y)

        # 映射到像素坐标
        pixel_x = np.floor((x - x_min) / x_range * (img_w - 1)).astype(int)
        # y 映射并翻转（物理 y 向上，图像 y 向下）
        pixel_y = np.floor((1.0 - (y - y_min) / y_range) * (img_h - 1)).astype(int)

        # 绘制点云（使用 img_w,img_h 做边界检查）
        for i in range(len(pixel_x)):
            px = pixel_x[i]
            py = pixel_y[i]
            if 0 <= px < img_w and 0 <= py < img_h:
                if anomaly_indices is not None and anomaly_indices[i]:
                    cv2.circle(frame, (px, py), 2, (0, 0, 255), -1)# 红色表示异常点
                else:
                    cv2.circle(frame, (px, py), 2, (255, 0, 0), -1)# 蓝色正常点
        
        # 绘制安放区域
        if self.security_area is not None:
            sec = self.security_area
            # 以顺时针顺序构建矩形四点（左上、右上、右下、左下）
            sec_pts = [
                (sec['x_min'], sec['y_max']),
                (sec['x_max'], sec['y_max']),
                (sec['x_max'], sec['y_min']),
                (sec['x_min'], sec['y_min'])
            ]
            sec_px = []
            for px_m, py_m in sec_pts:
                px = int(np.floor((px_m - x_min) / x_range * (img_w - 1)))
                py = int(np.floor((1.0 - (py_m - y_min) / y_range) * (img_h - 1)))
                sec_px.append((px, py))
            sec_poly = np.array(sec_px, dtype=np.int32)
            cv2.polylines(frame, [sec_poly], True, (0, 255, 0), 2)
        
        # 添加时间戳
        timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        cv2.putText(frame, timestamp, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        
        # 更新帧缓存
        self.frame_buffer.append(frame)
        if len(self.frame_buffer) > self.max_buffer_size:
            # 当缓存满时，保存视频
            #if self.record_active:
            self.save_video()

    def save_video(self):
        """保存录制的视频"""
        from pathlib import Path

        frame_size = self.appConfig.get('security_video_frameSize', {'width': 1024, 'height': 768})                                                 

        if not self.frame_buffer:
            return
        
        # 兼容 PyInstaller 打包的路径处理
        if getattr(sys, 'frozen', False):
            # PyInstaller 打包后：使用 exe 所在目录
            base_dir = Path(sys.executable).parent
        else:
            # 直接运行脚本：使用脚本所在目录
            base_dir = Path(__file__).parent
        
        save_dir = base_dir / 'videos'
        save_dir.mkdir(parents=True, exist_ok=True)
        
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        video_path = str(save_dir / f'intrusion_event_{timestamp}.mp4')
        
        # 创建视频写入器
        fourcc = cv2.VideoWriter_fourcc(*'mp4v')
        out = cv2.VideoWriter(video_path, fourcc, 20.0, (frame_size['width'], frame_size['height']))
        
        # 写入帧
        for frame in self.frame_buffer:
            out.write(frame)
        
        out.release()
        logging.info(f'视频已保存: {video_path}')
        #print(f'视频已保存: {video_path}')
        
        # 清空缓存
        self.frame_buffer.clear()
    
    def export_calibration_image(self, all_pts=None):
        """生成并保存安防标定图片
        
        Args:
            all_pts: 可选，shape (N, 3) 的点云数据 [x, y, distance]
                    如果为 None，则从雷达实时读取
        """
        from pathlib import Path
        
        if not self.calibration_data or not self.security_area:
            logging.warning("无法生成标定图片：缺少 calibration_data 或 security_area")
            return
        
        # 获取配置
        frame_size = self.appConfig.get('security_video_frameSize', {'width': 1024, 'height': 768})
        w, h = frame_size.get('width', 1024), frame_size.get('height', 768)

        sec = self.security_area
        
        # 确定物理坐标范围
        # 物理->像素映射（与 update_frame_buffer 保持一致）
        x_min, x_max = -5.0, 5.0
        y_min, y_max = -5.0, 5.0
        x_range, y_range = x_max - x_min, y_max - y_min
        
        def to_pixel(xx, yy):
            """将物理坐标转换为像素坐标"""
            px = np.floor((xx - x_min) / x_range * (w - 1)).astype(int)
            py = np.floor((1.0 - (yy - y_min) / y_range) * (h - 1)).astype(int)
            return px, py
        
        # 创建黑色背景图像
        img = np.zeros((h, w, 3), dtype=np.uint8)
        
        # 1. 绘制所有在 security_area 内的点（蓝色）
        if all_pts is not None:
            # 使用传入的 all_pts（已采样的点云）
            x = all_pts[:, 0]
            y = all_pts[:, 1]
        else:
            # 如果没有传入，从雷达实时读取
            try:
                x, y, _, _ = self.lidar.polar_to_cartesian(self.rotation_angle)
                x = np.asarray(x)
                y = np.asarray(y)
            except Exception as e:
                logging.warning(f"读取点云时出错: {e}")
                x, y = np.array([]), np.array([])
        
        # 筛选不在 security_area 内的点
        not_in_area_mask = (x < sec['x_min']) | (x > sec['x_max']) | (y < sec['y_min']) | (y > sec['y_max'])
        x_not_in_area = x[not_in_area_mask]
        y_not_in_area = y[not_in_area_mask]
        
        # 绘制所有区域内的点（蓝色，半径3）
        px, py = to_pixel(x_not_in_area, y_not_in_area)
        for i in range(len(px)):
            if 0 <= px[i] < w and 0 <= py[i] < h:
                cv2.circle(img, (px[i], py[i]), 3, (255, 0, 0), -1)  # 蓝色
        
        # 2. 绘制 calibration_data 点（绿色）
        calib_x = np.array(self.calibration_data['x'])
        calib_y = np.array(self.calibration_data['y'])
        cpx, cpy = to_pixel(calib_x, calib_y)
        for i in range(len(cpx)):
            if 0 <= cpx[i] < w and 0 <= cpy[i] < h:
                cv2.circle(img, (cpx[i], cpy[i]), 4, (0, 255, 0), -1)  # 绿色，更大
        
        # 3. 绘制 security_rect 边框（红色矩形）
        rect_x = [sec['x_min'], sec['x_max'], sec['x_max'], sec['x_min'], sec['x_min']]
        rect_y = [sec['y_max'], sec['y_max'], sec['y_min'], sec['y_min'], sec['y_max']]
        rpx, rpy = to_pixel(np.array(rect_x), np.array(rect_y))
        poly = np.column_stack((rpx, rpy)).astype(np.int32)
        cv2.polylines(img, [poly], True, (0, 0, 255), 2)  # 红色矩形边框
        
        # 4. 添加文本标注
        calib_count = len(calib_x)
        #area_count = len(x_not_in_area)
        label = f"Calib: {calib_count} pts | {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}"
        cv2.putText(img, label, (10, h-20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        
        # 5. 保存图片
        # 兼容 PyInstaller 打包的路径处理
        if getattr(sys, 'frozen', False):
            # PyInstaller 打包后：使用 exe 所在目录
            base_dir = Path(sys.executable).parent
        else:
            # 直接运行脚本：使用脚本所在目录
            base_dir = Path(__file__).parent

        videos_dir = base_dir / 'videos'
        videos_dir.mkdir(parents=True, exist_ok=True)
        
        #timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        out_file = str(videos_dir / 'calibration_snapshot.png')
        self.calibration_image_path = out_file
        
        try:
            is_ok, img_encoded = cv2.imencode('.png', img)
            if is_ok:
                with open(out_file, 'wb') as f:
                    f.write(img_encoded.tobytes())
                logging.info(f'标定图片已保存: {out_file}')
                self.display_calibration_image(out_file)
            else:
                logging.error("标定图片编码失败")
        except Exception as e:
            logging.error(f"标定图片保存失败: {e}")
        #cv2.imwrite(out_file, img)
        #logging.info(f'标定图片已保存: {out_file}')
        #self.SecurityStatus_label.setText(f'状态：标定完成！已生成标定图片 {out_file.name}')
        #self.SecurityStatus_label.setStyleSheet('color: green')
        #self.display_calibration_image(out_file)
