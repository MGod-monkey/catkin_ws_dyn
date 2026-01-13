#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path
from collections import defaultdict

import rospy
from rostopic import get_topic_list, get_topic_type

try:
    from PyQt5.QtWidgets import (
        QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
        QTabWidget, QTableWidget, QTableWidgetItem, QPushButton, QLabel,
        QLineEdit, QFileDialog, QMessageBox, QCheckBox, QComboBox,
        QSpinBox, QProgressBar, QTextEdit, QHeaderView, QDialog,
        QListWidget, QListWidgetItem, QSplitter, QStatusBar, QScrollArea
    )
    from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QThread, QSize, QObject
    from PyQt5.QtGui import QFont, QColor, QIcon, QBrush
    from PyQt5.QtCore import QPointF
except ImportError as e:
    print(f"PyQt5 导入失败: {e}")
    print("正在尝试安装 PyQt5...")
    try:
        subprocess.check_call([sys.executable, "-m", "pip", "install", "-q", "PyQt5"])
        # 重新导入
        from PyQt5.QtWidgets import (
            QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
            QTabWidget, QTableWidget, QTableWidgetItem, QPushButton, QLabel,
            QLineEdit, QFileDialog, QMessageBox, QCheckBox, QComboBox,
            QSpinBox, QProgressBar, QTextEdit, QHeaderView, QDialog,
            QListWidget, QListWidgetItem, QSplitter, QStatusBar, QScrollArea
        )
        from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QThread, QSize, QObject
        from PyQt5.QtGui import QFont, QColor, QIcon, QBrush
        from PyQt5.QtCore import QPointF
        print("✓ PyQt5 安装成功")
    except subprocess.CalledProcessError as install_error:
        print(f"✗ PyQt5 安装失败: {install_error}")
        print("\n请手动安装:")
        print("  pip install PyQt5")
        print("  或: sudo apt-get install python3-pyqt5")
        sys.exit(1)
    except ImportError as import_error:
        print(f"✗ PyQt5 仍然无法导入: {import_error}")
        sys.exit(1)


class TopicHealthMonitor(QThread):
    """实时监控话题健康状态"""
    topic_health_updated = pyqtSignal(dict)  # 发送话题健康状态
    
    def __init__(self):
        super().__init__()
        self.running = True
        self.topic_message_count = defaultdict(int)
        self.last_check_time = {}
        self.topic_rates = {}
        
    def get_message_rate(self, topic_name):
        """计算话题的发布频率"""
        try:
            import subprocess
            
            # 先快速检查话题信息（获取发布者数量）
            info_result = subprocess.run(
                ['rostopic', 'info', topic_name],
                capture_output=True,
                text=True,
                timeout=1
            )
            
            # 检查是否有发布者
            if info_result.returncode == 0:
                has_publishers = 'Publishers:' in info_result.stdout
                if not has_publishers or 'Publishers: None' in info_result.stdout:
                    # 没有发布者，直接返回0
                    return 0.0
            
            # 有发布者，使用rostopic hz获取频率
            # 使用-w 1（1个窗口）和较短超时来快速获取结果
            result = subprocess.run(
                ['rostopic', 'hz', topic_name, '-w', '1'],
                capture_output=True,
                text=True,
                timeout=3
            )
            if result.returncode == 0:
                lines = result.stdout.strip().split('\n')
                for line in lines:
                    if 'average rate:' in line:
                        rate_str = line.split('average rate:')[1].strip().split()[0]
                        return float(rate_str)
        except subprocess.TimeoutExpired:
            # 超时说明话题频率很低或没有数据
            return 0.0
        except Exception as e:
            # 其他错误也返回0
            pass
        return 0.0
    
    def run(self):
        """运行话题监控"""
        while self.running:
            try:
                topics = get_topic_list()
                health_status = {}
                
                for topic_info in topics:
                    # 处理不同ROS版本的返回格式
                    if isinstance(topic_info, (list, tuple)):
                        if len(topic_info) >= 2:
                            topic = topic_info[0]
                            msg_type = topic_info[1]
                        else:
                            continue
                    else:
                        continue
                    
                    # 获取话题频率
                    try:
                        rate = self.get_message_rate(topic)
                        is_active = rate > 0.1  # 频率> 0.1 Hz视为活跃
                    except:
                        rate = 0
                        is_active = False
                    
                    health_status[topic] = {
                        'type': msg_type,
                        'status': 'Active' if is_active else 'Inactive',
                        'rate': f"{rate:.2f} Hz" if rate > 0 else "N/A",
                        'color': QColor(144, 238, 144) if is_active else QColor(255, 200, 124),
                        'reliable': is_active
                    }
                
                self.topic_health_updated.emit(health_status)
                
            except Exception as e:
                pass
            
            time.sleep(3)  # 每3秒检查一次
    
    def stop(self):
        """停止监控"""
        self.running = False


class EnhancedTopicSelectorWidget(QWidget):
    """增强的话题选择和健康监控界面"""
    
    def __init__(self):
        super().__init__()
        self.health_monitor = TopicHealthMonitor()
        self.topic_checkboxes = {}
        self.topic_data = {}
        self.init_ui()
        self.health_monitor.topic_health_updated.connect(self.update_topic_health)
        self.health_monitor.start()
    
    def init_ui(self):
        """初始化UI"""
        layout = QVBoxLayout()
        
        # 顶部信息
        info_layout = QHBoxLayout()
        info_label = QLabel("话题监控 - 实时健康检测")
        info_label.setFont(QFont("Arial", 11, QFont.Bold))
        info_layout.addWidget(info_label)
        
        refresh_btn = QPushButton("立即检测")
        refresh_btn.clicked.connect(self.refresh_topics)
        info_layout.addStretch()
        info_layout.addWidget(refresh_btn)
        layout.addLayout(info_layout)
        
        # 话题表格
        self.topic_table = QTableWidget()
        self.topic_table.setColumnCount(5)
        self.topic_table.setHorizontalHeaderLabels(
            ['选择', '话题名称', '消息类型', '发布频率', '状态']
        )
        self.topic_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.topic_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        self.topic_table.horizontalHeader().setSectionResizeMode(2, QHeaderView.Stretch)
        self.topic_table.horizontalHeader().setSectionResizeMode(3, QHeaderView.ResizeToContents)
        self.topic_table.horizontalHeader().setSectionResizeMode(4, QHeaderView.ResizeToContents)
        layout.addWidget(self.topic_table)
        
        # 按钮
        btn_layout = QHBoxLayout()
        select_all_btn = QPushButton("全选")
        select_all_btn.clicked.connect(self.select_all_topics)
        select_all_btn.setMaximumWidth(100)
        
        select_active_btn = QPushButton("仅选活跃")
        select_active_btn.clicked.connect(self.select_active_topics)
        select_active_btn.setMaximumWidth(100)
        
        deselect_all_btn = QPushButton("全不选")
        deselect_all_btn.clicked.connect(self.deselect_all_topics)
        deselect_all_btn.setMaximumWidth(100)
        
        btn_layout.addWidget(select_all_btn)
        btn_layout.addWidget(select_active_btn)
        btn_layout.addWidget(deselect_all_btn)
        btn_layout.addStretch()
        layout.addLayout(btn_layout)
        
        self.setLayout(layout)
    
    def refresh_topics(self):
        """刷新话题列表"""
        try:
            topics_data = get_topic_list()
            
            # get_topic_list() 返回 (publishers, subscribers)
            # 我们只需要发布者列表中的话题
            if isinstance(topics_data, tuple) and len(topics_data) >= 1:
                topics = topics_data[0]  # 获取发布者列表
            else:
                topics = topics_data if topics_data else []
            
            self.topic_table.setRowCount(0)
            self.topic_checkboxes.clear()
            self.topic_data.clear()
            
            if not topics:
                QMessageBox.warning(self, "警告", "未获取到任何话题。请确保ROS节点正在发布话题。")
                return
            
            row_idx = 0
            for topic_info in topics:
                # 处理话题信息格式
                topic = None
                msg_type = None
                
                try:
                    # 每个topic_info是一个元组: (topic_name, message_type, node_list)
                    if isinstance(topic_info, (list, tuple)) and len(topic_info) >= 2:
                        topic = str(topic_info[0]).strip()
                        msg_type = str(topic_info[1]).strip()
                        
                        # 验证话题名
                        if not topic or not topic.startswith('/'):
                            continue
                    else:
                        continue
                except (ValueError, TypeError, AttributeError, IndexError):
                    continue
                
                self.topic_table.insertRow(row_idx)
                
                # 勾选框
                checkbox = QCheckBox()
                self.topic_checkboxes[topic] = checkbox
                self.topic_table.setCellWidget(row_idx, 0, checkbox)
                
                # 话题名称
                name_item = QTableWidgetItem(str(topic))
                name_item.setFlags(name_item.flags() & ~Qt.ItemIsEditable)
                self.topic_table.setItem(row_idx, 1, name_item)
                
                # 消息类型
                type_item = QTableWidgetItem(str(msg_type if msg_type else "unknown"))
                type_item.setFlags(type_item.flags() & ~Qt.ItemIsEditable)
                self.topic_table.setItem(row_idx, 2, type_item)
                
                # 频率（默认）
                rate_item = QTableWidgetItem("检测中...")
                rate_item.setFlags(rate_item.flags() & ~Qt.ItemIsEditable)
                self.topic_table.setItem(row_idx, 3, rate_item)
                
                # 状态（默认）
                status_item = QTableWidgetItem("检测中...")
                status_item.setFlags(status_item.flags() & ~Qt.ItemIsEditable)
                status_item.setBackground(QColor(200, 200, 200))
                self.topic_table.setItem(row_idx, 4, status_item)
                
                self.topic_data[topic] = {'idx': row_idx, 'reliable': False}
                row_idx += 1
                
        except Exception as e:
            QMessageBox.warning(self, "错误", f"获取话题列表失败: {str(e)}\n\n请确保ROS Master正在运行。")
    
    def update_topic_health(self, health_status):
        """更新话题健康状态"""
        for topic, status in health_status.items():
            if topic in self.topic_data:
                idx = self.topic_data[topic]['idx']
                
                # 更新发布频率
                rate_item = self.topic_table.item(idx, 3)
                if rate_item:
                    rate_item.setText(status['rate'])
                
                # 更新状态
                status_item = self.topic_table.item(idx, 4)
                if status_item:
                    status_item.setText(status['status'])
                    status_item.setBackground(status['color'])
                
                self.topic_data[topic]['reliable'] = status['reliable']
    
    def select_all_topics(self):
        """全选"""
        for checkbox in self.topic_checkboxes.values():
            checkbox.setChecked(True)
    
    def select_active_topics(self):
        """仅选择活跃的话题"""
        for topic, is_active_data in self.topic_data.items():
            if is_active_data['reliable']:
                self.topic_checkboxes[topic].setChecked(True)
            else:
                self.topic_checkboxes[topic].setChecked(False)
    
    def deselect_all_topics(self):
        """全不选"""
        for checkbox in self.topic_checkboxes.values():
            checkbox.setChecked(False)
    
    def get_selected_topics(self):
        """获取选中的话题列表"""
        selected = []
        for topic, checkbox in self.topic_checkboxes.items():
            if checkbox.isChecked():
                selected.append(topic)
        return selected
    
    def get_reliability_info(self):
        """获取话题可靠性信息"""
        info = {}
        for topic, data in self.topic_data.items():
            info[topic] = data['reliable']
        return info


class EnhancedRecordingWidget(QWidget):
    """增强的录制控制界面"""
    
    def __init__(self, topic_selector):
        super().__init__()
        self.topic_selector = topic_selector
        self.recording_process = None
        self.is_recording = False
        self.bag_start_time = None
        self.recording_stats = {}
        self.init_ui()
    
    def init_ui(self):
        """初始化UI"""
        layout = QVBoxLayout()
        
        # 快速配置
        quick_layout = QHBoxLayout()
        quick_layout.addWidget(QLabel("输出路径:"))
        self.folder_input = QLineEdit()
        self.folder_input.setText(str(Path.home() / "rosbag_recordings"))
        browse_btn = QPushButton("浏览")
        browse_btn.setMaximumWidth(80)
        browse_btn.clicked.connect(self.browse_folder)
        quick_layout.addWidget(self.folder_input)
        quick_layout.addWidget(browse_btn)
        layout.addLayout(quick_layout)
        
        # 前缀配置
        prefix_layout = QHBoxLayout()
        prefix_layout.addWidget(QLabel("文件前缀:"))
        self.prefix_input = QLineEdit()
        self.prefix_input.setText("recording_")
        self.prefix_input.setMaximumWidth(200)
        prefix_layout.addWidget(self.prefix_input)
        prefix_layout.addStretch()
        layout.addLayout(prefix_layout)
        
        # 录制统计
        stats_layout = QHBoxLayout()
        stats_layout.addWidget(QLabel("录制时长:"))
        self.duration_label = QLabel("00:00:00")
        self.duration_label.setFont(QFont("Courier", 10, QFont.Bold))
        self.duration_label.setMinimumWidth(100)
        stats_layout.addWidget(self.duration_label)
        
        stats_layout.addSpacing(50)
        stats_layout.addWidget(QLabel("文件大小:"))
        self.size_label = QLabel("0 MB")
        self.size_label.setFont(QFont("Courier", 10, QFont.Bold))
        stats_layout.addWidget(self.size_label)
        stats_layout.addStretch()
        layout.addLayout(stats_layout)
        
        # 状态指示
        status_layout = QHBoxLayout()
        status_layout.addWidget(QLabel("状态:"))
        self.status_label = QLabel("就绪")
        self.status_label.setStyleSheet("color: blue; font-weight: bold;")
        status_layout.addWidget(self.status_label)
        status_layout.addStretch()
        layout.addLayout(status_layout)
        
        # 进度条
        self.progress_bar = QProgressBar()
        self.progress_bar.setVisible(False)
        layout.addWidget(self.progress_bar)
        
        # 控制按钮
        btn_layout = QHBoxLayout()
        self.start_btn = QPushButton("▶ 开始录制")
        self.start_btn.clicked.connect(self.start_recording)
        self.start_btn.setMinimumHeight(40)
        
        self.stop_btn = QPushButton("■ 停止录制")
        self.stop_btn.clicked.connect(self.stop_recording)
        self.stop_btn.setEnabled(False)
        self.stop_btn.setMinimumHeight(40)
        
        btn_layout.addWidget(self.start_btn)
        btn_layout.addWidget(self.stop_btn)
        btn_layout.addStretch()
        layout.addLayout(btn_layout)
        
        # 文件列表
        layout.addWidget(QLabel("已录制的文件:"))
        self.file_list = QListWidget()
        self.file_list.itemSelectionChanged.connect(self.on_file_selected)
        layout.addWidget(self.file_list)
        
        # 定时器更新录制统计
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_recording_stats)
        
        self.setLayout(layout)
    
    def browse_folder(self):
        """浏览文件夹"""
        folder = QFileDialog.getExistingDirectory(self, "选择文件夹")
        if folder:
            self.folder_input.setText(folder)
    
    def start_recording(self):
        """开始录制"""
        if self.is_recording:
            QMessageBox.warning(self, "警告", "正在录制中")
            return
        
        selected_topics = self.topic_selector.get_selected_topics()
        if not selected_topics:
            QMessageBox.warning(self, "警告", "请先在'话题监控'标签页选择要录制的话题")
            return
        
        # 创建输出文件夹
        output_dir = Path(self.folder_input.text())
        output_dir.mkdir(parents=True, exist_ok=True)
        
        # 生成文件名
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        bag_filename = f"{self.prefix_input.text()}{timestamp}.bag"
        self.bag_path = output_dir / bag_filename
        
        try:
            # 构建rosbag命令
            cmd = ['rosbag', 'record', '-O', str(self.bag_path)] + selected_topics
            self.recording_process = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            self.is_recording = True
            self.bag_start_time = time.time()
            
            self.status_label.setText("正在录制中...")
            self.status_label.setStyleSheet("color: green; font-weight: bold;")
            self.start_btn.setEnabled(False)
            self.stop_btn.setEnabled(True)
            
            self.timer.start(1000)  # 每秒更新统计
            
            QMessageBox.information(
                self, "成功", 
                f"开始录制到:\n{self.bag_path}\n\n选中话题数: {len(selected_topics)}"
            )
        except Exception as e:
            QMessageBox.critical(self, "错误", f"启动录制失败:\n{str(e)}")
            self.is_recording = False
    
    def stop_recording(self):
        """停止录制"""
        if not self.is_recording:
            return
        
        try:
            self.recording_process.terminate()
            self.recording_process.wait(timeout=5)
            self.is_recording = False
            self.timer.stop()
            
            self.status_label.setText("已停止")
            self.status_label.setStyleSheet("color: red; font-weight: bold;")
            self.start_btn.setEnabled(True)
            self.stop_btn.setEnabled(False)
            
            self.refresh_file_list()
            
            QMessageBox.information(
                self, "成功", 
                f"录制已停止\n\n文件: {self.bag_path.name}\n大小: {self.get_file_size()}"
            )
        except Exception as e:
            QMessageBox.critical(self, "错误", f"停止录制失败:\n{str(e)}")
    
    def update_recording_stats(self):
        """更新录制统计信息"""
        if self.is_recording and self.bag_start_time:
            elapsed = int(time.time() - self.bag_start_time)
            hours, remainder = divmod(elapsed, 3600)
            minutes, seconds = divmod(remainder, 60)
            self.duration_label.setText(f"{hours:02d}:{minutes:02d}:{seconds:02d}")
            
            if os.path.exists(self.bag_path):
                size_mb = os.path.getsize(self.bag_path) / (1024 * 1024)
                self.size_label.setText(f"{size_mb:.1f} MB")
    
    def get_file_size(self):
        """获取文件大小"""
        if os.path.exists(self.bag_path):
            size_mb = os.path.getsize(self.bag_path) / (1024 * 1024)
            return f"{size_mb:.2f} MB"
        return "N/A"
    
    def on_file_selected(self):
        """文件被选中"""
        selected_items = self.file_list.selectedItems()
        if selected_items:
            item = selected_items[0]
            file_path = item.data(Qt.UserRole)
            if os.path.exists(file_path):
                size_mb = os.path.getsize(file_path) / (1024 * 1024)
                print(f"Selected: {Path(file_path).name} ({size_mb:.2f} MB)")
    
    def refresh_file_list(self):
        """刷新文件列表"""
        self.file_list.clear()
        output_dir = Path(self.folder_input.text())
        if output_dir.exists():
            bag_files = list(output_dir.glob("*.bag"))
            for bag_file in sorted(bag_files, reverse=True):
                size_mb = bag_file.stat().st_size / (1024 * 1024)
                item_text = f"{bag_file.name} ({size_mb:.1f} MB)"
                item = QListWidgetItem(item_text)
                item.setData(Qt.UserRole, str(bag_file))
                self.file_list.addItem(item)


class EnhancedAnalysisWidget(QWidget):
    """增强的数据分析界面"""
    
    def __init__(self):
        super().__init__()
        self.init_ui()
    
    def init_ui(self):
        """初始化UI"""
        layout = QVBoxLayout()
        
        # Bag文件选择
        bag_layout = QHBoxLayout()
        bag_layout.addWidget(QLabel("Bag文件:"))
        self.bag_input = QLineEdit()
        browse_bag_btn = QPushButton("浏览")
        browse_bag_btn.setMaximumWidth(80)
        browse_bag_btn.clicked.connect(self.browse_bag_file)
        bag_layout.addWidget(self.bag_input)
        bag_layout.addWidget(browse_bag_btn)
        layout.addLayout(bag_layout)
        
        # 参考轨迹选择
        ref_layout = QHBoxLayout()
        ref_layout.addWidget(QLabel("参考轨迹:"))
        self.ref_combo = QComboBox()
        self.ref_combo.addItems([
            '/dynamic_person/pose_py',
            '/dynamic_sphere/pose_py',
            '/obj_states_pose',
            '/ball_tracking_pose',
            '/dynamic_detector_positions',
            '/dynamic_detector_positions_vel',
            '/dynamic_obstacles/pose_py'
        ])
        ref_layout.addWidget(self.ref_combo)
        ref_layout.addStretch()
        layout.addLayout(ref_layout)
        
        # 要比较的轨迹
        compare_layout = QVBoxLayout()
        compare_layout.addWidget(QLabel("选择要比较的轨迹:"))
        self.trajectory_checks = {}
        trajectories = [
            '/dynamic_sphere/pose_py',
            '/obj_states_pose',
            '/ball_tracking_pose',
            '/dynamic_detector_positions',
            '/dynamic_detector_positions_vel',
            '/dynamic_person/pose_py',
            '/dynamic_obstacles/pose_py'
        ]
        for traj in trajectories:
            cb = QCheckBox(traj)
            # 默认选中除了person之外的所有轨迹（包括detector）
            if traj != '/dynamic_person/pose_py':
                cb.setChecked(True)
            self.trajectory_checks[traj] = cb
            compare_layout.addWidget(cb)
        layout.addLayout(compare_layout)
        
        # 分析选项
        analysis_layout = QVBoxLayout()
        analysis_layout.addWidget(QLabel("分析选项:"))
        
        self.align_check = QCheckBox("对齐轨迹")
        self.align_check.setChecked(True)
        analysis_layout.addWidget(self.align_check)
        
        self.full_check = QCheckBox("完整检查")
        self.full_check.setChecked(True)
        analysis_layout.addWidget(self.full_check)
        
        self.plot_check = QCheckBox("绘制图表")
        self.plot_check.setChecked(True)
        analysis_layout.addWidget(self.plot_check)
        
        layout.addLayout(analysis_layout)
        
        # 控制按钮
        btn_layout = QHBoxLayout()
        convert_btn = QPushButton("转换为TUM格式")
        convert_btn.clicked.connect(self.convert_to_tum)
        convert_btn.setMinimumHeight(35)
        
        analyze_btn = QPushButton("开始分析")
        analyze_btn.clicked.connect(self.analyze_trajectories)
        analyze_btn.setMinimumHeight(35)
        
        btn_layout.addWidget(convert_btn)
        btn_layout.addWidget(analyze_btn)
        btn_layout.addStretch()
        layout.addLayout(btn_layout)
        
        # 输出文本
        layout.addWidget(QLabel("分析结果:"))
        self.output_text = QTextEdit()
        self.output_text.setReadOnly(True)
        self.output_text.setFont(QFont("Courier", 9))
        layout.addWidget(self.output_text)
        
        self.setLayout(layout)
    
    def browse_bag_file(self):
        """浏览bag文件"""
        # 默认打开 rosbag_recordings 目录
        default_dir = str(Path.home() / "rosbag_recordings")
        if not os.path.exists(default_dir):
            default_dir = str(Path.home())
        
        file_path, _ = QFileDialog.getOpenFileName(
            self, "选择Bag文件", default_dir, "Bag Files (*.bag)"
        )
        if file_path:
            self.bag_input.setText(file_path)
    
    def convert_to_tum(self):
        """转换为TUM格式"""
        bag_file = self.bag_input.text()
        if not bag_file or not os.path.exists(bag_file):
            QMessageBox.warning(self, "警告", "请选择有效的Bag文件")
            return
        
        selected_trajectories = [
            traj for traj, cb in self.trajectory_checks.items() if cb.isChecked()
        ]
        
        if not selected_trajectories:
            QMessageBox.warning(self, "警告", "请选择至少一条轨迹")
            return
        
        try:
            self.output_text.setText("正在转换...")
            QApplication.processEvents()
            
            # 获取 rosbag_recordings 目录
            output_dir = Path.home() / "rosbag_recordings"
            output_dir.mkdir(parents=True, exist_ok=True)
            
            # 获取bag文件的名称（不含路径和扩展名）
            bag_basename = Path(bag_file).stem  # 例如：recording_20250105_120000
            
            # 创建临时目录用于转换
            temp_convert_dir = output_dir / f"temp_{bag_basename}"
            temp_convert_dir.mkdir(parents=True, exist_ok=True)
            
            # 构建evo_traj命令，输出到临时目录
            cmd = ['evo_traj', 'bag', bag_file] + selected_trajectories + ['--save_as_tum']
            
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=60, cwd=str(temp_convert_dir))
            
            if result.returncode != 0:
                self.output_text.setText(f"转换失败!\n\n{result.stderr}")
                QMessageBox.critical(self, "错误", f"转换失败:\n{result.stderr}")
                return
            
            # 将生成的TUM文件重命名并移到输出目录
            renamed_files = []
            for traj in selected_trajectories:
                # 原始文件名：话题名转换为文件名
                original_filename = traj.strip('/').replace('/', '_') + '.tum'
                original_path = temp_convert_dir / original_filename
                
                if original_path.exists():
                    # 新文件名：包含bag文件名和话题名
                    new_filename = f"{bag_basename}_{traj.strip('/').replace('/', '_')}.tum"
                    new_path = output_dir / new_filename
                    
                    # 移动并重命名文件
                    original_path.rename(new_path)
                    renamed_files.append(new_filename)
            
            # 删除临时目录
            import shutil
            shutil.rmtree(temp_convert_dir)
            
            output_text = f"转换完成!\n\nTUM文件已保存到: {output_dir}\n\n转换的文件:\n"
            for filename in renamed_files:
                output_text += f"  ✓ {filename}\n"
            
            self.output_text.setText(output_text)
            QMessageBox.information(self, "成功", 
                f"轨迹已转换为TUM格式\n\n保存位置: {output_dir}\n\n转换了 {len(renamed_files)} 个文件")
            
        except subprocess.TimeoutExpired:
            self.output_text.setText("转换超时（60秒）")
            QMessageBox.critical(self, "错误", "转换超时，数据可能过大")
        except Exception as e:
            self.output_text.setText(f"转换出错: {str(e)}")
            QMessageBox.critical(self, "错误", f"转换失败:\n{str(e)}")
    
    def analyze_trajectories(self):
        """分析轨迹"""
        bag_file = self.bag_input.text()
        if not bag_file or not os.path.exists(bag_file):
            QMessageBox.warning(self, "警告", "请选择有效的Bag文件")
            return
        
        selected_trajectories = [
            traj for traj, cb in self.trajectory_checks.items() if cb.isChecked()
        ]
        ref_trajectory = self.ref_combo.currentText()
        
        if not selected_trajectories:
            QMessageBox.warning(self, "警告", "请选择至少一条轨迹")
            return
        
        # 首先检查bag文件中的话题
        try:
            import rosbag
            bag = rosbag.Bag(bag_file)
            topics_in_bag = set(bag.get_type_and_topic_info()[1].keys())
            bag.close()
            
            # 检查所有选中的轨迹是否都在bag文件中
            missing_trajectories = [t for t in selected_trajectories if t not in topics_in_bag]
            if missing_trajectories:
                available_topics = '\n  '.join(sorted(topics_in_bag))
                QMessageBox.warning(self, "警告", 
                    f"以下轨迹不在bag文件中:\n  " + '\n  '.join(missing_trajectories) + 
                    f"\n\nbag文件中实际存在的话题:\n  {available_topics}" +
                    f"\n\n请选择存在于bag文件中的轨迹。")
                return
            
            # 检查参考轨迹是否在bag文件中
            if ref_trajectory not in topics_in_bag:
                self.output_text.setText(f"⚠ 参考轨迹 '{ref_trajectory}' 不在bag文件中\n")
                self.output_text.append(f"bag文件中的话题: {', '.join(sorted(topics_in_bag))}\n\n")
                
                # 尝试自动选择参考轨迹
                # 优先选择选中的轨迹中的第一个作为参考
                if selected_trajectories:
                    auto_ref = selected_trajectories[0]
                    self.output_text.append(f"✓ 自动使用第一个选中的轨迹作为参考: {auto_ref}\n\n")
                    ref_trajectory = auto_ref
                else:
                    QMessageBox.warning(self, "警告", 
                        f"参考轨迹 '{ref_trajectory}' 不在bag文件中。\n\n"
                        f"请重新选择轨迹或参考轨迹。")
                    return
                
        except Exception as e:
            self.output_text.setText(f"✗ 检查bag文件失败: {str(e)}")
            return
        
        try:
            self.output_text.setText("正在分析轨迹...\n\n")
            QApplication.processEvents()
            
            # 获取输出目录
            output_dir = Path.home() / "rosbag_recordings"
            output_dir.mkdir(parents=True, exist_ok=True)
            original_cwd = os.getcwd()
            
            # 首先尝试转换为TUM格式
            self.output_text.append("第1步: 转换轨迹为TUM格式...")
            QApplication.processEvents()
            
            # 获取bag文件的名称（不含路径和扩展名）
            bag_basename = Path(bag_file).stem
            
            # 检查TUM文件是否已存在
            tum_exists = True
            for traj in selected_trajectories:
                # 新文件名：包含bag文件名和话题名
                tum_filename = f"{bag_basename}_{traj.strip('/').replace('/', '_')}.tum"
                tum_path = output_dir / tum_filename
                if not tum_path.exists():
                    tum_exists = False
                    break
            
            if not tum_exists:
                self.output_text.append("TUM文件不存在，正在转换...")
                QApplication.processEvents()
                
                # 创建临时目录用于转换
                import shutil
                temp_convert_dir = output_dir / f"temp_{bag_basename}"
                temp_convert_dir.mkdir(parents=True, exist_ok=True)
                
                try:
                    # 转换为TUM格式
                    convert_cmd = ['evo_traj', 'bag', bag_file] + selected_trajectories + ['--save_as_tum']
                    
                    convert_result = subprocess.run(
                        convert_cmd, 
                        capture_output=True, 
                        text=True, 
                        timeout=120,  # 增加超时时间到120秒
                        cwd=str(temp_convert_dir)
                    )
                    
                    if convert_result.returncode != 0:
                        self.output_text.append(f"转换失败: {convert_result.stderr}")
                        shutil.rmtree(temp_convert_dir)
                        return
                    
                    # 将生成的TUM文件重命名并移到输出目录
                    for traj in selected_trajectories:
                        original_filename = traj.strip('/').replace('/', '_') + '.tum'
                        original_path = temp_convert_dir / original_filename
                        
                        if original_path.exists():
                            new_filename = f"{bag_basename}_{traj.strip('/').replace('/', '_')}.tum"
                            new_path = output_dir / new_filename
                            original_path.rename(new_path)
                    
                    # 删除临时目录
                    shutil.rmtree(temp_convert_dir)
                    
                except subprocess.TimeoutExpired:
                    self.output_text.append("转换超时（120秒），可能是数据过大")
                    if temp_convert_dir.exists():
                        shutil.rmtree(temp_convert_dir)
                    QMessageBox.critical(self, "错误", "TUM转换超时，请稍后重试")
                    return
                except Exception as e:
                    self.output_text.append(f"转换出错: {str(e)}")
                    if temp_convert_dir.exists():
                        shutil.rmtree(temp_convert_dir)
                    return
            else:
                self.output_text.append("✓ TUM文件已存在，跳过转换\n")
            
            self.output_text.append("✓ 轨迹已转换\n")
            
            # 第2步：分析轨迹 - 使用TUM文件
            self.output_text.append("第2步: 执行轨迹分析...\n")
            QApplication.processEvents()
            
            # 获取对应的TUM文件路径
            tum_files = []
            for traj in selected_trajectories:
                tum_filename = f"{bag_basename}_{traj.strip('/').replace('/', '_')}.tum"
                tum_path = output_dir / tum_filename
                if tum_path.exists():
                    tum_files.append(str(tum_path))
                else:
                    self.output_text.append(f"✗ TUM文件不存在: {tum_filename}\n")
                    return
            
            # 获取参考TUM文件
            ref_tum_filename = f"{bag_basename}_{ref_trajectory.strip('/').replace('/', '_')}.tum"
            ref_tum_path = output_dir / ref_tum_filename
            if not ref_tum_path.exists():
                self.output_text.append(f"✗ 参考TUM文件不存在: {ref_tum_filename}\n")
                return
            
            # 构建使用TUM文件的分析命令
            cmd = ['evo_traj', 'tum'] + tum_files + [
                '--ref', str(ref_tum_path),
                '-v'  # verbose模式
            ]
            
            # 只在用户明确选择时使用对齐
            if self.align_check.isChecked():
                cmd.append('-a')
            
            if self.full_check.isChecked():
                cmd.append('--full_check')
            
            if self.plot_check.isChecked():
                cmd.extend(['--plot', '--plot_mode', 'xyz'])
            
            # 执行分析
            self.output_text.append(f"执行命令: {' '.join(cmd)}\n")
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=120, cwd=str(output_dir))
            
            if result.returncode == 0:
                self.output_text.append("✓ 分析完成！\n")
                if result.stdout:
                    self.output_text.append(result.stdout)
                QMessageBox.information(self, "成功", "轨迹分析完成！\n\n请查看弹出的图表窗口。")
            else:
                error_msg = result.stderr + "\n" + result.stdout
                self.output_text.append(f"\n✗ 分析失败 (返回码: {result.returncode})\n")
                self.output_text.append("错误信息:\n")
                self.output_text.append(error_msg + "\n")
                
                # 处理特定错误
                if "Degenerate covariance" in error_msg or "Umeyama alignment" in error_msg:
                    self.output_text.append("\n可能原因:\n")
                    self.output_text.append("1. 轨迹数据点不足\n")
                    self.output_text.append("2. 轨迹点分布过于集中\n")
                    self.output_text.append("3. 轨迹缺乏足够的运动变化\n")
                    self.output_text.append("\n建议:\n")
                    self.output_text.append("• 取消勾选'对齐轨迹'选项\n")
                    self.output_text.append("• 确保轨迹数据充分\n")
                    self.output_text.append("• 检查参考轨迹是否正确\n")
                    QMessageBox.warning(self, "分析失败", 
                        "轨迹对齐失败。\n\n可能是轨迹数据不足或缺乏运动变化。\n\n"
                        "建议:\n"
                        "1. 取消勾选'对齐轨迹'选项重试\n"
                        "2. 确保录制了足够长的轨迹\n"
                        "3. 检查参考轨迹设置是否正确")
                elif "No data loaded" in error_msg or "Empty trajectory" in error_msg:
                    self.output_text.append("\n可能原因: TUM文件为空或没有数据\n")
                    self.output_text.append("建议:\n")
                    self.output_text.append("• 检查选中的轨迹是否有数据\n")
                    self.output_text.append("• 确保参考轨迹也有数据\n")
                    self.output_text.append("• 尝试重新转换TUM文件\n")
                    QMessageBox.warning(self, "分析失败", 
                        "轨迹数据为空。\n\n建议:\n"
                        "1. 确保选中的轨迹有数据\n"
                        "2. 检查参考轨迹设置\n"
                        "3. 尝试重新转换TUM文件")
                else:
                    self.output_text.append("\n详细错误信息已显示上方\n")
                    QMessageBox.critical(self, "分析失败", f"轨迹分析出错:\n\n{error_msg[:500]}")
                
        except subprocess.TimeoutExpired:
            self.output_text.append("✗ 分析超时（120秒）")
            QMessageBox.critical(self, "错误", "分析超时，数据可能过大。")
        except Exception as e:
            self.output_text.append(f"✗ 执行出错: {str(e)}\n")
            QMessageBox.critical(self, "错误", f"分析失败:\n{str(e)}")


class TrajectoryManagerAdvancedGUI(QMainWindow):
    """主窗口"""
    
    def __init__(self):
        super().__init__()
        self.setWindowTitle("ROS轨迹录制分析管理工具 (高级版)")
        self.setGeometry(100, 100, 1300, 900)
        
        # 创建中心窗口
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        
        layout = QVBoxLayout()
        
        # 标题
        title = QLabel("ROS动态物体跟踪 - 数据录制与分析平台 (高级版)")
        title_font = QFont("Arial", 14, QFont.Bold)
        title.setFont(title_font)
        layout.addWidget(title)
        
        # 创建标签页
        self.tabs = QTabWidget()
        
        # 话题监控标签页
        self.topic_selector = EnhancedTopicSelectorWidget()
        self.tabs.addTab(self.topic_selector, "📊 话题监控")
        
        # 录制标签页
        self.recording_widget = EnhancedRecordingWidget(self.topic_selector)
        self.tabs.addTab(self.recording_widget, "📝 录制管理")
        
        # 分析标签页
        self.analysis_widget = EnhancedAnalysisWidget()
        self.tabs.addTab(self.analysis_widget, "📈 轨迹分析")
        
        layout.addWidget(self.tabs)
        
        # 状态栏
        self.statusBar().showMessage("就绪")
        
        central_widget.setLayout(layout)
        
        # 初始化话题列表
        self.topic_selector.refresh_topics()


def main():
    # 初始化ROS节点
    try:
        rospy.init_node('trajectory_manager_gui', anonymous=True)
    except rospy.exceptions.ROSException:
        pass
    except Exception:
        pass
    
    app = QApplication(sys.argv)
    gui = TrajectoryManagerAdvancedGUI()
    gui.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
