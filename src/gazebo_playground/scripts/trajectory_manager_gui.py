#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os
import subprocess
import threading
import json
from datetime import datetime
from pathlib import Path

import rospy
from rostopic import get_topic_list

try:
    from PyQt5.QtWidgets import (
        QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
        QTabWidget, QTableWidget, QTableWidgetItem, QPushButton, QLabel,
        QLineEdit, QFileDialog, QMessageBox, QCheckBox, QComboBox,
        QSpinBox, QProgressBar, QTextEdit, QHeaderView, QDialog,
        QListWidget, QListWidgetItem, QSplitter, QStatusBar
    )
    from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QThread, QSize
    from PyQt5.QtGui import QFont, QColor, QIcon
    from PyQt5.QtChart import QChart, QChartView, QLineSeries
    from PyQt5.QtCore import QPointF
except ImportError:
    print("PyQt5 not installed. Installing...")
    subprocess.check_call([sys.executable, "-m", "pip", "install", "PyQt5"])
    from PyQt5.QtWidgets import *
    from PyQt5.QtCore import Qt, QTimer, pyqtSignal, QThread, QSize
    from PyQt5.QtGui import QFont, QColor, QIcon


class TopicMonitor(QThread):
    """监控ROS话题的线程"""
    topic_updated = pyqtSignal(dict)
    
    def __init__(self):
        super().__init__()
        self.topic_stats = {}
        self.last_msg_count = {}
        self.running = True
        
    def run(self):
        """运行话题监控"""
        while self.running:
            try:
                topics = get_topic_list()
                current_stats = {}
                
                for topic, msg_type in topics:
                    if topic not in self.last_msg_count:
                        self.last_msg_count[topic] = 0
                    
                    # 尝试获取话题的消息计数
                    try:
                        # 简单的频率估计方式
                        current_stats[topic] = {
                            'type': msg_type,
                            'status': 'OK',
                            'last_update': datetime.now().isoformat()
                        }
                    except:
                        current_stats[topic] = {
                            'type': msg_type,
                            'status': 'Unknown',
                            'last_update': datetime.now().isoformat()
                        }
                
                self.topic_stats = current_stats
                self.topic_updated.emit(current_stats)
            except Exception as e:
                pass
            
            self.msleep(1000)  # 每秒更新一次
    
    def stop(self):
        """停止监控"""
        self.running = False


class TopicSelectorWidget(QWidget):
    """话题选择和监控界面"""
    
    def __init__(self):
        super().__init__()
        self.topic_monitor = TopicMonitor()
        self.topic_checkboxes = {}
        self.init_ui()
        self.topic_monitor.topic_updated.connect(self.update_topic_list)
        self.topic_monitor.start()
    
    def init_ui(self):
        """初始化UI"""
        layout = QVBoxLayout()
        
        # 顶部信息
        info_layout = QHBoxLayout()
        info_layout.addWidget(QLabel("话题监控 - 实时检测"))
        refresh_btn = QPushButton("刷新话题列表")
        refresh_btn.clicked.connect(self.refresh_topics)
        info_layout.addStretch()
        info_layout.addWidget(refresh_btn)
        layout.addLayout(info_layout)
        
        # 话题表格
        self.topic_table = QTableWidget()
        self.topic_table.setColumnCount(4)
        self.topic_table.setHorizontalHeaderLabels(['选择', '话题名称', '消息类型', '状态'])
        self.topic_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.topic_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        self.topic_table.horizontalHeader().setSectionResizeMode(2, QHeaderView.Stretch)
        self.topic_table.horizontalHeader().setSectionResizeMode(3, QHeaderView.ResizeToContents)
        layout.addWidget(self.topic_table)
        
        # 按钮
        btn_layout = QHBoxLayout()
        select_all_btn = QPushButton("全选")
        select_all_btn.clicked.connect(self.select_all_topics)
        deselect_all_btn = QPushButton("全不选")
        deselect_all_btn.clicked.connect(self.deselect_all_topics)
        btn_layout.addWidget(select_all_btn)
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
            
            if not topics:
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
                
                # 状态
                status_item = QTableWidgetItem("活跃")
                status_item.setFlags(status_item.flags() & ~Qt.ItemIsEditable)
                status_item.setBackground(QColor(144, 238, 144))  # 浅绿色
                self.topic_table.setItem(row_idx, 3, status_item)
                
                row_idx += 1
        except Exception as e:
            QMessageBox.warning(self, "错误", f"获取话题列表失败: {str(e)}\n\n请确保ROS Master正在运行。")
    
    def update_topic_list(self, stats):
        """更新话题列表状态"""
        # 这个函数在话题监控器更新时调用
        pass
    
    def select_all_topics(self):
        """全选"""
        for checkbox in self.topic_checkboxes.values():
            checkbox.setChecked(True)
    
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


class RecordingWidget(QWidget):
    """录制控制界面"""
    
    def __init__(self, topic_selector):
        super().__init__()
        self.topic_selector = topic_selector
        self.recording_process = None
        self.is_recording = False
        self.bag_files = []
        self.init_ui()
    
    def init_ui(self):
        """初始化UI"""
        layout = QVBoxLayout()
        
        # 录制配置
        config_layout = QHBoxLayout()
        config_layout.addWidget(QLabel("记录文件夹:"))
        self.folder_input = QLineEdit()
        self.folder_input.setText(str(Path.home() / "rosbag_recordings"))
        browse_btn = QPushButton("浏览...")
        browse_btn.clicked.connect(self.browse_folder)
        config_layout.addWidget(self.folder_input)
        config_layout.addWidget(browse_btn)
        layout.addLayout(config_layout)
        
        # 文件名前缀
        prefix_layout = QHBoxLayout()
        prefix_layout.addWidget(QLabel("文件名前缀:"))
        self.prefix_input = QLineEdit()
        self.prefix_input.setText("recording_")
        prefix_layout.addWidget(self.prefix_input)
        layout.addLayout(prefix_layout)
        
        # 录制状态
        status_layout = QHBoxLayout()
        status_layout.addWidget(QLabel("录制状态:"))
        self.status_label = QLabel("未启动")
        self.status_label.setStyleSheet("color: red; font-weight: bold;")
        status_layout.addWidget(self.status_label)
        status_layout.addStretch()
        layout.addLayout(status_layout)
        
        # 进度条
        self.progress_bar = QProgressBar()
        self.progress_bar.setVisible(False)
        layout.addWidget(self.progress_bar)
        
        # 控制按钮
        btn_layout = QHBoxLayout()
        self.start_btn = QPushButton("开始录制")
        self.start_btn.clicked.connect(self.start_recording)
        self.stop_btn = QPushButton("停止录制")
        self.stop_btn.clicked.connect(self.stop_recording)
        self.stop_btn.setEnabled(False)
        btn_layout.addWidget(self.start_btn)
        btn_layout.addWidget(self.stop_btn)
        btn_layout.addStretch()
        layout.addLayout(btn_layout)
        
        # 已录制文件列表
        layout.addWidget(QLabel("已录制的文件:"))
        self.file_list = QListWidget()
        layout.addWidget(self.file_list)
        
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
            QMessageBox.warning(self, "警告", "请选择至少一个话题")
            return
        
        # 创建输出文件夹
        output_dir = Path(self.folder_input.text())
        output_dir.mkdir(parents=True, exist_ok=True)
        
        # 生成文件名
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        bag_filename = f"{self.prefix_input.text()}{timestamp}.bag"
        bag_path = output_dir / bag_filename
        
        try:
            # 构建rosbag命令
            cmd = ['rosbag', 'record', '-O', str(bag_path)] + selected_topics
            self.recording_process = subprocess.Popen(cmd)
            self.is_recording = True
            
            self.status_label.setText("录制中...")
            self.status_label.setStyleSheet("color: green; font-weight: bold;")
            self.start_btn.setEnabled(False)
            self.stop_btn.setEnabled(True)
            
            QMessageBox.information(self, "成功", f"开始录制到: {bag_path}")
        except Exception as e:
            QMessageBox.critical(self, "错误", f"启动录制失败: {str(e)}")
            self.is_recording = False
    
    def stop_recording(self):
        """停止录制"""
        if not self.is_recording:
            return
        
        try:
            self.recording_process.terminate()
            self.recording_process.wait(timeout=5)
            self.is_recording = False
            
            self.status_label.setText("已停止")
            self.status_label.setStyleSheet("color: red; font-weight: bold;")
            self.start_btn.setEnabled(True)
            self.stop_btn.setEnabled(False)
            
            # 刷新文件列表
            self.refresh_file_list()
            
            QMessageBox.information(self, "成功", "录制已停止")
        except Exception as e:
            QMessageBox.critical(self, "错误", f"停止录制失败: {str(e)}")
    
    def refresh_file_list(self):
        """刷新文件列表"""
        self.file_list.clear()
        output_dir = Path(self.folder_input.text())
        if output_dir.exists():
            bag_files = list(output_dir.glob("*.bag"))
            for bag_file in sorted(bag_files, reverse=True):
                item = QListWidgetItem(bag_file.name)
                item.setData(Qt.UserRole, str(bag_file))
                self.file_list.addItem(item)


class AnalysisWidget(QWidget):
    """数据分析界面"""
    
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
        browse_bag_btn = QPushButton("浏览...")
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
            '/dynamic_person/pose_py',
            '/dynamic_obstacles/pose_py'
        ]
        for traj in trajectories:
            cb = QCheckBox(traj)
            if traj != '/dynamic_person/pose_py':
                cb.setChecked(True)
            self.trajectory_checks[traj] = cb
            compare_layout.addWidget(cb)
        layout.addLayout(compare_layout)
        
        # 输出选项
        output_layout = QHBoxLayout()
        output_layout.addWidget(QLabel("输出格式:"))
        self.output_format = QComboBox()
        self.output_format.addItems(['TUM', 'KITTI', 'EuRoC'])
        output_layout.addWidget(self.output_format)
        output_layout.addStretch()
        layout.addLayout(output_layout)
        
        # 控制按钮
        btn_layout = QHBoxLayout()
        convert_btn = QPushButton("转换为TUM格式")
        convert_btn.clicked.connect(self.convert_to_tum)
        analyze_btn = QPushButton("开始分析")
        analyze_btn.clicked.connect(self.analyze_trajectories)
        btn_layout.addWidget(convert_btn)
        btn_layout.addWidget(analyze_btn)
        btn_layout.addStretch()
        layout.addLayout(btn_layout)
        
        # 输出文本
        layout.addWidget(QLabel("分析结果:"))
        self.output_text = QTextEdit()
        self.output_text.setReadOnly(True)
        layout.addWidget(self.output_text)
        
        self.setLayout(layout)
    
    def browse_bag_file(self):
        """浏览bag文件"""
        file_path, _ = QFileDialog.getOpenFileName(self, "选择Bag文件", "", "Bag Files (*.bag)")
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
            # 构建evo_traj命令
            cmd = ['evo_traj', 'bag', bag_file] + selected_trajectories + ['--save_as_tum']
            
            result = subprocess.run(cmd, capture_output=True, text=True)
            self.output_text.setText(f"转换完成!\n\n{result.stdout}\n{result.stderr}")
            
            QMessageBox.information(self, "成功", "轨迹已转换为TUM格式")
        except Exception as e:
            QMessageBox.critical(self, "错误", f"转换失败: {str(e)}")
    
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
        
        try:
            # 构建evo_traj分析命令
            cmd = [
                'evo_traj', 'bag', bag_file
            ] + selected_trajectories + [
                '-a', '--ref', ref_trajectory,
                '-v', '--full_check', '--plot', '--plot_mode', 'xyz'
            ]
            
            result = subprocess.Popen(cmd)
            self.output_text.setText("分析进行中，请查看弹出的图表窗口...")
            
        except Exception as e:
            QMessageBox.critical(self, "错误", f"分析失败: {str(e)}")


class TrajectoryManagerGUI(QMainWindow):
    """主窗口"""
    
    def __init__(self):
        super().__init__()
        self.setWindowTitle("ROS轨迹录制分析管理工具")
        self.setGeometry(100, 100, 1200, 800)
        
        # 创建中心窗口
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        
        layout = QVBoxLayout()
        
        # 标题
        title = QLabel("ROS动态物体跟踪 - 数据录制与分析平台")
        title.setFont(QFont("Arial", 14, QFont.Bold))
        layout.addWidget(title)
        
        # 创建标签页
        self.tabs = QTabWidget()
        
        # 话题监控标签页
        self.topic_selector = TopicSelectorWidget()
        self.tabs.addTab(self.topic_selector, "话题监控")
        
        # 录制标签页
        self.recording_widget = RecordingWidget(self.topic_selector)
        self.tabs.addTab(self.recording_widget, "录制管理")
        
        # 分析标签页
        self.analysis_widget = AnalysisWidget()
        self.tabs.addTab(self.analysis_widget, "轨迹分析")
        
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
        # 如果ROS已初始化，忽略
        pass
    
    app = QApplication(sys.argv)
    gui = TrajectoryManagerGUI()
    gui.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
