import sys
import os
from PyQt5.QtWidgets import QApplication, QMainWindow
from esp32imu_ui import Ui_mainWindow
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5 import QtGui
import numpy as np
from PyQt5.QtGui import QPen 
from PyQt5.QtWidgets import QApplication, QStyleFactory, QFileDialog, QMessageBox
from threading import Thread
import math
import time
import winsound
import xml.etree.ElementTree as ET
from openpyxl import Workbook
from esp32_ble import DEVICE_NAME, Esp32BleClient

# ==== 新增 matplotlib 相关导入 ====
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

# ==== 设置matplotlib中文字体，防止label中文乱码 ====
import matplotlib
matplotlib.rcParams['font.sans-serif'] = ['Microsoft YaHei']  # 或 SimHei
matplotlib.rcParams['axes.unicode_minus'] = False

def resource_path(relative_path):
    """获取打包后资源文件的绝对路径"""
    if hasattr(sys, '_MEIPASS'):
        # 如果是打包后的环境
        base_path = sys._MEIPASS
    else:
        # 开发环境，直接使用当前路径
        base_path = os.path.abspath(".")
    return os.path.join(base_path, relative_path)


class BleDeviceState:
    """Keep the existing measurement code independent of the BLE backend."""

    def __init__(self):
        self.isOpen = False
        self.deviceData = {
            "AccX": 0.0, "AccY": 0.0, "AccZ": 0.0,
            "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0, "Po": 0.0,
        }


class mainwindow(QMainWindow):
    scan_completed = pyqtSignal(list)
    imu_received = pyqtSignal(dict)
    ble_state_changed = pyqtSignal(str, str)

    def __init__(self):
        super().__init__()
        QApplication.setStyle(QStyleFactory.create('Fusion'))
        # 实例化一个 Ui_MainWindow对象
        self.ui=Ui_mainWindow()
        ico_path = resource_path('CQU.ico')
        icon = QtGui.QIcon()
        icon.addPixmap(QtGui.QPixmap(ico_path), QtGui.QIcon.Normal, QtGui.QIcon.Off)
        self.setWindowIcon(icon)
        # self.setFixedSize(620,355)
        # 设置鼠标点击获取焦点
        self.setFocusPolicy(Qt.NoFocus)
       	# setupUi函数
       	# 这个函数很多地方说是初始化ui对象，我觉得直接翻译为“设置UI”
       	# 这样表明ui对象的实例化和设置（或者说加载）是完全不相干的两步
        self.ui.setupUi(self)
        self.show()
        
        # 设置tableWidget行列宽不可改变
        header = self.ui.tableWidget.horizontalHeader()
        header.setSectionResizeMode(header.Fixed)
        vheader = self.ui.tableWidget.verticalHeader()
        vheader.setSectionResizeMode(vheader.Fixed)

        #初始化各种变量
        self.device_list = []          
        self.BLEaddress = None
        self.BLEdevice = None
        self.TESTthread = None
        self._closing = False
        self.filepath = None
        self.cwd = os.getcwd()
        self.ui.textBrowser.setText(self.cwd)

        #初始状态的角度误差
        self.AngleX_C_error = 0
        self.AngleY_C_error = 0
        self.AngleZ_C_error = 0

        #初始状态的磁场误差
        self.AccelerateX_C_error = 0
        self.AccelerateY_C_error = 0
        self.AccelerateZ_C_error = 0

        #坡度
        self.Angle_slope = 0

        #阈值
        self.slip_threshold = 0.05  # 滑动阈值

        # ==== Matplotlib 绘图初始化 ====
        self.fig = Figure(figsize=(5, 3), dpi=100)
        self.canvas = FigureCanvas(self.fig)
        self.ax = self.fig.add_subplot(111)
        self.ax.set_xlabel('时间(秒)')
        self.ax.set_ylabel('坡度(度)', color='b')
        self.ax2 = self.ax.twinx()
        self.ax2.set_ylabel('加速度(G)')
        self.ax.grid(True, alpha=0.1)
        # 固定边距设置
        self.fig.subplots_adjust(left=0.12, right=0.88, top=0.93, bottom=0.15)

        # 数据初始化
        self.timeperiod = 20
        self.max_points = int(10 / (self.timeperiod / 1000.0))  # 0~10秒范围内的点数，timeperiod为ms
        self.data = np.array([])    # X轴加速度
        self.data2 = np.array([])   # 坡度
        self.data3 = np.array([])   # Y轴加速度
        self.start_time = None  # 新增：记录采集起始时间

        # 曲线初始化
        self.line1, = self.ax2.plot([], [], 'r-', linewidth=2, label='X轴加速度')
        self.line2, = self.ax.plot([], [], 'b-', linewidth=2, label='坡度')                 # 坡度需要修改一下格式[] , [] , 因为他是看左边的坐标轴
        self.line3, = self.ax2.plot([], [], 'g-', linewidth=2, label='Y轴加速度')

        # 图例
        self.ax.legend(loc='upper left', fontsize=8)
        self.ax2.legend(loc='upper right', fontsize=8)

        # 将canvas嵌入到graphicsView
        # 假设graphicsView为QWidget容器（如QVBoxLayout），否则需调整
        layout = self.ui.graphicsView.layout()
        if layout is None:
            from PyQt5.QtWidgets import QVBoxLayout
            layout = QVBoxLayout(self.ui.graphicsView)
        layout.addWidget(self.canvas)

        # 设置定时器
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_plot)

        self.ble_client = Esp32BleClient(
            self.scan_completed.emit,
            self.imu_received.emit,
            self.ble_state_changed.emit,
        )
        self.scan_completed.connect(self.scan_finished)
        self.imu_received.connect(self.handle_imu_data)
        self.ble_state_changed.connect(self.handle_ble_state)

        # 连接信号和槽
        self.ui.pushButton_3.clicked.connect(self.scan)
        self.ui.comboBox_5.currentTextChanged.connect(self.chosen_device)
        self.ui.pushButton_4.clicked.connect(self.connect)
        self.ui.pushButton_2.clicked.connect(self.check_level)
        self.ui.pushButton.clicked.connect(self.Measure_Angle)
        self.ui.pushButton_5.clicked.connect(self.get_filePath)
        self.ui.pushButton_6.clicked.connect(self.save_file)
        self.ui.tableWidget.cellDoubleClicked.connect(self.remove_table_row)

    def save_file(self):
        if not self.filepath:
            return
        filename = self.ui.lineEdit.text().strip()
        if not filename:
            filename = "table_data"
        if not filename.endswith(".xlsx"):
            filename += ".xlsx"
        xlsx_path = os.path.join(self.filepath, filename)
        table = self.ui.tableWidget
        row_count = table.rowCount()
        col_count = table.columnCount()

        # 检查文件是否存在
        if os.path.exists(xlsx_path):
            msg_box = QMessageBox(self)
            msg_box.setWindowTitle("文件已存在")
            msg_box.setText(f"文件 {filename} 已存在，是否覆盖、追加写入或取消保存？")
            overwrite_btn = msg_box.addButton("覆盖", QMessageBox.AcceptRole)
            append_btn = msg_box.addButton("追加", QMessageBox.ActionRole)
            cancel_btn = msg_box.addButton("取消", QMessageBox.RejectRole)
            msg_box.setIcon(QMessageBox.Question)
            msg_box.exec_()
            clicked = msg_box.clickedButton()
            if clicked == cancel_btn:
                QMessageBox.information(self, "取消", "已取消保存。")
                return
            elif clicked == append_btn:
                from openpyxl import load_workbook
                wb = load_workbook(xlsx_path)
                ws = wb.active
                start_row = ws.max_row + 1
                # 追加数据（不写表头）
                for row in range(row_count):
                    row_data = [str(row + 1)]
                    for col in range(col_count):
                        item = table.item(row, col)
                        row_data.append(item.text() if item else "")
                    ws.append(row_data)
                wb.save(xlsx_path)
                QMessageBox.information(self, "追加成功", f"数据已追加到 {filename}")
                return
            # 否则为覆盖
        # 覆盖或新建
        wb = Workbook()
        ws = wb.active
        headers = ["序号"]
        for col in range(col_count):
            header_item = table.horizontalHeaderItem(col)
            headers.append(header_item.text() if header_item else f"Col{col+1}")
        ws.append(headers)
        for row in range(row_count):
            row_data = [str(row + 1)]
            for col in range(col_count):
                item = table.item(row, col)
                row_data.append(item.text() if item else "")
            ws.append(row_data)
        wb.save(xlsx_path)
        QMessageBox.information(self, "保存成功", f"数据已保存到 {filename}")

    def get_filePath(self):
        m = QFileDialog.getExistingDirectory(self,"选取文件夹",self.cwd)
        self.filepath = m
        self.ui.textBrowser.setText(self.filepath)

    def setAllEnabled(self, enabled):
        self.ui.pushButton_2.setEnabled(enabled)
        self.ui.pushButton_3.setEnabled(enabled)
        self.ui.pushButton_4.setEnabled(enabled)
        self.ui.comboBox_5.setEnabled(enabled)
        self.ui.pushButton.setEnabled(enabled)

    def closeEvent(self, event):
        self._closing = True
        self.timer.stop()
        self.ble_client.disconnect()
        event.accept()  # 关闭窗口

    def update_data(self, DeviceModel):
        self.Angle_slope = math.acos(math.cos((DeviceModel.get("Roll") - self.AngleX_C_error) / 180.0 * math.pi) *
                                     math.cos((DeviceModel.get("Pitch") - self.AngleY_C_error) / 180.0 * math.pi))
        # 加速度以G为单位
        self.data = np.append(self.data, DeviceModel.get("AccX")-self.AccelerateX_C_error)
        self.data2 = np.append(self.data2, self.Angle_slope * 180 / math.pi)
        self.data3 = np.append(self.data3, DeviceModel.get("AccY")-self.AccelerateY_C_error)

        if self.start_time is None:
            self.start_time = time.time()
        # 限制数据长度
        if len(self.data) > self.max_points:
            self.data = self.data[-self.max_points:]
            self.data2 = self.data2[-self.max_points:]
            self.data3 = self.data3[-self.max_points:]
        pass

    def update_plot(self):  
        # 计算每个点的真实采集时间（秒）
        if self.start_time is not None and len(self.data) > 0:
            x = np.arange(len(self.data)) * (self.timeperiod / 1000.0)
            min_len = min(len(x), len(self.data), len(self.data2), len(self.data3))
            x = x[-min_len:]
            data = self.data[-min_len:]
            data2 = self.data2[-min_len:]
            data3 = self.data3[-min_len:]
            mask = x >= max(0, x[-1] - 10)
            x = x[mask]
            y1 = data[mask]
            y2 = data2[mask]
            y3 = data3[mask]
            # ==== 更强平滑处理（窗口更大，使用Savitzky-Golay滤波）====
            def smooth(y, window=10, poly=3):
                try:
                    from scipy.signal import savgol_filter
                    # 处理空数据或单点数据
                    if len(y) <= 1:
                        return y
                        
                    # 确保窗口为奇数
                    if window % 2 == 0:
                        window += 1
                        
                    # 关键修复：确保窗口严格小于数据长度
                    if window >= len(y):
                        # 计算最大合法窗口（小于数据长度的最大奇数）
                        max_window = len(y) - 1 if (len(y) - 1) % 2 == 1 else len(y) - 2
                        if max_window < 3:  # 最小有效窗口为3
                            return y
                        window = max_window
                    
                    return savgol_filter(y, window, poly)
                except ImportError:
                    # 降级处理：滑动平均（同样需要边界检查）
                    if len(y) < window or window < 3:
                        return y
                    y_smooth = np.copy(y)
                    half = window // 2
                    for i in range(half, len(y) - half):
                        y_smooth[i] = np.mean(y[i - half:i + half + 1])
                    return y_smooth
            y1 = smooth(y1)
            y2 = smooth(y2)
            y3 = smooth(y3)
        else:
            x = np.array([])
            y1 = np.array([])
            y2 = np.array([])
            y3 = np.array([])
        self.line1.set_data(x, y1)
        self.line2.set_data(x, y2)
        self.line3.set_data(x, y3)
        self.ax.set_xlim(0, 10)
        self.ax.set_ylim(-100, 100)
        self.ax2.set_ylim(-3, 3)
        self.canvas.draw_idle()
    
    def check_level(self):
        if self.BLEdevice is not None:
            if self.BLEdevice.isOpen:
                self.ui.pushButton_2.setStyleSheet("background-color: red")
                self.ui.pushButton_2.setText("自校准中...")
                self.setAllEnabled(False)
                self.repaint()
                sample_num = 20
                time.sleep(0.1)
                for i in range(0 , sample_num):
                    # Process queued BLE updates before taking each calibration sample.
                    QApplication.processEvents()
                    self.AngleX_C_error = self.AngleX_C_error + self.BLEdevice.deviceData.get('Roll')
                    self.AngleY_C_error = self.AngleY_C_error + self.BLEdevice.deviceData.get('Pitch')
                    self.AccelerateX_C_error = self.AccelerateX_C_error + self.BLEdevice.deviceData.get('AccX')
                    self.AccelerateY_C_error = self.AccelerateY_C_error + self.BLEdevice.deviceData.get('AccY')
                    self.AccelerateZ_C_error = self.AccelerateZ_C_error + self.BLEdevice.deviceData.get('AccZ')
                    print(self.AngleX_C_error , self.AngleY_C_error, self.AccelerateX_C_error, self.AccelerateY_C_error)
                    time.sleep(0.1)
                self.AngleX_C_error = self.AngleX_C_error / sample_num
                self.AngleY_C_error = self.AngleY_C_error / sample_num
                self.AngleZ_C_error = self.AngleZ_C_error / sample_num
                self.AccelerateX_C_error = self.AccelerateX_C_error / sample_num
                self.AccelerateY_C_error = self.AccelerateY_C_error / sample_num
                self.AccelerateZ_C_error = (self.AccelerateZ_C_error / sample_num) - 1
                print("Ax_error = {:.3f} , Ay_error = {:.3f} , Az_error = {:.3f} , ".format(self.AngleX_C_error , self.AngleY_C_error, self.AngleZ_C_error, self.AccelerateX_C_error, self.AccelerateY_C_error, self.AccelerateZ_C_error))
                print("AccelerateX_error = {:.3f}G , AccelerateY_error = {:.3f}G , AccelerateZ_error = {:.3f}G , ".format(self.AccelerateX_C_error, self.AccelerateY_C_error, self.AccelerateZ_C_error))
                self.ui.pushButton_2.setStyleSheet("background-color: white")
                self.ui.pushButton_2.setText("自校准")
                self.setAllEnabled(True)   
    
    def Measure_Angle(self):
        if self.BLEdevice is not None:
            if self.BLEdevice.isOpen:
                self.ui.pushButton.setStyleSheet("background-color: red")
                self.ui.pushButton.setText("测试中...")
                self.setAllEnabled(False)
                self.TESTthread = Thread(target=self.measure_angle_thread)
                self.TESTthread.start()

    def measure_angle_thread(self):
        import time
        last_accy_g = self.BLEdevice.deviceData.get('AccY') - self.AccelerateY_C_error
        self.slip_threshold = self.ui.doubleSpinBox.value()
        print("Slip threshold set to {:.3f}".format(self.slip_threshold))
        while True:
            # 使用G单位判断
            # 对加速度数据进行简单滑动平均滤波
            window_size = 5
            # 获取最近window_size帧的加速度数据
            accx_list = getattr(self, 'accx_history', [])
            accy_list = getattr(self, 'accy_history', [])
            accz_list = getattr(self, 'accz_history', [])
            accx_list.append(self.BLEdevice.deviceData.get('AccX') - self.AccelerateX_C_error)
            accy_list.append(self.BLEdevice.deviceData.get('AccY') - self.AccelerateY_C_error)
            accz_list.append(self.BLEdevice.deviceData.get('AccZ') - self.AccelerateZ_C_error)
            if len(accx_list) > window_size:
                accx_list = accx_list[-window_size:]
                accy_list = accy_list[-window_size:]
                accz_list = accz_list[-window_size:]
            self.accx_history = accx_list
            self.accy_history = accy_list
            self.accz_history = accz_list
            accx_g = np.mean(accx_list)
            accy_g = np.mean(accy_list)
            accz_g = np.mean(accz_list)
            angle1 = self.BLEdevice.deviceData.get('Po')
            # 计算angle1 , 这是通过角度计算破的的公式
            # angle1_raw = math.acos(math.cos((self.BLEdevice.deviceData.get("Roll") - self.AngleX_C_error) / 180.0 * math.pi) * math.cos((self.BLEdevice.deviceData.get("Pitch") - self.AngleY_C_error) / 180.0 * math.pi))
            # 对angle1进行一阶低通滤波
            alpha = 0.5  # 滤波系数，可根据实际调整
            if not hasattr(self, 'angle1_filtered'):
                # self.angle1_filtered = angle1_raw
                self.angle1_filtered = angle1
            else:
                # self.angle1_filtered = alpha * angle1_raw + (1 - alpha) * self.angle1_filtered
                self.angle1_filtered = alpha * angle1 + (1 - alpha) * self.angle1_filtered
            # angle1 = self.angle1_filtered * 180 / math.pi  # 转为角度
            #angle1 = self.Angle_slope * 180 / math.pi
            #print(accx_g**2 + accy_g**2 + accz_g**2)
            print("---------------------------------------\n")
            print(angle1)
            # if (accx_g**2 + accy_g**2 + accz_g**2) < 0.95:
            # print(math.sqrt(accx_g**2 + accy_g**2 + accz_g**2))
            # if (math.sqrt(accx_g**2 + accy_g**2 + accz_g**2) < 0.965): 
            if math.fabs(last_accy_g - accy_g) > self.slip_threshold:  # 加速度Y轴有明显变化，说明在滑动
                # 这里angle1仍为弧度
                angle2 = math.atan((9.8*math.sin(angle1/180*3.01415926) - abs(self.BLEdevice.deviceData.get('AccX'))-abs(self.BLEdevice.deviceData.get('AccY'))) / (9.8 * math.cos(angle1/180*3.01415926)))
                self.ui.lcdNumber.display(angle1)
                self.ui.lcdNumber_2.display(angle2*180/3.1415926)
                break
            last_accy_g = accy_g
            time.sleep(0.01)  # 防止CPU占用过高
        self.accx_history = []
        self.accy_history = []
        self.accz_history = []
        print("滑动时的坡度angle1 = {:.3f}".format(angle1))
        print("匀速滑动的坡度angle2 = {:.3f}".format(angle2*180/3.1415926))
        print("AccX = {:.3f}G , AccY = {:.3f}G , AccZ = {:.3f}G".format(
            self.BLEdevice.deviceData.get('AccX'),
            self.BLEdevice.deviceData.get('AccY'),
            self.BLEdevice.deviceData.get('AccZ')))
        # ==== 写入tableWidget ====
        from PyQt5.QtWidgets import QTableWidgetItem
        table = self.ui.tableWidget
        row = table.rowCount()
        table.insertRow(row)
        # angle1和angle2分别在0,1列
        angle1_col = 0
        angle2_col = 1
        # 写入角度值（保留三位小数，单位为度）
        table.setItem(row, angle1_col, QTableWidgetItem("{:.3f}".format(angle1)))
        table.setItem(row, angle2_col, QTableWidgetItem("{:.3f}".format(angle2*180/3.1415926)))
        self.renumber_table_rows()
        self.ui.pushButton.setStyleSheet("background-color: white")
        self.ui.pushButton.setText("开始测试")
        self.setAllEnabled(True)
        winsound.Beep(3000, 500)

    def handle_imu_data(self, device_data):
        if self.BLEdevice is None or not self.BLEdevice.isOpen:
            return

        # The ESP32 firmware provides roll/pitch/yaw, while the legacy GUI also
        # expects Po, its slope angle in degrees.
        roll = math.radians(device_data["Roll"])
        pitch = math.radians(device_data["Pitch"])
        device_data["Po"] = math.degrees(math.acos(max(-1.0, min(1.0,
            math.cos(roll) * math.cos(pitch)))))
        self.BLEdevice.deviceData = device_data
        self.update_data(device_data)

    def scan_finished(self, devices):
        if self._closing:
            return
        self.device_list = devices
        self.ui.comboBox_5.clear()
        for device in devices:
            self.ui.comboBox_5.addItem(
                "{} ({})".format(device["name"], device["address"]),
                device["address"],
            )
        self.BLEaddress = self.ui.comboBox_5.currentData()
        if devices:
            print("Found {} ESP32-C2 IMU device(s)".format(len(devices)))
        else:
            print("No {} device found".format(DEVICE_NAME))
        self.setAllEnabled(True)
        self.ui.pushButton_3.setText("搜索设备")
        self.ui.pushButton_3.setStyleSheet("background-color: white")

    def handle_ble_state(self, state, detail):
        if self._closing:
            return
        if state == "error":
            print(detail)
            return
        if state == "connected":
            if self.BLEdevice is None:
                return
            self.BLEdevice.isOpen = True
            self.start_time = None
            self.setAllEnabled(True)
            self.ui.pushButton_4.setStyleSheet("background-color: red")
            self.ui.pushButton_4.setText("断开设备")
            self.timer.start(self.timeperiod)
            print("Connected to {}".format(self.BLEaddress))
        elif state == "disconnected":
            self.timer.stop()
            self.BLEdevice = None
            self.setAllEnabled(True)
            self.ui.pushButton_4.setStyleSheet("background-color: white")
            self.ui.pushButton_4.setText("连接设备")
            print("BLE device disconnected")

    # 扫描 ESP32-C2 IMU 蓝牙设备
    def scan(self):
        self.ui.comboBox_5.clear()
        self.setAllEnabled(False)
        self.ui.pushButton_3.setStyleSheet("background-color: red")
        self.ui.pushButton_3.setText("搜索中...")
        self.repaint()
        print("Searching for {} BLE devices...".format(DEVICE_NAME))
        self.ble_client.scan()

    def chosen_device(self):
        self.BLEaddress = self.ui.comboBox_5.currentData()
        print("Chosen device: ", self.BLEaddress)

    def connect(self):
        if self.BLEdevice is not None and self.BLEdevice.isOpen:
            self.timer.stop()
            self.setAllEnabled(False)
            self.ble_client.disconnect()
            return
        if self.BLEaddress is None:
            print("No device chosen")
            return
        self.setAllEnabled(False)
        self.ui.pushButton_4.setText("连接中...")
        self.repaint()
        print("Connecting to device: ", self.BLEaddress)
        self.BLEdevice = BleDeviceState()
        self.ble_client.connect(self.BLEaddress)

    def remove_table_row(self, row, column):
        """双击删除指定行，并重新排列序号"""
        table = self.ui.tableWidget
        table.removeRow(row)
        self.renumber_table_rows()

    def renumber_table_rows(self):
        """重新排列序号列（通过get_serial_column_index获取序号列索引）"""
        table = self.ui.tableWidget
        row_count = table.rowCount()
        serial_col = self.get_serial_column_index()
        if serial_col is None:
            return
        for row in range(row_count):
            item = table.item(row, serial_col)
            if item:
                item.setText(str(row + 1))
            else:
                from PyQt5.QtWidgets import QTableWidgetItem
                table.setItem(row, serial_col, QTableWidgetItem(str(row + 1)))

    def get_serial_column_index(self):
        """获取序号列的索引（表头为'序号'）"""
        table = self.ui.tableWidget
        col_count = table.columnCount()
        for col in range(col_count):
            header_item = table.horizontalHeaderItem(col)
            if header_item and header_item.text() == "序号":
                return col
        return None

if __name__=="__main__":
    app=QApplication(sys.argv)
    window=mainwindow()
    sys.exit(app.exec_())
