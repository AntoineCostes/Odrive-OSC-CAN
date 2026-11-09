from PySide6 import QtCore, QtWidgets, QtGui
from PySide6.QtGui import QVector3D, QQuaternion
import pyqtgraph.opengl as gl
import numpy as np
import time

class Plotter(QtWidgets.QMainWindow):

    def __init__(self, robot, stop_event, emergency_stop):
        super().__init__()

        self.stop_event = stop_event
        self.emergency_stop = emergency_stop

        self.robot = robot

        self.A = robot.A
        self.B = robot.B
        self.C = robot.C
        self.AB = np.linalg.norm(self.A - self.B)
        self.BC = np.linalg.norm(self.B - self.C)
        self.AC = np.linalg.norm(self.A - self.C)

        self.setWindowTitle("Robot 3D")
        self.resize(400, 400)

        # Widget central
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        layout = QtWidgets.QVBoxLayout(central)

        # Zone d'informations
        self.info_label = QtWidgets.QLabel()
        layout.addWidget(self.info_label)

        # Vue 3D
        self.view = gl.GLViewWidget()
        layout.addWidget(self.view)
        self.view.setCameraPosition(
            distance=self.AC*2,
            elevation=15,
            azimuth=45
        )
 
        # Grille
        grid = gl.GLGridItem()
        grid.setSize(30, 30)
        grid.setSpacing(1, 1)
        grid.translate(15, 15, 0)
        self.view.addItem(grid)

        # Axes
        axes = gl.GLAxisItem()
        axes.setSize(x=30, y=30, z=30)
        self.view.addItem(axes)

        # Initialisation des objets graphiques
        self.init_3d_objects()

        # Refresh à 30 FPS
        self.timer = QtCore.QTimer(self)
        self.timer.setTimerType(QtCore.Qt.PreciseTimer)
        self.timer.timeout.connect(self.update_plot)
        self.timer.start(33)

        self.fps_counter = 0
        self.fps_last_time = time.perf_counter()

        QtWidgets.QApplication.instance().installEventFilter(self)

    def eventFilter(self, obj, event):

        if event.type() == QtCore.QEvent.KeyPress:

            if event.key() == QtCore.Qt.Key_Space:
                self.emergency_stop.set()
                print("ARRÊT D'URGENCE")
                return True

            elif event.key() == QtCore.Qt.Key_Escape:
                QtWidgets.QApplication.quit()
                return True

        return super().eventFilter(obj, event)

    def update_plot(self):
        self.fps_counter += 1
        now = time.perf_counter()
        elapsed = now - self.fps_last_time
        if elapsed >= 1.0:
            fps = self.fps_counter / elapsed

            if (abs(fps - 30) > 1.0):
                print(f"Plotter FPS : {fps:.1f}")

            self.fps_counter = 0
            self.fps_last_time = now

        M = np.asarray(self.robot.get_position(), dtype=float)
        # print(M, self.robot.get_lengths())
        lA, lB, lC = self.robot.get_lengths()

        # Mise à jour des points
        self.points.setData(
            pos=np.array([self.A, self.B, self.C, M]),
        )
        self.point_labels[3].setData(
            pos=M,
            text="M"
        )
        self.lines_labels[0].setData(pos = (M + self.A)/2, text=str(round(np.linalg.norm(self.A - M), 3)))
        self.lines_labels[1].setData(pos = (M + self.B)/2, text=str(round(np.linalg.norm(self.B - M), 3)))
        self.lines_labels[2].setData(pos = (M + self.C)/2, text=str(round(np.linalg.norm(self.C - M), 3)))

        # Mise à jour des segments mobiles
        for line, point in zip(
            self.mobile_lines,
            [self.A, self.B, self.C]
        ):
            line.setData(pos=np.array([point, M]))

        # Informations
        self.info_label.setText(
            f"AB : {self.AB:.3f} \t hA : {self.A[2]:.3f}\n"
            f"BC : {self.BC:.3f} \t hB : {self.B[2]:.3f} \n"
            f"AC : {self.AC:.3f} \t hC : {self.C[2]:.3f} \n "
            f"\n"
            f"La, Lb, LC \t {lA:.3f} \t\t {lB:.3f} \t\t {lC:.3f} \n"
            f"X, Y, Z \t\t {M[0]:.3f} \t\t {M[1]:.3f} \t\t {M[2]:.3f} \n"
        )

    def init_3d_objects(self):
        print("PLOTTER init 3D")

        # Triangle fixe ABC et repère du grill
        self.fixed_lines = []
        for p1, p2, color in [
            (self.A, self.B, (0.7, 0.7, 0.7, 1)),
            (self.B, self.C, (0.7, 0.7, 0.7, 1)),
            (self.A, self.C, (0.7, 0.7, 0.7, 1)),
            (self.A, (self.robot.P @ np.array([1, 0, 0, 1]))[:3], (1, 0, 0, 1)),
            (self.A, (self.robot.P @ np.array([0, 1, 0, 1]))[:3], (0, 1, 0, 1)),
            (self.A, (self.robot.P @ np.array([0, 0, 1, 1]))[:3], (0, 0, 1, 1))
        ]:
            line = gl.GLLinePlotItem(
                pos=np.array([p1, p2]),
                color=color,
                width=2,
                antialias=True
            )

            self.view.addItem(line)
            self.fixed_lines.append(line)

        self.fixed_lines_labels = []
        for name, pos in [
            (str(round(self.AB,2)), (self.A + self.B) / 2),
            (str(round(self.BC,2)), (self.C + self.B) / 2),
            (str(round(self.AC,2)), (self.A + self.C) / 2),
        ]:
            label = gl.GLTextItem(
                pos=pos,
                text=name,
                color=(255, 255, 255, 255),
                font=QtGui.QFont("Arial", 8)
            )

            self.view.addItem(label)
            self.fixed_lines_labels.append(label)
            
        # Points A, B, C, M
        self.points = gl.GLScatterPlotItem(
            pos=np.array([self.A, self.B, self.C, self.A]),
            color=np.array([
                [1, 0, 0, 1],
                [0, 1, 0, 1],
                [0, 0, 1, 1],
                [1, 1, 0, 1]
            ]),
            size=10,
            pxMode=True
        )
        self.view.addItem(self.points)

        self.point_labels = []
        for name, pos in [
            ("A", self.A),
            ("B", self.B),
            ("C", self.C),
            ("M", self.A), # on initialise M en A
        ]:
            label = gl.GLTextItem(
                pos=pos,
                text=name,
                color=(255, 255, 255, 255)
            )

            self.view.addItem(label)
            self.point_labels.append(label)


        # Segments MA, MB, MC
        self.mobile_lines = []

        for _ in range(3):
            line = gl.GLLinePlotItem(
                pos=np.zeros((2, 3)),
                color=(1, 0.8, 0, 1),
                width=2,
                antialias=True
            )

            self.view.addItem(line)
            self.mobile_lines.append(line)
            
        self.lines_labels = []
        for name, pos in [
            ("AM", np.zeros(3)),
            ("BM", np.zeros(3)),
            ("CM", np.zeros(3)),
        ]:
            label = gl.GLTextItem(
                pos=pos,
                text=name,
                color=(255, 255, 255, 255),
                font=QtGui.QFont("Arial", 8)
            )

            self.view.addItem(label)
            self.lines_labels.append(label)
