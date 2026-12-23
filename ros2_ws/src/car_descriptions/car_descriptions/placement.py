"""Plan view in base_link, and local vehicle mesh import for the Qt panel."""
import math
from pathlib import Path
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from python_qt_binding.QtCore import Qt, QPointF, QRectF
from python_qt_binding.QtGui import QColor, QPainter, QPen
from python_qt_binding.QtWidgets import (QWidget, QHBoxLayout, QVBoxLayout, QFormLayout,
                                         QDoubleSpinBox, QPushButton, QLabel)

CARS = Path('/home/ros2_ws/cars')


def read_mesh(path):
    from vtkmodules.vtkIOGeometry import vtkSTLReader, vtkOBJReader
    reader = vtkSTLReader() if path.suffix.lower() == '.stl' else vtkOBJReader()
    reader.SetFileName(str(path))
    reader.Update()
    mesh = reader.GetOutput()
    if not mesh.GetNumberOfPolys():
        raise ValueError('No polygon faces in the selected file')
    return mesh


def import_car(path, scale, directory=CARS):
    from vtkmodules.vtkCommonTransforms import vtkTransform
    from vtkmodules.vtkFiltersGeneral import vtkTransformPolyDataFilter
    from vtkmodules.vtkIOGeometry import vtkSTLWriter
    from vtkmodules.util.numpy_support import vtk_to_numpy
    import numpy as np

    mesh = read_mesh(path)
    if not np.isfinite(vtk_to_numpy(mesh.GetPoints().GetData())).all():
        raise ValueError('Invalid vertex coordinates')
    x, X, y, Y, z, Z = mesh.GetBounds()
    sizes = [(X-x)*scale, (Y-y)*scale, (Z-z)*scale]
    if min(sizes) < .05 or max(sizes) > 30:
        raise ValueError('Unexpected dimensions. Check units and mesh orientation.')
    transform = vtkTransform()
    transform.Scale(scale, scale, scale)
    if Y-y > X-x:
        transform.RotateZ(-90.)
    transform.Translate(-(x+X)/2, -(y+Y)/2, -z)
    output = vtkTransformPolyDataFilter()
    output.SetTransform(transform)
    output.SetInputData(mesh)
    directory.mkdir(parents=True, exist_ok=True)
    name = re.sub('[^a-zA-Z0-9_-]+', '_', path.stem)[:72].strip('_') or 'vehicle'
    with tempfile.TemporaryDirectory(dir=directory) as tmp:
        temp = Path(tmp)/'mesh.stl'
        writer = vtkSTLWriter()
        writer.SetInputConnection(output.GetOutputPort())
        writer.SetFileName(str(temp))
        writer.SetFileTypeToBinary()
        if not writer.Write() or writer.GetErrorCode():
            raise ValueError('Could not write STL')
        for i in range(10000):
            target = directory / (name + (f'_{i}' if i else '') + '.stl')
            try:
                target.hardlink_to(temp)
                return target.name
            except FileExistsError:
                continue
    raise ValueError('Too many files with the same name')


def dimensions(name):
    if name.endswith('.stl'):
        x, X, y, Y, z, Z = read_mesh(CARS/name).GetBounds()
        return X-x, Y-y, Z-z
    sdf = Path(get_package_share_directory('car_descriptions'))/'models'/name/'model.sdf'
    match = re.search(r'Bounding box: ([\d.]+) x ([\d.]+) x ([\d.]+)', sdf.read_text())
    if not match:
        raise ValueError('Model has no bounding box')
    return tuple(map(float, match.groups()))


class Plan(QWidget):
    def __init__(self, editor):
        super().__init__()
        self.editor = editor
        self.setMinimumSize(340, 218)
        self.setCursor(Qt.OpenHandCursor)
        self.drag = None

    def scale(self):
        return min(self.width()/7.2, self.height()/4.4)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor('#132231'))
        p.translate(self.width()/2, self.height()/2)
        k = self.scale()
        p.setPen(QPen(QColor('#304455'), 1))
        for i in range(-7, 8):
            p.drawLine(QPointF(i*k/2, -2*k), QPointF(i*k/2, 2*k))
        for i in range(-4, 5):
            p.drawLine(QPointF(-3.5*k, i*k/2), QPointF(3.5*k, i*k/2))
        p.setPen(QPen(QColor('#76d8be'), 2, Qt.DashLine))
        p.drawRect(QRectF(-2.5*k, -1.25*k, 5*k, 2.5*k))
        p.setPen(QColor('#daedf8'))
        p.drawText(QRectF(-110, -2*k, 220, 22), Qt.AlignCenter, '+Y  ↑     •     +X  →')
        if not self.editor.size_m:
            return
        x, y, angle = self.editor.pose()
        l, w, _ = self.editor.size_m
        p.translate(x*k, -y*k)
        p.rotate(-angle)
        p.scale(l*k, w*k)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor('#ffae52' if self.editor.outside() else '#59b8ec'))
        p.drawRoundedRect(QRectF(-.5, -.5, 1, 1), .08, .18)
        p.setBrush(QColor('#20384e'))
        p.drawRoundedRect(QRectF(-.35, -.43, .64, .86), .07, .14)
        p.setBrush(QColor('#aadcf7'))
        p.drawRect(QRectF(-.23, -.36, .34, .72))
        for y in (-.37, .21):
            p.fillRect(QRectF(.44, y, .035, .16), QColor('#fff6cf'))
            p.fillRect(QRectF(-.48, y, .035, .16), QColor('#ef6266'))

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.drag = event.pos(), self.editor.pose()
            self.setCursor(Qt.ClosedHandCursor)

    def mouseMoveEvent(self, event):
        if self.drag and event.buttons() & Qt.LeftButton:
            origin, (x, y, _) = self.drag
            delta = event.pos() - origin
            self.editor.x.setValue(x + delta.x()/self.scale())
            self.editor.y.setValue(y - delta.y()/self.scale())

    def mouseReleaseEvent(self, event):
        self.drag = None
        self.setCursor(Qt.OpenHandCursor)

    def wheelEvent(self, event):
        self.editor.yaw.stepBy(round(event.angleDelta().y()/120))
        event.accept()


class Placement(QWidget):
    def __init__(self):
        super().__init__()
        self.original_size = None
        row = QHBoxLayout(self)
        self.plan = Plan(self)
        row.addWidget(self.plan, 1)
        controls = QVBoxLayout()
        row.addLayout(controls)
        controls.addWidget(QLabel('Drag to move · Scroll to rotate'))
        form = QFormLayout()
        controls.addLayout(form)
        self.x, self.y, self.yaw = QDoubleSpinBox(), QDoubleSpinBox(), QDoubleSpinBox()
        for field, label, limit, step in [(self.x, 'X', 2.5, .05), (self.y, 'Y', 1.25, .05),
                                          (self.yaw, 'Yaw', 180, 1)]:
            field.setRange(-limit, limit)
            field.setSingleStep(step)
            field.setSuffix('°' if field == self.yaw else ' m')
            field.valueChanged.connect(self.refresh)
            form.addRow(label, field)
        self.yaw.setWrapping(True)
        self.factor = QDoubleSpinBox()
        self.factor.setRange(.05, 10.)
        self.factor.setSingleStep(.05)
        self.factor.setValue(1.)
        self.factor.setSuffix(' ×')
        self.factor.valueChanged.connect(self.refresh)
        form.addRow('Scale', self.factor)
        reset = QPushButton('Centre & reset angle')
        reset.clicked.connect(self.reset)
        controls.addWidget(reset)
        self.info = QLabel()
        self.info.setMinimumWidth(210)
        controls.addWidget(self.info)
        controls.addStretch()

    @property
    def size_m(self):
        if self.original_size:
            return tuple(value * self.factor.value() for value in self.original_size)

    def reset(self):
        for field in (self.x, self.y, self.yaw):
            field.setValue(0)

    def select(self, name):
        self.reset()
        self.factor.setValue(1.)
        try:
            self.original_size = dimensions(name) if name else None
        except (ValueError, OSError):
            self.original_size = None
        self.refresh()

    def pose(self):
        return self.x.value(), self.y.value(), self.yaw.value()

    def outside(self):
        x, y, angle = self.pose()
        c, s = abs(math.cos(math.radians(angle))), abs(math.sin(math.radians(angle)))
        l, w, h = self.size_m
        return abs(x)+(l*c+w*s)/2 > 2.5 or abs(y)+(l*s+w*c)/2 > 1.25 or h > 2.5

    def refresh(self):
        self.plan.update()
        if not self.size_m:
            self.info.setText('Dimensions unavailable')
            return
        note = 'Outside scan volume!' if self.outside() else 'Inside scan volume'
        self.info.setText('%.2f × %.2f × %.2f m\n' % self.size_m + note)
        self.info.setStyleSheet('color: #c65a00' if self.outside() else '')
