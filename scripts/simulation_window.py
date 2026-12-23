#!/usr/bin/env python3
"""The simulation window: opens the simulator with the car standing still, then starts and stops it.

It starts the existing evaluator, which starts the existing launch file. It tells the evaluator
start, stop or end, which only starts and stops time, and reads the recording. Nothing here can
reach the programs that drive the car.
"""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import numpy as np
from PyQt5 import QtCore, QtWidgets as W
import matplotlib
matplotlib.use('Qt5Agg')
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as Canvas
from matplotlib.figure import Figure
import yaml

import compare_page
import run_plots as plots
import run_settings
from run_control import close_run, other_simulators
from run_data import ROOT, RunData, robot_config, table
from view_layout import Screen

RESULTS = ROOT / 'results'
SETS = RESULTS / 'saved settings'

STYLE = """
* { font-family: 'DejaVu Sans'; font-size: 13pt; color: #26241f; }
QWidget { background: #f6f5f2; }
QPushButton { background: #e4e0d6; border: none; border-radius: 6px; padding: 9px 16px; }
QPushButton:hover { background: #d9d4c7; }
QPushButton:checked { background: #2b2925; color: #ffffff; font-weight: bold; }
QPushButton:disabled { color: #a9a499; background: #eceae4; }
QPushButton:checked:disabled { background: #8b877d; color: #f6f5f2; }
QPushButton#start, QPushButton#stop { font-size: 17pt; font-weight: bold; padding: 13px; }
QPushButton#start { background: #2b2925; color: #ffffff; }
QPushButton#start:disabled { background: #b8b4aa; color: #f6f5f2; }
QPushButton#more { text-align: left; font-weight: bold; }
QPushButton#nudge { font-size: 16pt; padding: 4px 0; }
QLabel:disabled { color: #a9a499; }
QLabel#name { font-weight: bold; }
QLabel#effect { font-size: 11pt; color: #5d5a52; }
QLabel#effect:disabled { color: #a9a499; }
QLabel#heading { font-size: 15pt; font-weight: bold; padding-top: 12px; qproperty-indent: 0; }
QLineEdit, QComboBox { background: #ffffff; border: 1px solid #c9c4b8; border-radius: 4px; padding: 6px; }
QLineEdit:disabled { background: #f0eee9; color: #a9a499; }
QLineEdit[wrong="true"] { border: 2px solid #b3261e; }
QComboBox::drop-down { border: none; width: 24px; }
QComboBox QAbstractItemView { background: #ffffff; selection-background-color: #e4e0d6; selection-color: #26241f; }
QScrollBar:vertical { background: #f6f5f2; width: 12px; margin: 0; }
QScrollBar::handle:vertical { background: #c9c4b8; border-radius: 4px; min-height: 40px; margin: 0 2px; }
QScrollBar::add-line, QScrollBar::sub-line { height: 0; }
QScrollBar::add-page, QScrollBar::sub-page { background: none; }
QCheckBox::indicator { width: 20px; height: 20px; border: 1px solid #8b877d; border-radius: 4px; background: #ffffff; }
QCheckBox::indicator:checked { background: #c8501e; border-color: #c8501e; }
QTableWidget { background: #f6f5f2; border: none; font-size: 12pt; gridline-color: #f6f5f2; }
QHeaderView::section { background: #f6f5f2; border: none; font-weight: bold; padding: 4px; }
QTabBar::tab { background: #f6f5f2; padding: 8px 20px; min-width: 60px; border-bottom: 3px solid #f6f5f2; }
QTabBar::tab:selected { border-bottom: 3px solid #c8501e; }
QTabWidget::pane { border: none; }
"""
WRONG, CHANGED = '#b3261e', '#a83f14'


def noise_rows(seed):
    """Error, where it enters, then its size in Normal, New noise and Harsh, and what handles it. Harsh values come from the seed."""
    h = plots.harsh_values(seed)
    left, right = ((s - 1) * 100 for s in h['motor_scales'])
    return [
        ('Wheel counting steps', 'Wheel sensors', '453.2 counts per turn', 'same', 'same', 'Filter: measurement noise'),
        ('Wheels not equal', 'Wheel sensors', 'up to ±0.5% each', 'about 0.8% each way', 'same', 'Gyro corrects the turning'),
        ('Wheel slip', 'Wheel sensors', 'none', 'none', '3 to 15%, in 2 s bursts', 'Stop point is past the line'),
        ('Gyro shake', 'Gyro', '0.001 rad/s', '0.0017 rad/s', 'same', 'Filter: measurement noise'),
        ('Gyro offset', 'Gyro', '0.003 rad/s', 'also drifts slowly', 'same', 'Measured while standing still'),
        ('Distance error', 'ToF sensor', '4%, at least 1 cm', 'same', 'same', 'Starts turning early'),
        ('Distance limit', 'ToF sensor', '2.0 m', 'same', f"{h['tof_cap_m']:.2f} m", 'Path clears a box in less'),
        ('Missing readings', 'ToF sensor', '3%', 'same', '15%', 'One is ignored. Stops after 0.3 s without'),
        ('Motors not equal', 'Wheel commands', 'none', 'none', f'left {left:+.1f}%, right {right:+.1f}%', 'The car learns the pull and cancels it'),
        ('Command delay', 'Wheel commands', 'none', 'none', '0.1 to 0.3 s', 'Dropped if older than 0.4 s'),
        ('Slow camera', 'Camera', '30 frames/s set', 'same', f"{h['camera_fps']:.0f} frames/s set", 'Car stops if lane is 0.5 s old'),
        ('Spoiled picture', 'Camera', 'none', 'grain, blur, uneven light, glare', 'none', 'Tape is compared with the floor around it'),
        ('Camera fitted crooked', 'Camera', 'none', 'about 1° each way', 'none', 'Nothing yet')]


class Status(W.QLabel):
    """The large line at the top. A stop gets a coloured background so it is noticed."""
    COLOURS = {'': 'transparent; color: #26241f', 'wait': '#f3d08a; color: #26241f', 'stop': '#b3261e; color: #ffffff'}

    def setText(self, words, alert=''):
        super().setText(words)
        style = f'font-size: 19pt; font-weight: bold; border-radius: 6px; background: {self.COLOURS[alert]};' + (' padding: 8px 12px;' if alert else '')
        if style != self.styleSheet():
            self.setStyleSheet(style)


class Menu(W.QComboBox):
    """A drop-down that opens inside the window. Below it, the Windows taskbar can cover the last entries."""

    def showPopup(self):
        super().showPopup()
        box, window = self.view().window(), self.window()
        low = window.mapToGlobal(QtCore.QPoint(0, window.height() - box.height())).y()
        box.move(box.x(), max(window.mapToGlobal(QtCore.QPoint(0, 0)).y(), min(box.y(), low)))


class Row(W.QWidget):
    """One setting: name and unit, what it does, the value, its allowed range, and Reset."""
    edited = QtCore.pyqtSignal()

    def __init__(self, setting):
        super().__init__()
        self.setting, self.value, self.problem, self.acts = setting, setting.normal, '', True
        grid = W.QGridLayout(self)
        grid.setContentsMargins(0, 7, 0, 7)
        grid.setVerticalSpacing(3)
        name = W.QLabel(f'{setting.name} <span style="font-weight:normal">({setting.unit})</span>', objectName='name')
        self.effect = W.QLabel(setting.effect, objectName='effect', wordWrap=True)
        self.note = W.QLabel(wordWrap=True)
        self.box = W.QLineEdit(f'{setting.normal:g}', alignment=QtCore.Qt.AlignCenter)
        self.box.setFixedWidth(92)
        self.box.setAccessibleName(setting.name)
        less, more = (W.QPushButton(t, objectName='nudge', clicked=lambda _, d=d: self.nudge(d)) for t, d in (('−', -1), ('+', 1)))
        for b in (less, more):
            b.setFixedWidth(38)
        self.range = W.QLabel(f'{setting.low:g} to {setting.high:g}', objectName='effect', alignment=QtCore.Qt.AlignCenter)
        self.reset_button = W.QPushButton('Reset', clicked=self.reset)
        self.reset_button.setStyleSheet('padding: 4px 12px;')
        keep = self.reset_button.sizePolicy()   # the row must not jump when Reset appears
        keep.setRetainSizeWhenHidden(True)
        self.reset_button.setSizePolicy(keep)
        grid.addWidget(name, 0, 0)
        for column, widget in enumerate((less, self.box, more, self.reset_button), 1):
            grid.addWidget(widget, 0, column)
        grid.addWidget(self.effect, 1, 0)
        grid.addWidget(self.range, 1, 1, 1, 3)
        grid.addWidget(self.note, 2, 0, 1, 5)
        grid.setColumnStretch(0, 1)
        self.box.textChanged.connect(self._typed)
        self._typed()

    @property
    def changed(self):
        return self.acts and not self.problem and self.value != self.setting.normal

    def _typed(self, *_):
        self.value, self.problem = self.setting.read(self.box.text())
        self.show_state()
        self.edited.emit()

    def show_state(self, clash=''):
        wrong = (self.problem or clash) if self.acts else ''
        self.box.setProperty('wrong', bool(wrong))
        self.box.style().polish(self.box)
        self.reset_button.setVisible(self.acts and (self.changed or bool(self.problem)))
        words = wrong or (f'Changed. Normally {self.setting.normal:g}.' if self.changed else '')
        self.note.setText(words)
        self.note.setVisible(bool(words))
        self.note.setStyleSheet(f'color: {WRONG if wrong else CHANGED}; font-size: 12pt; font-weight: bold;')

    def set(self, value):
        self.box.setText(f'{value:g}' if not self.setting.whole else str(int(value)))

    def reset(self):
        self.set(self.setting.normal)

    def nudge(self, direction):
        s = self.setting
        try:
            now = float(self.box.text().replace(',', '.'))
        except ValueError:
            now = s.normal
        self.set(round(min(s.high, max(s.low, now + direction * s.step)), 9))

    def use_for(self, task, noise):
        why = self.setting.used(task, noise)
        self.acts = not why
        self.setEnabled(self.acts)
        self.effect.setText(why or self.setting.effect)
        self.show_state()


class Live(Canvas):
    """Road on top, close-up of the car, one sensor. Redrawn a few times a second."""

    def __init__(self, cfg):
        self.fig = Figure(layout='constrained')
        self.fig.get_layout_engine().set(hspace=.14)     # room for the sensor legend
        super().__init__(self.fig)
        self.cfg, self.task = cfg, None

    def _setup(self, task):
        self.task = task
        self.fig.clear()
        grid = self.fig.add_gridspec(2, 2, height_ratios=[1, 1.5], width_ratios=[1, 1.15])
        self.road, self.close, self.sensor = (self.fig.add_subplot(g) for g in (grid[0, :], grid[1, 0], grid[1, 1]))
        for ax in (self.road, self.close):
            plots.draw_road(ax, task)
        self.lines = {}
        for ax in (self.road, self.close):
            self.lines[ax] = [ax.plot([], [], color=c, lw=w, ls=s, label=n)[0] for c, w, s, n in [
                (plots.WHEELS, 1.6, '--', 'Wheels only (no gyro)'), (plots.TRUE, 2.4, '-', 'True path'), (plots.FILTER, 2, '-', 'Combined: where it thinks it is')]]
        self.dot, = self.road.plot([], [], 'o', ms=9, color=plots.TRUE)
        self.road.set(xlim=(0, plots.TAPE_END_M + .1), ylim=(-.62, .62), yticks=[-.4, 0, .4], xlabel='Along the road (m)')
        self.road.legend(loc='lower center', bbox_to_anchor=(.5, 1), ncol=3, fontsize=11, columnspacing=1.2)
        self.close.set_title('Close-up. Orange oval: how unsure the car is', fontsize=12)
        self.close.set_aspect('equal', adjustable='box')
        self.close.set_ylim(-.62, .62)
        self.bodies = []

    def preview(self, task):
        """The empty road of the chosen task, before anything has run."""
        self._setup(task)
        self.close.set_xlim(-.1, 1.5)
        self.bodies = [plots.rectangle(self.close, .15, -.2 if task == 2 else 0, 0, self.cfg, fc='#cfcbc0', ec=plots.TRUE, lw=2, zorder=3)]
        self.sensor.set_axis_off()
        self.sensor.text(.5, .5, 'The sensor readings appear here\nduring a run', ha='center', va='center', color='#5d5a52')
        self.draw_idle()

    def show(self, run, tab, sensor):
        if self.task != run.task:
            self._setup(run.task)
        if not tab:
            self.draw_idle()
            return
        series = [('wheel_only_x_m', 'wheel_only_y_m'), ('true_x_m', 'true_y_m'), ('est_x_m', 'est_y_m')]
        step = max(1, len(tab['time_s']) // 800)
        for lines in self.lines.values():
            for line, (x, y) in zip(lines, series):
                line.set_data(tab[x][::step], tab[y][::step])
        good = np.flatnonzero(np.isfinite(tab['true_x_m']))
        if len(good):
            i = good[-1]
            x, y = tab['true_x_m'][i], tab['true_y_m'][i]
            self.dot.set_data([x], [y])
            for b in self.bodies:
                b.remove()
            ellipse = plots.ellipse_patch(tab['est_x_m'][i], tab['est_y_m'][i], tab['sigma_x_m'][i] ** 2, tab['cov_xy_m2'][i],
                                          tab['sigma_y_m'][i] ** 2, color=plots.FILTER, alpha=.45, lw=0, zorder=6)
            self.bodies = [plots.rectangle(self.close, x, y, tab['true_yaw_rad'][i], self.cfg, fc='#cfcbc0', ec=plots.TRUE, lw=2, zorder=3),
                           plots.rectangle(self.close, tab['est_x_m'][i], tab['est_y_m'][i], tab['est_yaw_rad'][i], self.cfg, fc='none', ec=plots.FILTER, lw=2, ls='--', zorder=5),
                           self.close.add_patch(ellipse)]
            self.close.set_xlim(x - .6, x + 1.0)
        self.sensor.clear()
        now = tab['time_s'][-1]
        plots.draw_sensor(self.sensor, run, tab, sensor, self.cfg, (now - 15, now))
        self.sensor.set_xlim(max(0, now - 15), max(15, now))
        # The legend is wider than its plot; outside the layout it does not push the other plots aside.
        self.sensor.legend(loc='lower right', bbox_to_anchor=(1, 1.01), ncol=4, fontsize=10, borderaxespad=0,
                           handlelength=1.3, columnspacing=1.2).set_in_layout(False)
        self.draw_idle()


TITLE, EDGE = 27, 6      # the title line and the edge around a window, in pixels


class ViewBar(W.QWidget):
    """The strip under RViz and Gazebo in the half-and-half view: the way back, and the car's two main buttons."""

    HEIGHT = 80

    def __init__(self, window):
        super().__init__(None, QtCore.Qt.Window | QtCore.Qt.FramelessWindowHint | QtCore.Qt.WindowStaysOnTopHint)
        self.setWindowTitle('Back to the settings')
        self.setStyleSheet(STYLE)
        self.window_ = window
        line = W.QHBoxLayout(self)
        line.setContentsMargins(12, 8, 12, 8)
        self.back = W.QPushButton('◂  Back to the settings', objectName='start', clicked=window.show_settings)
        self.start = W.QPushButton('Start car', objectName='stop', clicked=window.start)
        self.stop = W.QPushButton('Stop car', objectName='stop', clicked=window.stop)
        self.words = W.QLabel()
        line.addWidget(self.back)
        line.addWidget(self.words, 1)
        line.addWidget(self.start)
        line.addWidget(self.stop)

    def follow(self):
        """Say and allow the same as the settings window."""
        window = self.window_
        for mine, its in ((self.start, window.start_button), (self.stop, window.stop_button)):
            mine.setText(its.text())
            mine.setEnabled(its.isEnabled())
        self.words.setText(window.status.text())

    def closeEvent(self, event):
        event.ignore()
        self.window_.show_settings()


class Window(W.QMainWindow):
    def __init__(self):
        super().__init__()
        self.half_since = 0         # when the half-and-half view was last asked for
        self.screen_, self.bar = Screen(), ViewBar(self)
        self.placed = False         # RViz and Gazebo stand in their halves
        self.setWindowTitle('Autonomous car simulation')
        self.setStyleSheet(STYLE)
        self.cfg = robot_config()
        self.process = self.run = self.samples = self.partition = None
        self.stopping_since = self.replay = None
        self.opened = None          # what the open simulator was given
        self.start_when_ready = False
        self.next = None            # what to do once the open simulator has closed
        self.tab, self.result = {}, None
        self.tick_count = 0
        self.room = QtCore.QRect(0, 0, 1700, 1000)      # measured once the window fills the screen
        body = W.QWidget()
        self.setCentralWidget(body)
        row = W.QHBoxLayout(body)
        row.setContentsMargins(18, 14, 18, 14)
        row.setSpacing(22)
        row.addWidget(self._left())
        row.addLayout(self._right(), 1)
        self.timer = QtCore.QTimer(self, interval=250, timeout=self.tick)
        self.timer.start()
        self.viewers.toggled.connect(self._show_changes)
        self._choice_changed()
        self.redraw()

    # ---- layout
    def _choice(self, names, pick, action):
        """A line of buttons where exactly one is on."""
        group, line = W.QButtonGroup(self), W.QHBoxLayout()
        for i, name in enumerate(names):
            button = W.QPushButton(name, checkable=True, checked=i == pick)
            group.addButton(button, i)
            line.addWidget(button, 1)
        group.idToggled.connect(lambda _, on: on and action())
        return group, line

    def _left(self):
        """The settings, which can be hidden, with the car's buttons below them."""
        self.panel = W.QWidget()
        side = W.QVBoxLayout(self.panel)
        side.setContentsMargins(0, 0, 0, 0)
        side.addWidget(self._settings(), 1)
        side.addWidget(self._controls())
        return self.panel

    def _settings(self):
        self.inputs = W.QWidget()
        column = W.QVBoxLayout(self.inputs)
        column.setContentsMargins(0, 0, 14, 0)
        self.tasks, line = self._choice(['Task 1: follow the lane', 'Task 2: avoid two boxes'], 1, self._choice_changed)
        column.addWidget(W.QLabel('Task', objectName='heading'))
        column.addLayout(line)
        self.levels, line = self._choice(list(run_settings.NOISE), 1, self._choice_changed)
        column.addWidget(W.QLabel('Noise level', objectName='heading'))
        column.addLayout(line)
        self.noise_words = W.QLabel(objectName='effect', wordWrap=True)
        column.addWidget(self.noise_words)
        self.floors, line = self._choice(list(run_settings.FLOORS), 0, self._choice_changed)
        column.addWidget(W.QLabel('Floor', objectName='heading'))
        column.addLayout(line)
        self.floor_words = W.QLabel(objectName='effect', wordWrap=True)
        column.addWidget(self.floor_words)
        column.addWidget(W.QLabel('Settings', objectName='heading'))
        self.rows = {s.id: Row(s) for s in run_settings.SETTINGS}
        for row in self.rows.values():
            row.edited.connect(self._show_changes)
        for row in self._group('Main'):
            column.addWidget(row)
        self.viewers = W.QCheckBox('Open RViz (with the camera) and Gazebo', checked=True)
        column.addWidget(self.viewers)
        column.addSpacing(8)
        self.more_button = W.QPushButton('▸  More settings', objectName='more', checkable=True, toggled=self._show_more)
        self.more_button.setStyleSheet('QPushButton:checked { background: #e4e0d6; color: #26241f; }')
        column.addWidget(self.more_button)
        self.more = W.QWidget()
        inside = W.QVBoxLayout(self.more)
        inside.setContentsMargins(0, 6, 0, 0)
        line = W.QHBoxLayout()
        for words, action in (('Save settings', self.save_set), ('Load settings', self.load_set), ('Open a past run', self.choose_run)):
            line.addWidget(W.QPushButton(words, clicked=lambda _, a=action: a()))
        inside.addLayout(line)
        for group in ('Driving', run_settings.ERRORS):
            inside.addWidget(W.QLabel(group, objectName='heading'))
            for row in self._group(group):
                inside.addWidget(row)
        self.more.hide()
        column.addWidget(self.more)
        column.addStretch(1)
        scroll = W.QScrollArea(widgetResizable=True, frameShape=W.QFrame.NoFrame, horizontalScrollBarPolicy=QtCore.Qt.ScrollBarAlwaysOff)
        scroll.setWidget(self.inputs)
        scroll.setFixedWidth(650)
        return scroll

    def _controls(self):
        self.controls = W.QWidget()
        self.controls.setFixedWidth(650)
        side = W.QVBoxLayout(self.controls)
        side.setContentsMargins(0, 0, 0, 0)
        line = W.QHBoxLayout()
        self.changes = W.QLabel(wordWrap=True)
        self.reset_all = W.QPushButton('Reset all', clicked=lambda: [row.reset() for row in self.rows.values()])
        line.addWidget(self.changes, 1)
        line.addWidget(self.reset_all)
        side.addLayout(line)
        line = W.QHBoxLayout()
        self.start_button = W.QPushButton('Start car', objectName='start', clicked=self.start)
        self.stop_button = W.QPushButton('Stop car', objectName='stop', clicked=self.stop, enabled=False)
        self.end_button = W.QPushButton('End run', objectName='stop', clicked=self.end, enabled=False)
        line.addWidget(self.start_button, 3)
        line.addWidget(self.stop_button, 2)
        line.addWidget(self.end_button, 2)
        side.addLayout(line)
        return self.controls

    def _show_panel(self, on):
        """Hide or show the settings. The car's buttons move to the right side, so they never disappear."""
        self.panel.setVisible(on)
        (self.panel.layout() if on else self.right).addWidget(self.controls)
        self.panel_button.setText('◂  Hide settings' if on else '▸  Show settings')

    def _group(self, name):
        return [row for row in self.rows.values() if row.setting.group == name]

    def _noise_table(self):
        self.noise = W.QTableWidget(13, 6, showGrid=False, wordWrap=True, editTriggers=W.QTableWidget.NoEditTriggers,
                                    selectionMode=W.QTableWidget.NoSelection, focusPolicy=QtCore.Qt.NoFocus)
        self.noise.setHorizontalHeaderLabels(['Error', 'Enters at', 'Normal', 'New noise', 'Harsh', 'What handles it'])
        self.noise.horizontalHeader().setDefaultAlignment(QtCore.Qt.AlignLeft)
        self.noise.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        self.noise.verticalHeader().hide()
        self.noise.verticalHeader().setDefaultSectionSize(52)
        return self.noise

    def _right(self):
        side = self.right = W.QVBoxLayout()
        self.status = Status(wordWrap=True)
        self.status.setText('Choose the settings, then press Start car')
        self.status.setMinimumHeight(66)
        self.panel_button = W.QPushButton('◂  Hide settings', checkable=True, checked=True, toggled=self._show_panel)
        self.panel_button.setStyleSheet('QPushButton:checked { background: #e4e0d6; color: #26241f; font-weight: normal; }')
        line = W.QHBoxLayout()
        line.addWidget(self.status, 1)
        self.views_button = W.QPushButton('Show RViz and Gazebo', clicked=self.show_views, enabled=False)
        line.addWidget(self.views_button, 0, QtCore.Qt.AlignTop)
        line.addWidget(self.panel_button, 0, QtCore.Qt.AlignTop)
        side.addLayout(line)
        self.tabs = W.QTabWidget()
        side.addWidget(self.tabs, 1)
        live = W.QWidget()
        column = W.QVBoxLayout(live)
        self.live = Live(self.cfg)
        self.sensors, pick = self._choice(plots.SENSORS, 0, self.redraw)
        pick.insertWidget(0, W.QLabel('Sensor'))
        column.addLayout(pick)
        self.sensor_words = W.QLabel(objectName='effect', wordWrap=True)
        column.addWidget(self.sensor_words)
        column.addWidget(self.live, 1)
        self.tabs.addTab(live, 'Live')
        done = W.QWidget()
        column = W.QVBoxLayout(done)
        self.card = W.QLabel(textFormat=QtCore.Qt.RichText)
        self.card.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        column.addWidget(self.card)
        self.proof = W.QLabel(wordWrap=True)
        column.addWidget(self.proof)
        self.plot_name = Menu()
        self.plot_name.addItems(plots.FIGURES)
        self.plot_name.currentTextChanged.connect(self.show_plot)
        line = W.QHBoxLayout()
        line.addWidget(W.QLabel('Plot'))
        line.addWidget(self.plot_name)
        line.addStretch(1)
        self.replay_button = W.QPushButton('Replay', clicked=self.start_replay, enabled=False)
        self.export_button = W.QPushButton('Save plots and data', clicked=self.export, enabled=False)
        line.addWidget(self.replay_button)
        line.addWidget(self.export_button)
        column.addLayout(line)
        self.plot_words = W.QLabel(objectName='effect', wordWrap=True)
        column.addWidget(self.plot_words)
        self.plot_place = W.QVBoxLayout()
        column.addLayout(self.plot_place, 1)
        self.plot = None
        self.tabs.addTab(done, 'Result')
        self.tabs.setTabEnabled(1, False)
        self.tabs.addTab(self._compare(), 'Compare')
        self.noise_tab = self.tabs.addTab(self._noise_table(), 'Noise levels')
        self.tabs.setTabVisible(self.noise_tab, False)
        return side

    def _compare(self):
        """Recorded benchmark results. The same for every run, so nothing here changes while the car drives."""
        page = W.QWidget()
        column = W.QVBoxLayout(page)
        self.compared, pick = self._choice(compare_page.NOISES, 0, lambda: self._show_compared())
        pick.insertWidget(0, W.QLabel('Recorded with'))
        pick.addStretch(1)
        column.addLayout(pick)
        self.compare_place = column
        self.compare_plot = None
        self._show_compared()
        return page

    def _show_compared(self):
        if self.compare_plot:
            self.compare_place.removeWidget(self.compare_plot)
            self.compare_plot.deleteLater()
        self.compare_plot = Canvas(compare_page.figure(self.compared.checkedButton().text()))
        self.compare_place.addWidget(self.compare_plot, 1)

    # ---- the two views
    def _viewer_windows(self):
        """[RViz, Gazebo], each None while it is not open."""
        if not (self.process and self.opened and self.opened['viewers']):
            return [None, None]
        found = self.screen_.windows()
        return [next((ids[0] for name, ids in found.items() if word in name), None) for word in ('rviz', 'gz')]

    def _place_views(self, front=False):
        """RViz on the left half, Gazebo on the right half, a strip for the buttons below them."""
        room = self.room
        width, height = room.width() // 2, room.height() - ViewBar.HEIGHT - TITLE - EDGE
        windows = self._viewer_windows()
        for i, window in enumerate(windows):
            if window:
                self.screen_.place(window, room.x() + i * width, room.y(), width - 2 * EDGE, height, front)
        self.bar.setGeometry(room.x(), room.y() + room.height() - ViewBar.HEIGHT, room.width(), ViewBar.HEIGHT)
        return all(windows)

    def show_views(self):
        """Half and half: RViz and Gazebo side by side, in front of the settings. 'Back' or Alt+Tab returns."""
        self.bar.follow()
        self._place_views(front=True)
        self.bar.show()
        self.half_since = time.monotonic()
        # A repeated position is ignored, so once the strip is on the screen move it a little and then into place.
        QtCore.QTimer.singleShot(300, lambda: self.bar.move(self.bar.x(), self.bar.y() - 2))
        QtCore.QTimer.singleShot(500, self._place_views)

    def show_settings(self):
        """The settings window over the whole screen. A window comes to the front only when it is newly shown."""
        self.bar.hide()
        self.hide()
        self.showMaximized()
        self.raise_()
        self.activateWindow()

    def enterEvent(self, event):
        """The mouse can reach this window in the half-and-half view only after Alt+Tab, so put the strip away then."""
        QtCore.QTimer.singleShot(400, self._back_by_mouse)
        super().enterEvent(event)

    def _back_by_mouse(self):
        if self.bar.isVisible() and self.underMouse() and time.monotonic() - self.half_since > 1.5:
            self.bar.hide()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self.isMaximized():
            self.room = QtCore.QRect(0, 0, self.width() + 2 * EDGE, self.height() + TITLE + EDGE)

    def _follow_views(self):
        """Put RViz and Gazebo in their halves once both have opened, then come back in front of them."""
        if self.process and self.opened['viewers'] and not self.placed and self.tick_count % 4 == 0 and all(self._viewer_windows()):
            self.placed = self._place_views()
            if not self.bar.isVisible():
                self.show_settings()
        self.views_button.setEnabled(self.process is not None and self.placed)
        if self.bar.isVisible():
            self.bar.follow()

    # ---- settings
    @property
    def task(self):
        return self.tasks.checkedId() + 1

    @property
    def floor(self):
        return self.floors.checkedButton().text()

    @property
    def level(self):
        return self.levels.checkedButton().text()

    def changed(self):
        return {name: row.value for name, row in self.rows.items() if row.changed}

    def seed(self):
        row = self.rows['sensor_noise_adapter.seed']
        return row.value if row.changed else row.setting.normal

    def _show_more(self, on):
        self.more.setVisible(on)
        self.more_button.setText(('▾' if on else '▸') + '  More settings')
        self.tabs.setTabVisible(self.noise_tab, on)

    def _choice_changed(self):
        self.noise_words.setText(run_settings.NOISE[self.level][1])
        self.floor_words.setText(run_settings.FLOORS[self.floor][1])
        for row in self.rows.values():
            row.use_for(self.task, self.level)
        self._show_changes()
        if self.setting_up and self.result is None:
            self.live.preview(self.task)

    def _show_changes(self, *_):
        """One line above Start: what differs from normal, or what must be fixed first."""
        clash = run_settings.clash(self.changed())
        for name, row in self.rows.items():
            row.show_state(clash[1] if clash and clash[0] == name else '')
        wrong = [r.setting.name for n, r in self.rows.items() if r.acts and (r.problem or (clash and clash[0] == n))]
        names = [self.rows[n].setting.name for n in self.changed()]
        self.changes.setText(f"Fix first: {', '.join(wrong)}" if wrong else f"Changed: {', '.join(names)}" if 0 < len(names) < 4 else f"Changed: {', '.join(names[:3])} and {len(names) - 3} more" if names else 'All settings are normal')
        self.changes.setStyleSheet(f"color: {WRONG if wrong else CHANGED if names else '#5d5a52'}; font-weight: {'bold' if wrong or names else 'normal'};")
        self.reset_all.setEnabled(self.setting_up and bool(wrong or names))
        self.start_button.setEnabled(not wrong and self.replay is None and not self.driving and self.stopping_since is None)
        if self.process and self.setting_up and self.stopping_since is None:
            self.status.setText(self._opening_words())
        self._fill_noise()

    def _fill_noise(self):
        for r, row in enumerate(noise_rows(self.seed())):
            for c, words in enumerate(row):
                item = W.QTableWidgetItem(words)
                if (c == {'New noise': 3, 'Harsh': 4}.get(self.level) and words not in ('same', 'none')) or c == 0:
                    font = item.font()
                    font.setBold(True)
                    item.setFont(font)
                self.noise.setItem(r, c, item)

    def put(self, task, noise, changed, floor='Plain'):
        """Fill the window from a saved set or an earlier run."""
        self.tasks.button(task - 1).setChecked(True)
        self.levels.button(list(run_settings.NOISE).index(noise)).setChecked(True)
        self.floors.button(list(run_settings.FLOORS).index(floor)).setChecked(True)
        for name, row in self.rows.items():
            row.set(changed.get(name, row.setting.normal))

    def save_set(self):
        SETS.mkdir(parents=True, exist_ok=True)
        name, _ = W.QFileDialog.getSaveFileName(self, 'Save these settings', str(SETS / 'my settings.json'), 'Settings (*.json)')
        if name:
            path = Path(name).with_suffix('.json')
            run_settings.save(path, self.task, self.level, self.changed(), self.floor)
            self.status.setText(f'Saved as {path.stem}')

    def load_set(self):
        name, _ = W.QFileDialog.getOpenFileName(self, 'Load settings', str(SETS if SETS.exists() else ROOT), 'Settings (*.json)')
        if name:
            try:
                self.put(**run_settings.load(name))
                self.status.setText(f'Loaded {Path(name).stem}. Press Start car to run it.')
            except (ValueError, OSError) as problem:
                self.status.setText(f'Not loaded. {problem}')

    # ---- running
    @property
    def driving(self):
        return self.process is not None and self.run.state == 'driving'

    @property
    def setting_up(self):
        """True while settings may change: before the car has moved, and between runs."""
        return self.process is None or self.run.state in (None, 'opening', 'ready')

    def wanted(self):
        return dict(task=self.task, level=self.level, floor=self.floor, seed=self.seed(), changed=self.changed(), viewers=self.viewers.isChecked())

    def _opening_words(self):
        if self.wanted() != self.opened:
            return 'Your changes need the simulator to open again. Start car does that first, then drives.'
        if self.run.state == 'ready':
            return 'Ready. The car is standing still. Change the settings if you like, then press Start car.'
        return 'Opening the simulator. The car starts when it is ready.' if self.start_when_ready else 'Opening the simulator. The car stands still until you press Start car.'

    def start(self):
        """Start the car, or let it continue after Stop car."""
        if self.process is None:
            self.open_simulator(start=True)
        elif self.setting_up and self.wanted() != self.opened:
            self.end(then=lambda: self.open_simulator(start=True))
        elif self.run.state in ('ready', 'stopped'):
            self._drive()
        else:
            self.start_when_ready = True
            self.status.setText(self._opening_words())

    def _drive(self):
        self.start_when_ready = False
        self.tell('start')
        graph = plots.graph_folder(self.opened['task'], run_settings.NOISE[self.opened['level']][0])
        if self.run.state == 'ready' and not (graph / 'ros_nodes.csv').exists():   # once per kind of run; it briefly listens to every topic
            self.graph = subprocess.Popen([sys.executable, str(ROOT / 'scripts/ros_graph.py'), str(graph), '--wait', '4'],
                                          env=self.env, stdin=subprocess.DEVNULL, stdout=self.log, stderr=subprocess.STDOUT)
        self.start_button.setEnabled(False)

    def tell(self, word):
        try:
            self.process.stdin.write(word + '\n')
            self.process.stdin.flush()
        except OSError:      # it has just ended by itself
            pass

    def open_simulator(self, start=False):
        """Open everything with the car standing still."""
        if other_simulators():
            self.status.setText('Another simulation is already open. Close it, then press Start car.')
            return
        self.opened, self.start_when_ready = self.wanted(), start
        task, level, seed, changed = (self.opened[k] for k in ('task', 'level', 'seed', 'changed'))
        noisy = run_settings.NOISE[level][0]
        folder = RESULTS / f"{datetime.now():%Y-%m-%d_%H%M%S}_task{task}_{level.lower().replace(' ', '_')}_seed{seed}"
        folder.mkdir(parents=True)
        self.partition = f'window_{os.getpid()}_{int(time.time())}'
        self.env = dict(os.environ, GZ_PARTITION=self.partition, ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID', '92'))
        command = [sys.executable, str(ROOT / 'scripts/evaluate_simulation.py'), '--task', str(task),
                   '--noisy', noisy, '--seed', str(seed), '--output', str(folder), '--hold',
                   '--floor', run_settings.FLOORS[self.opened['floor']][0]]
        if self.opened['viewers']:
            command.append('--viewers')
        run_settings.save(folder / 'settings.json', task, level, changed, self.opened['floor'])
        extra = run_settings.ros_parameters(changed)
        if extra:
            (folder / 'settings.yaml').write_text(yaml.safe_dump(extra))
            command += ['--extra-params', str(folder / 'settings.yaml')]
        self.log = (folder / 'window.log').open('w')
        self.process = subprocess.Popen(command, env=self.env, stdin=subprocess.PIPE, stdout=self.log, stderr=subprocess.STDOUT,
                                        text=True, start_new_session=True)
        self.samples = folder / f'task{task}-{noisy}-{seed}-samples.jsonl'
        self._begin(task)
        self.live.preview(task)
        self.status.setText(self._opening_words())

    def _begin(self, task):
        self.run, self.tab, self.result, self.replay, self.stopping_since = RunData(task), {}, None, None, None
        self.live.task = None
        self.tabs.setCurrentIndex(0)
        self.tabs.setTabEnabled(1, False)
        self._buttons()

    def _buttons(self):
        busy, closing = self.process is not None, self.stopping_since is not None
        self.inputs.setEnabled(self.setting_up and not closing and self.replay is None)
        self._show_changes()
        self.start_button.setText('Continue' if busy and self.run.state == 'stopped' else 'Start car')
        self.stop_button.setEnabled(self.driving and not closing)
        self.end_button.setEnabled((busy and not closing) or self.replay is not None)
        self.end_button.setText('End replay' if self.replay is not None else 'Close simulator' if busy and self.setting_up else 'End run')
        self.export_button.setEnabled(not busy and self.result is not None)
        self.replay_button.setEnabled(not busy and self.result is not None)

    def stop(self):
        """Stop the car where it is. The simulator stays open and Start car continues."""
        self.tell('stop')
        self.stop_button.setEnabled(False)

    def end(self, _=False, then=None):
        """Close the simulator, or leave the replay."""
        if self.replay is not None:
            self.load(self.samples)
        elif self.process and self.stopping_since is None:
            self.next = then
            self.stopping_since = time.monotonic()
            self.tell('end')
            self._buttons()
            self.status.setText('Opening the simulator again with your settings' if then else 'Closing the simulator')

    def tick(self):
        self.tick_count += 1
        self._follow_views()
        if self.replay is not None:
            self._replay_tick()
        elif self.process:
            before = self.run.state
            self.run.read_new(self.samples)
            self.run.read_log(self._launch_log())
            state = self.run.state
            if self.stopping_since is None:
                if state != before:
                    self._buttons()
                    if before == 'ready':
                        self.live.task = None      # draw the axes again for the run
                if state == 'ready' and self.start_when_ready:
                    self._drive()
                elif state == 'driving':
                    self._say_status()
                    self.redraw()
                elif state == 'stopped' and before != state:
                    self.redraw()
                    self.status.setText(f'Stopped at {self.run.truth[-1][1]:.1f} m. Press Continue or End run. This run no longer counts as a pass.')
            elif time.monotonic() - self.stopping_since > 25:
                close_run(self.partition)
            if self.process.poll() is not None:
                self._ended()

    def _launch_log(self):
        return self.samples.with_name(self.samples.name.replace('-samples.jsonl', '-launch.log'))

    def _say_status(self, before=''):
        why = self.run.why_still()
        self.status.setText(before + self.run.status(), 'stop' if why and why[0] else 'wait' if why else '')

    def _ended(self):
        self.process.wait()
        close_run(self.partition)
        self.log.close()
        self.run.read_new(self.samples)
        state, then, asked = self.run.state, self.next, self.stopping_since is not None
        self.process = self.next = self.stopping_since = None
        self.start_when_ready = self.placed = False
        if self.bar.isVisible():
            self.show_settings()
        folder = self.samples.parent
        if state in ('driving', 'stopped') and self.run.truth:
            self.load(self.samples)
        elif asked or state == 'ready':
            shutil.rmtree(folder, ignore_errors=True)     # opened by this window and never driven
            self.status.setText('The simulator is closed. Press Start car to open it again and drive.')
            self._buttons()
        else:
            self.status.setText(f'The simulator did not start. The reason is in {folder.name}/window.log')
            self._buttons()
        if then:
            then()

    def closeEvent(self, event):
        self.bar.hide()
        if self.process:
            self.tell('end')
            try:
                self.process.wait(timeout=25)
            except subprocess.TimeoutExpired:
                pass
            close_run(self.partition)
            if self.setting_up:
                self.log.close()
                shutil.rmtree(self.samples.parent, ignore_errors=True)
        event.accept()

    # ---- looking at a finished run
    def choose_run(self):
        folder = W.QFileDialog.getExistingDirectory(self, 'Open a run folder', str(RESULTS if RESULTS.exists() else ROOT.parent))
        if folder:
            try:
                samples = plots.find_samples(folder)
            except IndexError:
                self.status.setText('That folder has no recorded run')
                return
            if self.process:
                self.end(then=lambda: self.load(samples))
            else:
                self.load(samples)

    def load(self, samples):
        self.samples, self.replay = Path(samples), None
        W.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            self.run, self.tab, self.result, _ = plots.analyse(self.samples)
        finally:
            W.QApplication.restoreOverrideCursor()
        self.live.task = None
        noise = {'clean': 'Clean', 'normal noise': 'Normal', 'new noise': 'New noise', 'harsh noise': 'Harsh'}[self.result['noise']]
        settings = self.samples.with_name('settings.json')
        self.result_floor = 'Plain'
        if settings.exists():
            saved = run_settings.load(settings)
            changed, self.result_floor = saved['changed'], saved['floor']
        else:
            seed = self.result['seed']
            changed = {} if noise == 'Clean' or seed == 21 else {'sensor_noise_adapter.seed': seed}
        self.put(self.run.task, noise, changed, self.result_floor)
        self.proof.setText(self._proof(changed))
        self.redraw()
        self.run.read_log(self._launch_log())
        why = self.run.why_still()
        self.status.setText(plots.headline(self.result) + (f". {'Safety stop' if why[0] else 'The car was waiting'}: {why[1]}." if why else ''),
                            '' if not why else 'stop' if why[0] else 'wait')
        self.card.setText(self._card_html())
        self.tabs.setTabEnabled(1, True)
        self.tabs.setCurrentIndex(1)
        self.show_plot()
        self._buttons()

    def _card_html(self):
        rows, small = plots.card(self.result)
        cells = [f"<td style='padding:3px 14px 3px 0'>{a}</td><td style='padding:3px 22px 3px 0; font-weight:bold'>{b}</td>" for a, b in rows + small]
        half = (len(cells) + 1) // 2
        lines = [f"<tr>{cells[i]}{cells[i + half] if i + half < len(cells) else ''}</tr>" for i in range(half)]
        title = f"Task {self.result['task']}, {self.result['noise']}, seed {self.result['seed']}" + (', corridor floor' if self.result_floor == 'Corridor' else '')
        return f"<div style='font-size:13pt'>{title}</div><table style='font-size:11pt'>{''.join(lines)}</table><div style='font-size:10pt; color:#5d5a52'>Typical = RMS, an average in which big errors count more.</div>"

    def _proof(self, changed):
        """The changed settings beside the values the car's programs reported during the run."""
        report = self.samples.with_name('actual-resolved-params.json')
        rows = run_settings.confirm(changed, json.loads(report.read_text()) if report.exists() else {})
        if not rows:
            return 'All settings were normal.'
        fine = all(same for *_, same in rows)
        self.proof.setStyleSheet(f"font-weight: bold; color: {'#26241f' if fine else WRONG};")
        self.proof.setToolTip('\n'.join(f'{s.name}: set to {asked:g}, normally {s.normal:g}, the car reported {"nothing" if got is None else f"{got:g}"}'
                                        for s, asked, got, _ in rows))
        if fine:
            words = ', '.join(f'{s.name} {asked:g} (normally {s.normal:g})' for s, asked, *_ in rows[:3])
            more = f' and {len(rows) - 3} more' if len(rows) > 3 else ''
            return f'The car used your changes: {words}{more}.'
        return 'Check this run: ' + '. '.join(f'{s.name} was set to {asked:g}, but the car ' + ('did not report it' if got is None else f'used {got:g}')
                                              for s, asked, got, same in rows if not same) + '.'

    def show_plot(self, *_):
        self.plot_words.setText(plots.MEANING[self.plot_name.currentText()])
        if self.result is None:
            return
        if self.plot:
            self.plot_place.removeWidget(self.plot)
            self.plot.deleteLater()
        self.plot = Canvas(plots.FIGURES[self.plot_name.currentText()][1](self.run, self.tab, self.result, self.cfg))
        self.plot_place.addWidget(self.plot, 1)

    def redraw(self, *_):
        self.sensor_words.setText(plots.MEANING[self.sensors.checkedButton().text()])
        if self.run is None:
            return
        if self.process or self.replay is not None:
            self.tab = table(self.run, self.cfg)
        self.live.show(self.run, self.tab, self.sensors.checkedButton().text())

    def start_replay(self):
        ended = self.run.still_since, self.run.gave_up, self.run.no_way_round
        self._begin(self.run.task)
        self.replay_end = ended
        self.replay = self.samples.open()
        self.replay_from = time.monotonic()
        self._buttons()

    def _replay_tick(self):
        until, line = time.monotonic() - self.replay_from, True
        while self.run.now < until and line:
            line = self.replay.readline()
            if line:
                row = json.loads(line)
                self.run.feed(row['topic'], row['message'])
        if not line:
            self.load(self.samples)
            return
        since, gave_up, no_way_round = self.replay_end
        if since is not None and self.run.now >= since:
            self.run.gave_up, self.run.no_way_round = gave_up, no_way_round
        self._say_status('Replay. ')
        self.redraw()

    def export(self):
        W.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            folder, _ = plots.export(self.samples)
        finally:
            W.QApplication.restoreOverrideCursor()
        self.status.setText(f'Saved in {folder.parent.name}/{folder.name}')
        if '/mnt/' in str(folder):   # opens the folder in Windows
            place = subprocess.run(['wslpath', '-w', str(folder)], capture_output=True, text=True).stdout.strip()
            subprocess.Popen(['explorer.exe', place], cwd='/mnt/c', stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--open', type=Path, help='open a finished run folder or samples file')
    parser.add_argument('--picture', type=Path, help='save pictures of the window here and close (for checking)')
    args = parser.parse_args()
    if os.environ.get('DISPLAY'):
        os.environ.setdefault('QT_QPA_PLATFORM', 'xcb')      # only X11 windows can be put in place; RViz and Gazebo inherit this
    app = W.QApplication(sys.argv[:1])
    signal.signal(signal.SIGINT, lambda *_: window.close())
    window = Window()
    room = app.primaryScreen().availableGeometry()
    window.resize(min(1720, room.width() - 40), min(980, room.height() - 60))
    window.show() if args.picture else window.showMaximized()
    if args.open:
        window.load(plots.find_samples(args.open))
    elif not args.picture:
        QtCore.QTimer.singleShot(300, window.open_simulator)
    if args.picture:
        def grab():
            args.picture.mkdir(parents=True, exist_ok=True)
            for i, name in enumerate(('live', 'result')):
                window.tabs.setCurrentIndex(i)
                for _ in range(8):
                    app.processEvents()
                    time.sleep(.05)
                window.grab().save(str(args.picture / f'{name}.png'))
            window.close()
        QtCore.QTimer.singleShot(1500, grab)
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())
