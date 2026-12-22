#!/usr/bin/env python3
"""The simulation window: choose a run, change its settings, watch it, read the result.

It starts the existing evaluator, which starts the existing launch file. It only reads the
recording the evaluator writes, so nothing here can reach the robot.
"""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets as W
import matplotlib
matplotlib.use('Qt5Agg')
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as Canvas
from matplotlib.figure import Figure
import yaml

import run_plots as plots
import run_settings
from run_control import close_run, other_simulators
from run_data import ROOT, RunData, robot_config, table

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
    """Error, where it enters, normal, what harsh adds, what handles it. Harsh values come from the seed."""
    h = plots.harsh_values(seed)
    left, right = ((s - 1) * 100 for s in h['motor_scales'])
    return [
        ('Wheel counting steps', 'Wheel sensors', '453.2 counts per turn', 'same', 'Filter: measurement noise'),
        ('Wheels not equal', 'Wheel sensors', 'up to ±0.5% each', 'same', 'Gyro corrects the turning'),
        ('Wheel slip', 'Wheel sensors', 'none', '3 to 15%, in 2 s bursts', 'Stop point is past the line'),
        ('Gyro shake', 'Gyro', '0.001 rad/s', 'same', 'Filter: measurement noise'),
        ('Gyro offset', 'Gyro', '0.003 rad/s', 'same', 'Measured while standing still'),
        ('Distance error', 'Distance sensor', '4%, at least 1 cm', 'same', 'Starts turning early'),
        ('Distance limit', 'Distance sensor', '1.2 m', f"{h['tof_cap_m']:.2f} m", 'Path clears a box in less'),
        ('Missing readings', 'Distance sensor', '3%', '15%', 'Car stops until one returns'),
        ('Motors not equal', 'Wheel commands', 'none', f'left {left:+.1f}%, right {right:+.1f}%', 'Lane following corrects it'),
        ('Command delay', 'Wheel commands', 'none', '0.1 to 0.3 s', 'Dropped if older than 0.4 s'),
        ('Slow camera', 'Camera', '30 frames/s set', f"{h['camera_fps']:.0f} frames/s set", 'Car stops if lane is 0.5 s old')]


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
                (plots.WHEELS, 1.6, '--', 'Wheels only'), (plots.TRUE, 2.4, '-', 'True path'), (plots.FILTER, 2, '-', 'Where the car believes it is')]]
        self.dot, = self.road.plot([], [], 'o', ms=9, color=plots.TRUE)
        self.road.set(xlim=(0, plots.TAPE_END_M + .1), ylim=(-.62, .62), yticks=[-.4, 0, .4], xlabel='Along the road (m)')
        self.road.legend(loc='lower center', bbox_to_anchor=(.5, 1), ncol=3)
        self.close.set_title('Close-up, true scale, with the 2σ ellipse', fontsize=12)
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
        self.draw_idle()


class Window(W.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Autonomous car simulation')
        self.setStyleSheet(STYLE)
        self.cfg = robot_config()
        self.process = self.run = self.samples = self.partition = None
        self.stopping_since = self.replay = None
        self.tab, self.result = {}, None
        body = W.QWidget()
        self.setCentralWidget(body)
        row = W.QHBoxLayout(body)
        row.setContentsMargins(18, 14, 18, 14)
        row.setSpacing(22)
        row.addLayout(self._left())
        row.addLayout(self._right(), 1)
        self.timer = QtCore.QTimer(self, interval=250, timeout=self.tick)
        self.timer.start()
        self._choice_changed()

    # ---- layout
    def _choice(self, names, pick):
        """A line of buttons where exactly one is on."""
        group, line = W.QButtonGroup(self), W.QHBoxLayout()
        for i, name in enumerate(names):
            button = W.QPushButton(name, checkable=True, checked=i == pick)
            group.addButton(button, i)
            line.addWidget(button, 1)
        group.idToggled.connect(lambda _, on: on and self._choice_changed())
        return group, line

    def _left(self):
        side = W.QVBoxLayout()
        self.inputs = W.QWidget()
        column = W.QVBoxLayout(self.inputs)
        column.setContentsMargins(0, 0, 14, 0)
        self.tasks, line = self._choice(['Task 1: follow the lane', 'Task 2: avoid two boxes'], 1)
        column.addWidget(W.QLabel('Task', objectName='heading'))
        column.addLayout(line)
        self.levels, line = self._choice(list(run_settings.NOISE), 1)
        column.addWidget(W.QLabel('Noise level', objectName='heading'))
        column.addLayout(line)
        self.noise_words = W.QLabel(objectName='effect', wordWrap=True)
        column.addWidget(self.noise_words)
        column.addWidget(W.QLabel('Settings', objectName='heading'))
        self.rows = {s.id: Row(s) for s in run_settings.SETTINGS}
        for row in self.rows.values():
            row.edited.connect(self._show_changes)
        for row in self._group('Main'):
            column.addWidget(row)
        self.viewers = W.QCheckBox('Also open the 3D view and the car camera')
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
        side.addWidget(scroll, 1)
        line = W.QHBoxLayout()
        self.changes = W.QLabel(wordWrap=True)
        self.reset_all = W.QPushButton('Reset all', clicked=lambda: [row.reset() for row in self.rows.values()])
        line.addWidget(self.changes, 1)
        line.addWidget(self.reset_all)
        side.addLayout(line)
        line = W.QHBoxLayout()
        self.start_button = W.QPushButton('Start', objectName='start', clicked=self.start)
        self.stop_button = W.QPushButton('Stop', objectName='stop', clicked=self.stop, enabled=False)
        line.addWidget(self.start_button, 2)
        line.addWidget(self.stop_button, 1)
        side.addLayout(line)
        return side

    def _group(self, name):
        return [row for row in self.rows.values() if row.setting.group == name]

    def _noise_table(self):
        self.noise = W.QTableWidget(11, 5, showGrid=False, wordWrap=True, editTriggers=W.QTableWidget.NoEditTriggers,
                                    selectionMode=W.QTableWidget.NoSelection, focusPolicy=QtCore.Qt.NoFocus)
        self.noise.setHorizontalHeaderLabels(['Error', 'Enters at', 'Normal', 'Harsh adds', 'What handles it'])
        self.noise.horizontalHeader().setDefaultAlignment(QtCore.Qt.AlignLeft)
        self.noise.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        self.noise.verticalHeader().hide()
        self.noise.verticalHeader().setDefaultSectionSize(52)
        return self.noise

    def _right(self):
        side = W.QVBoxLayout()
        self.status = W.QLabel('Choose a run and press Start', wordWrap=True)
        self.status.setStyleSheet('font-size: 19pt; font-weight: bold;')
        self.status.setMinimumHeight(66)
        side.addWidget(self.status)
        self.tabs = W.QTabWidget()
        side.addWidget(self.tabs, 1)
        live = W.QWidget()
        column = W.QVBoxLayout(live)
        self.live = Live(self.cfg)
        self.sensor = W.QComboBox()
        self.sensor.addItems(plots.SENSORS)
        self.sensor.currentTextChanged.connect(self.redraw)
        column.addWidget(self.live, 1)
        pick = W.QHBoxLayout()
        pick.addStretch(1)
        pick.addWidget(W.QLabel('Sensor'))
        pick.addWidget(self.sensor)
        column.addLayout(pick)
        self.tabs.addTab(live, 'Live')
        done = W.QWidget()
        column = W.QVBoxLayout(done)
        self.card = W.QLabel(textFormat=QtCore.Qt.RichText)
        self.card.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        column.addWidget(self.card)
        self.proof = W.QLabel(wordWrap=True)
        column.addWidget(self.proof)
        self.plot_name = W.QComboBox()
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
        self.plot_place = W.QVBoxLayout()
        column.addLayout(self.plot_place, 1)
        self.plot = None
        self.tabs.addTab(done, 'Result')
        self.tabs.setTabEnabled(1, False)
        self.tabs.addTab(self._noise_table(), 'Noise levels')
        self.tabs.setTabVisible(2, False)
        return side

    # ---- settings
    @property
    def task(self):
        return self.tasks.checkedId() + 1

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
        self.tabs.setTabVisible(2, on)

    def _choice_changed(self):
        self.noise_words.setText(run_settings.NOISE[self.level][1])
        for row in self.rows.values():
            row.use_for(self.task, self.level)
        self._show_changes()
        if self.process is None and self.result is None:
            self.live.preview(self.task)

    def _show_changes(self):
        """One line above Start: what differs from normal, or what must be fixed first."""
        clash = run_settings.clash(self.changed())
        for name, row in self.rows.items():
            row.show_state(clash[1] if clash and clash[0] == name else '')
        wrong = [r.setting.name for n, r in self.rows.items() if r.acts and (r.problem or (clash and clash[0] == n))]
        names = [self.rows[n].setting.name for n in self.changed()]
        self.changes.setText(f"Fix first: {', '.join(wrong)}" if wrong else f"Changed: {', '.join(names)}" if 0 < len(names) < 4 else f"Changed: {', '.join(names[:3])} and {len(names) - 3} more" if names else 'All settings are normal')
        self.changes.setStyleSheet(f"color: {WRONG if wrong else CHANGED if names else '#5d5a52'}; font-weight: {'bold' if wrong or names else 'normal'};")
        self.reset_all.setEnabled(self.process is None and bool(wrong or names))
        self.start_button.setEnabled(self.process is None and not wrong)
        self._fill_noise()

    def _fill_noise(self):
        for r, row in enumerate(noise_rows(self.seed())):
            for c, words in enumerate(row):
                item = W.QTableWidgetItem(words)
                if (c == 3 and self.level == 'Harsh' and words != 'same') or c == 0:
                    font = item.font()
                    font.setBold(True)
                    item.setFont(font)
                self.noise.setItem(r, c, item)

    def put(self, task, noise, changed):
        """Fill the window from a saved set or an earlier run."""
        self.tasks.button(task - 1).setChecked(True)
        self.levels.button(list(run_settings.NOISE).index(noise)).setChecked(True)
        for name, row in self.rows.items():
            row.set(changed.get(name, row.setting.normal))

    def save_set(self):
        SETS.mkdir(parents=True, exist_ok=True)
        name, _ = W.QFileDialog.getSaveFileName(self, 'Save these settings', str(SETS / 'my settings.json'), 'Settings (*.json)')
        if name:
            path = Path(name).with_suffix('.json')
            run_settings.save(path, self.task, self.level, self.changed())
            self.status.setText(f'Saved as {path.stem}')

    def load_set(self):
        name, _ = W.QFileDialog.getOpenFileName(self, 'Load settings', str(SETS if SETS.exists() else ROOT), 'Settings (*.json)')
        if name:
            try:
                self.put(**run_settings.load(name))
                self.status.setText(f'Loaded {Path(name).stem}. Press Start to run it.')
            except (ValueError, OSError) as problem:
                self.status.setText(f'Not loaded. {problem}')

    # ---- running
    def start(self):
        if other_simulators():
            self.status.setText('Another simulation is already running. Close it first.')
            return
        task, level, seed, changed = self.task, self.level, self.seed(), self.changed()
        noisy = run_settings.NOISE[level][0]
        folder = RESULTS / f"{datetime.now():%Y-%m-%d_%H%M%S}_task{task}_{level.lower()}_seed{seed}"
        folder.mkdir(parents=True)
        self.partition = f'window_{os.getpid()}_{int(time.time())}'
        env = dict(os.environ, GZ_PARTITION=self.partition, ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID', '92'))
        command = [sys.executable, str(ROOT / 'scripts/evaluate_simulation.py'), '--task', str(task),
                   '--noisy', noisy, '--seed', str(seed), '--output', str(folder)]
        if self.viewers.isChecked():
            command.append('--viewers')
        run_settings.save(folder / 'settings.json', task, level, changed)
        extra = run_settings.ros_parameters(changed)
        if extra:
            (folder / 'settings.yaml').write_text(yaml.safe_dump(extra))
            command += ['--extra-params', str(folder / 'settings.yaml')]
        self.log = (folder / 'window.log').open('w')
        self.process = subprocess.Popen(command, env=env, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        graph = plots.graph_folder(task, noisy)
        if not (graph / 'ros_nodes.csv').exists():   # once per kind of run; it briefly listens to every topic
            self.graph = subprocess.Popen([sys.executable, str(ROOT / 'scripts/ros_graph.py'), str(graph), '--wait', '12'],
                                          env=env, stdout=self.log, stderr=subprocess.STDOUT)
        self.samples = folder / f'task{task}-{noisy}-{seed}-samples.jsonl'
        self._begin(task)
        self.status.setText('Starting the simulator')

    def _begin(self, task):
        self.run, self.tab, self.result, self.replay, self.stopping_since = RunData(task), {}, None, None, None
        self.live.task = None
        self.tabs.setCurrentIndex(0)
        self.tabs.setTabEnabled(1, False)
        self._buttons()

    def _buttons(self):
        busy = self.process is not None
        self.inputs.setEnabled(not busy)
        self._show_changes()
        self.stop_button.setEnabled(busy or self.replay is not None)
        self.export_button.setEnabled(not busy and self.result is not None)
        self.replay_button.setEnabled(not busy and self.result is not None)

    def stop(self):
        if self.replay is not None:
            self.load(self.samples)
        elif self.process and self.stopping_since is None:
            self.stopping_since = time.monotonic()
            self.process.send_signal(signal.SIGINT)
            self.status.setText('Stopping the simulator')

    def tick(self):
        if self.replay is not None:
            self._replay_tick()
        elif self.process:
            self.run.read_new(self.samples)
            if self.stopping_since is None and self.run.now:
                self.status.setText(self.run.status())
                self.redraw()
            if self.stopping_since and time.monotonic() - self.stopping_since > 25:
                close_run(self.partition)
            if self.process.poll() is not None:
                self._ended()

    def _ended(self):
        self.process.wait()
        close_run(self.partition)
        self.log.close()
        self.process = None
        if self.samples.exists() and self.samples.stat().st_size and self.run.truth:
            self.load(self.samples)
        else:
            self.status.setText(f'The simulator did not start. The reason is in {self.samples.parent.name}/window.log')
            self._buttons()

    def closeEvent(self, event):
        if self.process:
            self.stop()
            try:
                self.process.wait(timeout=25)
            except subprocess.TimeoutExpired:
                pass
            close_run(self.partition)
        event.accept()

    # ---- looking at a finished run
    def choose_run(self):
        folder = W.QFileDialog.getExistingDirectory(self, 'Open a run folder', str(RESULTS if RESULTS.exists() else ROOT.parent))
        if folder:
            try:
                self.load(plots.find_samples(folder))
            except IndexError:
                self.status.setText('That folder has no recorded run')

    def load(self, samples):
        self.samples, self.replay = Path(samples), None
        W.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            self.run, self.tab, self.result, _ = plots.analyse(self.samples)
        finally:
            W.QApplication.restoreOverrideCursor()
        self.live.task = None
        noise = {'clean': 'Clean', 'normal noise': 'Normal', 'harsh noise': 'Harsh'}[self.result['noise']]
        settings = self.samples.with_name('settings.json')
        if settings.exists():
            changed = run_settings.load(settings)['changed']
        else:
            seed = self.result['seed']
            changed = {} if noise == 'Clean' or seed == 21 else {'sensor_noise_adapter.seed': seed}
        self.put(self.run.task, noise, changed)
        self.proof.setText(self._proof(changed))
        self.redraw()
        self.status.setText(plots.headline(self.result))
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
        title = f"Task {self.result['task']}, {self.result['noise']}, seed {self.result['seed']}"
        return f"<div style='font-size:13pt'>{title}</div><table style='font-size:11pt'>{''.join(lines)}</table>"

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
        if self.result is None:
            return
        if self.plot:
            self.plot_place.removeWidget(self.plot)
            self.plot.deleteLater()
        self.plot = Canvas(plots.FIGURES[self.plot_name.currentText()][1](self.run, self.tab, self.result, self.cfg))
        self.plot_place.addWidget(self.plot, 1)

    def redraw(self, *_):
        if self.run is None:
            return
        if self.process or self.replay is not None:
            self.tab = table(self.run, self.cfg)
        self.live.show(self.run, self.tab, self.sensor.currentText())

    def start_replay(self):
        self._begin(self.run.task)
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
        self.status.setText('Replay. ' + self.run.status())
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
    app = W.QApplication(sys.argv[:1])
    signal.signal(signal.SIGINT, lambda *_: window.close())
    window = Window()
    room = app.primaryScreen().availableGeometry()
    window.resize(min(1720, room.width() - 40), min(980, room.height() - 60))
    window.show()
    if args.open:
        window.load(plots.find_samples(args.open))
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
