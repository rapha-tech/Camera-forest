#!/usr/bin/env python3
"""Capture and display per-tree RGB histograms from OV64A40_image_processing.

Derived from OV64A40_snapshot/capture_mosaic.py. Drives the ESP32-P4 over a
single serial session (optionally flashing first), requests windows 0..55 in
sequence, tracks live tile progress on an 8x7 grid, parses the HIST_BEGIN ..
HIST_END block printed after the 56th tile, saves the raw log and histogram
files, and displays interactive RGB histograms in a Tkinter window.

You can also inspect a previously saved log or histogram file without hardware:

    python capture_histograms.py --from-file path/to/histograms.csv
    python capture_histograms.py --from-file path/to/log.txt
"""
import argparse
import math
import os
from pathlib import Path
import queue
import re
import shutil
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, ttk


WINDOWS_ACROSS = 8
WINDOWS_DOWN = 7
WINDOW_COUNT = WINDOWS_ACROSS * WINDOWS_DOWN
CELL_WIDTH = 58
CELL_HEIGHT = 46

CAPTURE_MODE_PROMPT = b'CAPTURE_MODE> '
WINDOW_NUM_PROMPT = b'WINDOW_NUM> '

TILE_LOG_RE = re.compile(
    r'tile\s+(\d+):\s+(\d+)\s+masks\s+histogrammed\s+in\s+(\d+)\s+ms\s+\((\d+)/(\d+)\s+tiles\)'
)
MASKS_LOADED_RE = re.compile(
    r'masks\s+loaded:\s+(\d+)\s+tiles,\s+(\d+)\s+masks,\s+(\d+)\s+lines,\s+(\d+)\s+trees'
)
HIST_BEGIN_RE = re.compile(r'^HIST_BEGIN(?P<attrs>[^\r\n]*)\r?$', re.MULTILINE)
HIST_END_RE = re.compile(r'^HIST_END[ \t]*\r?$', re.MULTILINE)
HIST_LINE_RE = re.compile(r'^HIST,(\d+),([0-9,]+)\s*$')
BINS_ATTR_RE = re.compile(r'bins=r(\d+),g(\d+),b(\d+)')
TREES_ATTR_RE = re.compile(r'trees=(\d+)')
ANSI_ESCAPE_RE = re.compile(r'\x1b\[[0-9;]*m')

CHANNEL_COLORS = {
    'r': '#e53935',
    'g': '#43a047',
    'b': '#1e88e5',
}
CHANNEL_LABELS = {
    'r': 'Red',
    'g': 'Green',
    'b': 'Blue',
}


def window_cell(number):
    return number % WINDOWS_ACROSS, number // WINDOWS_ACROSS


def strip_ansi(text):
    return ANSI_ESCAPE_RE.sub('', text)


def parse_histograms(text):
    """Parse the last complete HIST_BEGIN .. HIST_END block (or bare HIST lines).

    Returns a dict:
        {
            'header_trees': int | None,
            'header_bins': (int, int, int) | None,
            'bins': (r_bins, g_bins, b_bins),
            'trees': [{'tree_id': int, 'r': [...], 'g': [...], 'b': [...]}, ...],
            'raw_lines': [str, ...],
        }
    """
    clean = strip_ansi(text)
    begins = list(HIST_BEGIN_RE.finditer(clean))
    header_trees = None
    header_bins = None

    if begins:
        begin_match = begins[-1]
        attrs = begin_match.group('attrs')
        tm = TREES_ATTR_RE.search(attrs)
        if tm:
            header_trees = int(tm.group(1))
        bm = BINS_ATTR_RE.search(attrs)
        if bm:
            header_bins = (int(bm.group(1)), int(bm.group(2)), int(bm.group(3)))
        end_match = HIST_END_RE.search(clean, begin_match.end())
        if not end_match:
            return None
        block = clean[begin_match.start():end_match.end()]
    else:
        block = clean

    trees = []
    raw_lines = []
    detected_bins = None

    for line in block.splitlines():
        line = line.strip()
        if line.startswith('HIST_BEGIN') or line == 'HIST_END':
            raw_lines.append(line)
            continue
        m = HIST_LINE_RE.match(line)
        if not m:
            continue
        raw_lines.append(line)
        tree_id = int(m.group(1))
        values = [int(tok) for tok in m.group(2).split(',') if tok != '']

        # Match actual value count first because firmware currently prints 3x255
        # values even though its HIST_BEGIN header says bins=r32,g64,b32.
        if header_bins and sum(header_bins) == len(values):
            r_n, g_n, b_n = header_bins
        elif len(values) > 0 and len(values) % 3 == 0:
            per_ch = len(values) // 3
            r_n = g_n = b_n = per_ch
        else:
            raise ValueError(
                f'Tree {tree_id} has {len(values)} histogram values, which does not match '
                f'header bins={header_bins} or 3 equal channels.'
            )

        if detected_bins is None:
            detected_bins = (r_n, g_n, b_n)
        elif detected_bins != (r_n, g_n, b_n):
            raise ValueError(
                f'Tree {tree_id} bin layout {(r_n, g_n, b_n)} does not match {detected_bins}.'
            )

        r = values[0:r_n]
        g = values[r_n:r_n + g_n]
        b = values[r_n + g_n:r_n + g_n + b_n]
        trees.append({'tree_id': tree_id, 'r': r, 'g': g, 'b': b})

    if not trees:
        return None

    return {
        'header_trees': header_trees,
        'header_bins': header_bins,
        'bins': detected_bins,
        'trees': trees,
        'raw_lines': raw_lines,
    }


def parse_tile_logs(text):
    """Extract tile processing stats from console log text."""
    tiles = {}
    for m in TILE_LOG_RE.finditer(strip_ansi(text)):
        idx = int(m.group(1))
        tiles[idx] = {
            'masks': int(m.group(2)),
            'ms': int(m.group(3)),
            'done': int(m.group(4)),
            'total': int(m.group(5)),
        }
    return tiles


def channel_stats(bins):
    total = sum(bins)
    if total == 0:
        return {'total': 0, 'mean': 0.0, 'peak_bin': 0, 'peak_count': 0, 'min_bin': None, 'max_bin': None}
    weighted = 0
    peak_bin = 0
    peak_count = -1
    min_bin = None
    max_bin = None
    for i, count in enumerate(bins):
        weighted += i * count
        if count > peak_count:
            peak_count = count
            peak_bin = i
        if count > 0:
            if min_bin is None:
                min_bin = i
            max_bin = i
    return {
        'total': total,
        'mean': weighted / total,
        'peak_bin': peak_bin,
        'peak_count': peak_count,
        'min_bin': min_bin,
        'max_bin': max_bin,
    }


def find_idf_command():
    exe = shutil.which('idf.py')
    if exe and os.path.splitext(exe)[1].lower() in ('.exe', '.bat', '.cmd'):
        return [exe]
    idf_path = os.environ.get('IDF_PATH')
    if not idf_path:
        raise RuntimeError('IDF_PATH is not set — run this from an activated ESP-IDF shell.')
    return [sys.executable, os.path.join(idf_path, 'tools', 'idf.py')]


class HistogramCanvas(ttk.Frame):
    """Interactive Tkinter Canvas displaying RGB histograms."""

    def __init__(self, parent, on_hover=None):
        super().__init__(parent)
        self.on_hover = on_hover
        self.dataset = None
        self.view_mode = 'overlay'  # 'overlay' or 'stacked'
        self.scale_mode = 'linear'  # 'linear' or 'log'
        self.plot_boxes = []  # list of (x0, y0, x1, y1, channel_or_None, n_bins)

        self.canvas = tk.Canvas(
            self,
            background='#1e1f22',
            highlightthickness=0,
            width=720,
            height=460,
        )
        self.canvas.pack(fill='both', expand=True)
        self.canvas.bind('<Configure>', lambda _e: self.redraw())
        self.canvas.bind('<Motion>', self._handle_motion)
        self.canvas.bind('<Leave>', self._handle_leave)

    def set_data(self, tree_data, view_mode, scale_mode):
        self.dataset = tree_data
        self.view_mode = view_mode
        self.scale_mode = scale_mode
        self.redraw()

    def _scale_y(self, value, max_val):
        if max_val <= 0 or value <= 0:
            return 0.0
        if self.scale_mode == 'log':
            return math.log10(value + 1.0) / math.log10(max_val + 1.0)
        return value / max_val

    def _format_tick(self, value):
        if value >= 1_000_000:
            return f'{value / 1_000_000:.1f}M'
        if value >= 1_000:
            return f'{value / 1_000:.1f}k'
        return str(int(round(value)))

    def _draw_grid_and_axes(self, x0, y0, x1, y1, n_bins, max_val, title=None):
        w = x1 - x0
        h = y1 - y0
        self.canvas.create_rectangle(x0, y0, x1, y1, fill='#25272b', outline='#4a4d55')

        # Y grid lines and labels
        if max_val > 0:
            if self.scale_mode == 'log':
                max_exp = int(math.ceil(math.log10(max_val + 1.0)))
                ticks = [0] + [10 ** e for e in range(max_exp + 1) if 10 ** e <= max_val * 1.05]
            else:
                ticks = [max_val * f for f in (0.0, 0.25, 0.5, 0.75, 1.0)]
            for tv in ticks:
                frac = self._scale_y(tv, max_val)
                yy = y1 - frac * h
                if y0 - 1 <= yy <= y1 + 1:
                    self.canvas.create_line(x0, yy, x1, yy, fill='#35383f', dash=(2, 4))
                    self.canvas.create_text(
                        x0 - 8, yy, text=self._format_tick(tv),
                        fill='#b0b5bf', anchor='e', font=('TkDefaultFont', 8),
                    )
        else:
            self.canvas.create_text(
                x0 - 8, y1, text='0', fill='#b0b5bf', anchor='e', font=('TkDefaultFont', 8),
            )

        # X grid lines and labels
        if n_bins > 1:
            step = 32 if n_bins > 128 else (16 if n_bins > 48 else 8)
            x_ticks = list(range(0, n_bins, step))
            if (n_bins - 1) not in x_ticks:
                x_ticks.append(n_bins - 1)
            for xv in x_ticks:
                xx = x0 + (xv / (n_bins - 1)) * w
                self.canvas.create_line(xx, y0, xx, y1, fill='#35383f', dash=(2, 4))
                self.canvas.create_text(
                    xx, y1 + 12, text=str(xv), fill='#b0b5bf', font=('TkDefaultFont', 8),
                )

        if title:
            self.canvas.create_text(
                x0 + 8, y0 + 12, text=title, fill='#e0e3ea',
                anchor='w', font=('TkDefaultFont', 9, 'bold'),
            )

    def _draw_curve(self, x0, y0, x1, y1, bins, max_val, color, fill_bars=False):
        n = len(bins)
        if n == 0:
            return
        w = x1 - x0
        h = y1 - y0
        if fill_bars:
            bar_w = max(1.0, w / n)
            for i, count in enumerate(bins):
                if count <= 0:
                    continue
                bx0 = x0 + (i / n) * w
                bx1 = bx0 + bar_w
                by = y1 - self._scale_y(count, max_val) * h
                self.canvas.create_rectangle(bx0, by, bx1, y1, fill=color, outline=color)
        else:
            coords = []
            for i, count in enumerate(bins):
                xx = x0 + (i / max(1, n - 1)) * w
                yy = y1 - self._scale_y(count, max_val) * h
                coords.extend((xx, yy))
            if len(coords) >= 4:
                self.canvas.create_line(*coords, fill=color, width=2)

    def redraw(self):
        self.canvas.delete('all')
        self.plot_boxes = []
        cw = max(self.canvas.winfo_width(), 200)
        ch = max(self.canvas.winfo_height(), 200)

        if not self.dataset:
            self.canvas.create_text(
                cw // 2, ch // 2,
                text='Waiting for histogram data…',
                fill='#9aa0ac',
                font=('TkDefaultFont', 12),
            )
            return

        left, right, top, bottom = 56, 20, 28, 30
        if self.view_mode == 'overlay':
            x0, y0, x1, y1 = left, top, cw - right, ch - bottom
            max_val = max(
                max(self.dataset['r'], default=0),
                max(self.dataset['g'], default=0),
                max(self.dataset['b'], default=0),
            )
            n_bins = max(len(self.dataset['r']), len(self.dataset['g']), len(self.dataset['b']))
            self._draw_grid_and_axes(x0, y0, x1, y1, n_bins, max_val)
            for ch_key in ('r', 'g', 'b'):
                self._draw_curve(x0, y0, x1, y1, self.dataset[ch_key], max_val,
                                 CHANNEL_COLORS[ch_key], fill_bars=False)
            # Legend
            lx = x1 - 10
            for ch_key in ('b', 'g', 'r'):
                self.canvas.create_text(
                    lx, y0 - 12, text=CHANNEL_LABELS[ch_key], fill=CHANNEL_COLORS[ch_key],
                    anchor='e', font=('TkDefaultFont', 9, 'bold'),
                )
                lx -= 54
            self.plot_boxes.append((x0, y0, x1, y1, None, n_bins))
        else:
            gap = 26
            plot_h = max(40, (ch - top - bottom - 2 * gap) // 3)
            for idx, ch_key in enumerate(('r', 'g', 'b')):
                y0 = top + idx * (plot_h + gap)
                y1 = y0 + plot_h
                x0, x1 = left, cw - right
                bins = self.dataset[ch_key]
                max_val = max(bins, default=0)
                self._draw_grid_and_axes(
                    x0, y0, x1, y1, len(bins), max_val, title=CHANNEL_LABELS[ch_key],
                )
                self._draw_curve(x0, y0, x1, y1, bins, max_val,
                                 CHANNEL_COLORS[ch_key], fill_bars=True)
                self.plot_boxes.append((x0, y0, x1, y1, ch_key, len(bins)))

        self.canvas.create_text(
            (left + cw - right) // 2, ch - 8,
            text='Pixel intensity bin',
            fill='#b0b5bf', font=('TkDefaultFont', 8),
        )

    def _handle_motion(self, event):
        self.canvas.delete('cursor')
        if not self.dataset or not self.plot_boxes:
            return
        for x0, y0, x1, y1, _ch_key, n_bins in self.plot_boxes:
            if x0 <= event.x <= x1 and y0 <= event.y <= y1 and n_bins > 0:
                frac = (event.x - x0) / max(1, x1 - x0)
                bin_idx = min(n_bins - 1, max(0, int(round(frac * (n_bins - 1)))))
                xx = x0 + (bin_idx / max(1, n_bins - 1)) * (x1 - x0)
                for bx0, by0, bx1, by1, _ck, _nb in self.plot_boxes:
                    self.canvas.create_line(xx, by0, xx, by1, fill='#ffffff', dash=(3, 3), tags=('cursor',))
                if self.on_hover:
                    r_val = self.dataset['r'][bin_idx] if bin_idx < len(self.dataset['r']) else 0
                    g_val = self.dataset['g'][bin_idx] if bin_idx < len(self.dataset['g']) else 0
                    b_val = self.dataset['b'][bin_idx] if bin_idx < len(self.dataset['b']) else 0
                    self.on_hover(bin_idx, r_val, g_val, b_val)
                return
        self._handle_leave(None)

    def _handle_leave(self, _event):
        self.canvas.delete('cursor')
        if self.on_hover:
            self.on_hover(None, 0, 0, 0)


class HistogramCapture:
    def __init__(self, args):
        self.args = args
        out = Path(args.out).expanduser() if args.out else (
            Path(__file__).resolve().parents[1] / 'captures' / 'ov64a40_histograms'
        )
        self.out_dir = out.resolve()
        self.project_dir = Path(__file__).resolve().parent
        self.events = queue.Queue()
        self.stop_event = threading.Event()
        self.process_lock = threading.Lock()
        self.active_process = None
        self.serial_lock = threading.Lock()
        self.active_serial = None

        self.tile_rects = {}
        self.tile_texts = {}
        self.tile_stats = {}
        self.completed_tiles = 0
        self.hist_data = None
        self.tree_choices = []  # list of (label, tree_dict)

        try:
            self.root = tk.Tk()
        except tk.TclError as exc:
            sys.exit(f'Could not open the histogram window: {exc}')
        self.root.title('OV64A40 histogram capture')
        self.root.geometry('1260x640')
        self.root.minsize(920, 480)
        self.root.protocol('WM_DELETE_WINDOW', self.close)

        self._build_ui()

    def _build_ui(self):
        header = ttk.Frame(self.root, padding=(10, 8, 10, 4))
        header.pack(fill='x')
        self.status = tk.StringVar(value='Preparing histogram capture…')
        ttk.Label(header, textvariable=self.status, font=('TkDefaultFont', 10, 'bold')).pack(side='left')
        ttk.Button(header, text='Open file…', command=self._open_file_dialog).pack(side='right')

        self.summary = tk.StringVar(value='No histograms loaded yet.')
        ttk.Label(self.root, textvariable=self.summary, padding=(10, 0, 10, 6)).pack(fill='x')

        body = ttk.Frame(self.root, padding=(10, 0, 10, 10))
        body.pack(fill='both', expand=True)
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)

        # Left: 8x7 tile progress grid (mirrors capture_mosaic.py)
        left_panel = ttk.LabelFrame(body, text='56-tile progress (8×7)', padding=6)
        left_panel.grid(row=0, column=0, sticky='ns', padx=(0, 10))
        self.grid_canvas = tk.Canvas(
            left_panel,
            width=WINDOWS_ACROSS * CELL_WIDTH,
            height=WINDOWS_DOWN * CELL_HEIGHT,
            background='#202124',
            highlightthickness=0,
        )
        self.grid_canvas.pack()
        self._draw_empty_cells()

        self.tile_info = tk.StringVar(value='0/56 tiles captured')
        ttk.Label(left_panel, textvariable=self.tile_info, padding=(0, 6, 0, 0)).pack(fill='x')

        # Right: histogram controls + plot + stats
        right_panel = ttk.LabelFrame(body, text='RGB histograms', padding=6)
        right_panel.grid(row=0, column=1, sticky='nsew')
        right_panel.columnconfigure(0, weight=1)
        right_panel.rowconfigure(1, weight=1)

        controls = ttk.Frame(right_panel)
        controls.grid(row=0, column=0, sticky='ew', pady=(0, 6))

        ttk.Label(controls, text='Tree:').pack(side='left', padx=(0, 4))
        ttk.Button(controls, text='‹', width=2, command=lambda: self._step_tree(-1)).pack(side='left')
        self.tree_var = tk.StringVar()
        self.tree_combo = ttk.Combobox(controls, textvariable=self.tree_var, state='readonly', width=22)
        self.tree_combo.pack(side='left', padx=4)
        self.tree_combo.bind('<<ComboboxSelected>>', lambda _e: self._render_selected_tree())
        ttk.Button(controls, text='›', width=2, command=lambda: self._step_tree(1)).pack(side='left', padx=(0, 14))

        ttk.Label(controls, text='View:').pack(side='left', padx=(0, 4))
        self.view_var = tk.StringVar(value='overlay')
        ttk.Radiobutton(
            controls, text='Overlay', variable=self.view_var, value='overlay',
            command=self._render_selected_tree,
        ).pack(side='left')
        ttk.Radiobutton(
            controls, text='Stacked', variable=self.view_var, value='stacked',
            command=self._render_selected_tree,
        ).pack(side='left', padx=(4, 14))

        ttk.Label(controls, text='Scale:').pack(side='left', padx=(0, 4))
        self.scale_var = tk.StringVar(value='linear')
        ttk.Radiobutton(
            controls, text='Linear', variable=self.scale_var, value='linear',
            command=self._render_selected_tree,
        ).pack(side='left')
        ttk.Radiobutton(
            controls, text='Log', variable=self.scale_var, value='log',
            command=self._render_selected_tree,
        ).pack(side='left', padx=(4, 0))

        self.hist_canvas = HistogramCanvas(right_panel, on_hover=self._update_hover)
        self.hist_canvas.grid(row=1, column=0, sticky='nsew')

        footer = ttk.Frame(right_panel, padding=(0, 6, 0, 0))
        footer.grid(row=2, column=0, sticky='ew')
        self.stats_var = tk.StringVar(value='')
        ttk.Label(footer, textvariable=self.stats_var, justify='left').pack(side='left')
        self.hover_var = tk.StringVar(value='')
        ttk.Label(footer, textvariable=self.hover_var, font=('TkFixedFont', 9)).pack(side='right')

        self.root.bind('<Left>', lambda _e: self._step_tree(-1))
        self.root.bind('<Right>', lambda _e: self._step_tree(1))

    def _draw_empty_cells(self):
        for number in range(WINDOW_COUNT):
            col, row = window_cell(number)
            x0, y0 = col * CELL_WIDTH, row * CELL_HEIGHT
            rect = self.grid_canvas.create_rectangle(
                x0, y0, x0 + CELL_WIDTH, y0 + CELL_HEIGHT,
                fill='#303238', outline='#555963',
            )
            txt = self.grid_canvas.create_text(
                x0 + CELL_WIDTH // 2, y0 + CELL_HEIGHT // 2,
                text=f'{number:02d}', fill='#d0d4dc', font=('TkDefaultFont', 8),
            )
            self.tile_rects[number] = rect
            self.tile_texts[number] = txt

    def _mark_tile(self, tile_idx, masks, ms):
        if tile_idx not in self.tile_rects:
            return
        if tile_idx not in self.tile_stats:
            self.completed_tiles += 1
        self.tile_stats[tile_idx] = (masks, ms)
        if masks > 0:
            fill = '#2e7d32' if masks < 3 else '#43a047'
            text_col = 'white'
            label = f'{tile_idx:02d}\n{masks}m {ms}ms'
        else:
            fill = '#3e4a52'
            text_col = '#e0e4eb'
            label = f'{tile_idx:02d}\n0m {ms}ms'
        self.grid_canvas.itemconfigure(self.tile_rects[tile_idx], fill=fill)
        self.grid_canvas.itemconfigure(self.tile_texts[tile_idx], text=label, fill=text_col)
        total_masks = sum(m for m, _t in self.tile_stats.values())
        self.tile_info.set(f'{self.completed_tiles}/{WINDOW_COUNT} tiles captured ({total_masks} mask hits)')

    def _save_outputs(self, raw_log, hist_data):
        self.out_dir.mkdir(parents=True, exist_ok=True)

        if hist_data:
            csv_text = '\n'.join(hist_data['raw_lines']) + '\n'
            csv_path = self.out_dir / 'histograms.csv'
            csv_path.write_text(csv_text, encoding='utf-8')
            return csv_path

        return None

    def _flash_firmware(self):
        self.events.put(('status', f'Flashing {self.project_dir.name} on {self.args.port}…'))
        cmd = find_idf_command() + ['-p', self.args.port, 'flash']
        process = subprocess.Popen(cmd, cwd=self.project_dir)
        with self.process_lock:
            self.active_process = process
        try:
            while process.poll() is None:
                if self.stop_event.wait(0.1):
                    process.terminate()
                    process.wait()
                    return False
            if process.returncode != 0:
                raise RuntimeError(
                    f'Flash failed with status {process.returncode}. '
                    'Is a serial monitor still holding the port?'
                )
            return True
        finally:
            with self.process_lock:
                self.active_process = None

    def _capture_worker(self):
        raw_buf = bytearray()
        hist_data = None
        try:
            try:
                import serial
            except ImportError as exc:
                raise RuntimeError(
                    'pyserial is required for serial capture. Run with ESP-IDF\'s Python or '
                    'install it with: python -m pip install pyserial'
                ) from exc

            if self.args.flash and not self._flash_firmware():
                return

            self.events.put(('status', f'Opening {self.args.port} at {self.args.baud} baud…'))
            ser = serial.Serial(self.args.port, self.args.baud, timeout=0.05)
            with self.serial_lock:
                self.active_serial = ser
            try:
                try:
                    ser.set_buffer_size(rx_size=1 << 20)
                except Exception:
                    pass

                if not self.args.no_reset:
                    ser.dtr = False
                    ser.rts = True
                    time.sleep(0.15)
                    ser.rts = False

                timeout = self.args.seconds * WINDOW_COUNT
                self.events.put(('status', 'Waiting for ESP32-P4 capture mode prompt…'))

                capture_mode_sent = False
                prompts_handled = 0
                pending_tile = None
                completed_tiles = set()
                retries = {}
                next_tile = 0
                scan_pos = 0
                t0 = time.time()

                while not self.stop_event.is_set() and (time.time() - t0) < timeout:
                    chunk = ser.read(65536)
                    if chunk:
                        raw_buf += chunk

                    if not capture_mode_sent and CAPTURE_MODE_PROMPT in raw_buf:
                        ser.write(b'000\n')
                        capture_mode_sent = True
                        self.events.put(('status', 'Selected window mode — capturing 56 tiles…'))

                    # Parse incremental log lines for tile progress and mask loading errors.
                    decoded_tail = strip_ansi(raw_buf[scan_pos:].decode('utf-8', 'replace'))
                    last_nl = decoded_tail.rfind('\n')
                    if last_nl != -1:
                        lines_text = decoded_tail[:last_nl + 1]
                        # Advance scan_pos by bytes consumed (approximate using utf-8 length of raw slice)
                        raw_nl = raw_buf.rfind(b'\n', scan_pos)
                        if raw_nl != -1:
                            scan_pos = raw_nl + 1

                        if 'masks not loaded' in lines_text:
                            raise RuntimeError('Firmware reported: masks not loaded.')

                        mm = MASKS_LOADED_RE.search(lines_text)
                        if mm:
                            self.events.put((
                                'status',
                                f'Masks loaded ({mm.group(2)} masks, {mm.group(4)} trees) — capturing tiles…',
                            ))

                        for tm in TILE_LOG_RE.finditer(lines_text):
                            idx = int(tm.group(1))
                            masks = int(tm.group(2))
                            ms = int(tm.group(3))
                            completed_tiles.add(idx)
                            if pending_tile == idx:
                                pending_tile = None
                            self.events.put(('tile', idx, masks, ms))

                    # Stop as soon as the full histogram dump has arrived.
                    if b'HIST_END' in raw_buf:
                        hist_data = parse_histograms(raw_buf.decode('utf-8', 'replace'))
                        if hist_data is not None:
                            break

                    # Respond promptly to each new WINDOW_NUM> prompt.
                    prompts_seen = raw_buf.count(WINDOW_NUM_PROMPT)
                    if prompts_seen > prompts_handled:
                        prompts_handled = prompts_seen
                        if pending_tile is not None and pending_tile not in completed_tiles:
                            retries[pending_tile] = retries.get(pending_tile, 0) + 1
                            if retries[pending_tile] > 3:
                                raise RuntimeError(
                                    f'Tile {pending_tile} failed after 3 attempts; '
                                    f'check {self.run_dir / "log.txt"}.'
                                )
                            window_to_send = pending_tile
                        else:
                            while next_tile < WINDOW_COUNT and next_tile in completed_tiles:
                                next_tile += 1
                            if next_tile >= WINDOW_COUNT:
                                # All tiles confirmed; wait briefly for HIST_END.
                                continue
                            window_to_send = next_tile
                            next_tile += 1
                            pending_tile = window_to_send

                        ser.write(f'W{window_to_send}\n'.encode('ascii'))
                        self.events.put((
                            'status',
                            f'Capturing tile {window_to_send} ({len(completed_tiles)}/{WINDOW_COUNT} done)…',
                        ))

                if self.stop_event.is_set():
                    return

                if hist_data is None:
                    raise RuntimeError(
                        f'Timed out waiting for HIST_END after {len(completed_tiles)}/{WINDOW_COUNT} tiles. '
                        f'Check {self.run_dir / "log.txt"}.'
                    )
            finally:
                with self.serial_lock:
                    self.active_serial = None
                ser.close()

            csv_path = self._save_outputs(
                raw_buf.decode('utf-8', 'replace'), hist_data,
            )
            self.events.put(('hist', hist_data, str(csv_path)))
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
            if raw_buf:
                try:
                    self._save_outputs(raw_buf.decode('utf-8', 'replace'), hist_data)
                except OSError:
                    pass
            self.events.put(('error', str(exc)))

    def _load_file(self, path):
        path = Path(path).expanduser().resolve()
        text = path.read_text(encoding='utf-8', errors='replace')
        hist_data = parse_histograms(text)
        if hist_data is None:
            raise ValueError(f'No valid histogram block (HIST_BEGIN / HIST_END or HIST lines) found in {path}')
        tiles = parse_tile_logs(text)
        self.completed_tiles = 0
        self.tile_stats.clear()
        for idx in range(WINDOW_COUNT):
            self.grid_canvas.itemconfigure(self.tile_rects[idx], fill='#303238')
            self.grid_canvas.itemconfigure(self.tile_texts[idx], text=f'{idx:02d}', fill='#d0d4dc')
        for idx, info in sorted(tiles.items()):
            self._mark_tile(idx, info['masks'], info['ms'])
        if not tiles:
            self.tile_info.set('No tile logs in file')
        self._apply_histograms(hist_data, f'Loaded {path}')

    def _open_file_dialog(self):
        filename = filedialog.askopenfilename(
            parent=self.root,
            title='Open histogram CSV or capture log',
            filetypes=[
                ('Histogram / log files', '*.csv *.txt *.log'),
                ('All files', '*.*'),
            ],
        )
        if not filename:
            return
        try:
            self._load_file(filename)
        except (OSError, ValueError) as exc:
            self.status.set(f'Could not load file: {exc}')

    def _apply_histograms(self, hist_data, status_msg):
        self.hist_data = hist_data
        r_n, g_n, b_n = hist_data['bins']
        trees = hist_data['trees']

        # Build selector list (individual trees + summed total if >1 tree)
        self.tree_choices = [
            (f"Tree {t['tree_id']} ({sum(t['r']):,} px)", t) for t in trees
        ]
        if len(trees) > 1:
            summed = {
                'tree_id': 'all',
                'r': [sum(t['r'][i] for t in trees) for i in range(r_n)],
                'g': [sum(t['g'][i] for t in trees) for i in range(g_n)],
                'b': [sum(t['b'][i] for t in trees) for i in range(b_n)],
            }
            self.tree_choices.insert(0, (f"All trees ({sum(summed['r']):,} px)", summed))

        self.tree_combo['values'] = [label for label, _data in self.tree_choices]
        self.tree_combo.current(0)

        note = ''
        if (r_n, g_n, b_n) == (255, 255, 255):
            note = '  |  Note: 255 bins/ch (firmware loop uses i < 255, bin 255 omitted)'
        elif hist_data['header_bins'] and hist_data['header_bins'] != hist_data['bins']:
            note = f"  |  Note: header says {hist_data['header_bins']}, data has {hist_data['bins']}"

        self.summary.set(
            f"{len(trees)} tree(s)  |  bins: R={r_n}, G={g_n}, B={b_n}{note}"
        )
        self.status.set(status_msg)
        self._render_selected_tree()

    def _step_tree(self, delta):
        if not self.tree_choices:
            return
        idx = self.tree_combo.current()
        new_idx = (idx + delta) % len(self.tree_choices)
        self.tree_combo.current(new_idx)
        self._render_selected_tree()

    def _render_selected_tree(self):
        if not self.tree_choices:
            return
        idx = self.tree_combo.current()
        if idx < 0:
            idx = 0
        _label, tree_data = self.tree_choices[idx]
        self.hist_canvas.set_data(tree_data, self.view_var.get(), self.scale_var.get())

        parts = []
        for ch_key in ('r', 'g', 'b'):
            st = channel_stats(tree_data[ch_key])
            rng = f"{st['min_bin']}–{st['max_bin']}" if st['min_bin'] is not None else '—'
            parts.append(
                f"{CHANNEL_LABELS[ch_key]}: mean {st['mean']:.1f}, peak bin {st['peak_bin']} "
                f"({st['peak_count']:,}), range {rng}"
            )
        self.stats_var.set('\n'.join(parts))

    def _update_hover(self, bin_idx, r_val, g_val, b_val):
        if bin_idx is None:
            self.hover_var.set('')
        else:
            self.hover_var.set(f'bin {bin_idx:3d}  R:{r_val:6d}  G:{g_val:6d}  B:{b_val:6d}')

    def _poll_events(self):
        try:
            while True:
                event = self.events.get_nowait()
                if event[0] == 'status':
                    self.status.set(event[1])
                elif event[0] == 'tile':
                    self._mark_tile(event[1], event[2], event[3])
                elif event[0] == 'hist':
                    self._apply_histograms(event[1], f'Complete — saved {event[2]}')
                elif event[0] == 'error':
                    self.status.set(f'Capture stopped: {event[1]}')
        except queue.Empty:
            pass
        if self.root.winfo_exists():
            self.root.after(100, self._poll_events)

    def close(self):
        self.stop_event.set()
        with self.process_lock:
            process = self.active_process
        if process is not None and process.poll() is None:
            process.terminate()
        with self.serial_lock:
            ser = self.active_serial
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        self.root.destroy()

    def run(self):
        if self.args.from_file:
            try:
                self._load_file(self.args.from_file)
            except (OSError, ValueError) as exc:
                self.status.set(f'Could not load file: {exc}')
        else:
            threading.Thread(target=self._capture_worker, daemon=True).start()
        self.root.after(100, self._poll_events)
        self.root.mainloop()


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument('--port', default='COM3', help='serial port connected to the ESP32')
    parser.add_argument('--baud', type=int, default=2000000)
    parser.add_argument(
        '--seconds', type=float, default=90.0,
        help='timeout per tile; capture stops as soon as HIST_END is received',
    )
    parser.add_argument(
        '--out', default=None,
        help='output directory (default: ../captures/ov64a40_histograms)',
    )
    parser.add_argument(
        '--flash', action='store_true',
        help='flash OV64A40_image_processing firmware once before capturing',
    )
    parser.add_argument(
        '--no-reset', action='store_true',
        help='do not toggle DTR/RTS to reset the board when opening the port',
    )
    parser.add_argument(
        '--from-file', default=None,
        help='load and display histograms from a saved log.txt or histograms.csv',
    )
    args = parser.parse_args()
    HistogramCapture(args).run()


if __name__ == '__main__':
    main()
