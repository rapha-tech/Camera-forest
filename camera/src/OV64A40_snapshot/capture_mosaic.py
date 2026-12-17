#!/usr/bin/env python3
"""Capture and assemble the OV64A40's 56 windows into an 8x7 mosaic."""
import argparse
from datetime import datetime
from pathlib import Path
import queue
import subprocess
import sys
import threading
import tkinter as tk
from tkinter import ttk

try:
    from PIL import Image, ImageTk
except ImportError:
    sys.exit('Pillow is required. Install it with: python -m pip install pillow')


WINDOWS_ACROSS = 8
WINDOWS_DOWN = 7
WINDOW_COUNT = WINDOWS_ACROSS * WINDOWS_DOWN
TILE_WIDTH = 1156
TILE_HEIGHT = 992
MOSAIC_WIDTH = WINDOWS_ACROSS * TILE_WIDTH
MOSAIC_HEIGHT = WINDOWS_DOWN * TILE_HEIGHT
PREVIEW_SCALE = 0.125
PREVIEW_WIDTH = round(TILE_WIDTH * PREVIEW_SCALE)
PREVIEW_HEIGHT = round(TILE_HEIGHT * PREVIEW_SCALE)


def window_cell(number):
    return WINDOWS_ACROSS - 1 - number % WINDOWS_ACROSS, number // WINDOWS_ACROSS


class MosaicCapture:
    def __init__(self, args):
        self.args = args
        out = Path(args.out).expanduser() if args.out else (
            Path(__file__).resolve().parents[1] / 'captures' / 'ov64a40_mosaic'
        )
        self.out_dir = out.resolve()
        self.run_dir = self.out_dir / 'tiles' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.output_file = self.out_dir / 'ov64a40_mosaic.png'
        self.capture_script = Path(__file__).with_name('capture.py')
        self.events = queue.Queue()
        self.stop_event = threading.Event()
        self.process_lock = threading.Lock()
        self.active_process = None
        self.completed = 0
        self.photos = {}
        self.mosaic = Image.new('RGB', (MOSAIC_WIDTH, MOSAIC_HEIGHT), 'black')

        try:
            self.root = tk.Tk()
        except tk.TclError as exc:
            sys.exit(f'Could not open the mosaic window: {exc}')
        self.root.title('OV64A40 live mosaic')
        self.root.protocol('WM_DELETE_WINDOW', self.close)

        self.status = tk.StringVar(value='Preparing the 56-window capture...')
        ttk.Label(self.root, textvariable=self.status).pack(fill='x', padx=8, pady=6)
        ttk.Label(
            self.root,
            text=f'Preview at 1:8 scale — final image {MOSAIC_WIDTH}×{MOSAIC_HEIGHT}',
        ).pack(fill='x', padx=8)

        canvas_width = WINDOWS_ACROSS * PREVIEW_WIDTH
        canvas_height = WINDOWS_DOWN * PREVIEW_HEIGHT
        frame = ttk.Frame(self.root)
        frame.pack(fill='both', expand=True, padx=8, pady=8)
        self.canvas = tk.Canvas(
            frame,
            width=min(canvas_width, 960),
            height=min(canvas_height, 640),
            background='#202124',
            scrollregion=(0, 0, canvas_width, canvas_height),
        )
        horizontal = ttk.Scrollbar(frame, orient='horizontal', command=self.canvas.xview)
        vertical = ttk.Scrollbar(frame, orient='vertical', command=self.canvas.yview)
        self.canvas.configure(xscrollcommand=horizontal.set, yscrollcommand=vertical.set)
        self.canvas.grid(row=0, column=0, sticky='nsew')
        vertical.grid(row=0, column=1, sticky='ns')
        horizontal.grid(row=1, column=0, sticky='ew')
        frame.rowconfigure(0, weight=1)
        frame.columnconfigure(0, weight=1)
        self._draw_empty_cells()

    def _draw_empty_cells(self):
        for number in range(WINDOW_COUNT):
            column, row = window_cell(number)
            x = column * PREVIEW_WIDTH
            y = row * PREVIEW_HEIGHT
            tag = f'placeholder-{number}'
            self.canvas.create_rectangle(
                x, y, x + PREVIEW_WIDTH, y + PREVIEW_HEIGHT,
                fill='#303238', outline='#777', tags=(tag,),
            )
            self.canvas.create_text(
                x + PREVIEW_WIDTH // 2, y + PREVIEW_HEIGHT // 2,
                text=f'{number:02d}', fill='white', tags=(tag,),
            )

    def _tile_image(self, number):
        tile_dir = self.run_dir / f'window_{number:02d}'
        images = sorted(tile_dir.glob('*.jpg'))
        if len(images) != 1:
            raise RuntimeError(
                f'Window {number} produced {len(images)} JPEG files; expected one. '
                f'Check {self.run_dir / "log.txt"}.'
            )
        with Image.open(images[0]) as image:
            if image.size != (TILE_WIDTH, TILE_HEIGHT):
                raise RuntimeError(
                    f'Window {number} is {image.width}×{image.height}; '
                    f'expected {TILE_WIDTH}×{TILE_HEIGHT}.'
                )
        return images[0]

    def _capture_worker(self):
        try:
            self.out_dir.mkdir(parents=True, exist_ok=True)
            self.events.put(('status', 'Capturing all 56 windows in one ESP32 session...'))
            self.run_dir.mkdir(parents=True, exist_ok=True)
            command = [
                sys.executable,
                str(self.capture_script),
                '--port', self.args.port,
                '--baud', str(self.args.baud),
                '--seconds', str(self.args.seconds),
                '--windows', ','.join(str(number) for number in range(WINDOW_COUNT)),
                '--out', str(self.run_dir),
            ]
            if self.args.flash:
                command.append('--flash')

            process = subprocess.Popen(command, cwd=self.capture_script.parent)
            with self.process_lock:
                self.active_process = process
            loaded = set()
            try:
                while process.poll() is None:
                    for number in range(WINDOW_COUNT):
                        if number not in loaded:
                            tile_dir = self.run_dir / f'window_{number:02d}'
                            if list(tile_dir.glob('*.jpg')):
                                image_path = self._tile_image(number)
                                self.events.put(('tile', number, str(image_path)))
                                loaded.add(number)
                    if self.stop_event.wait(0.1):
                        process.terminate()
                        process.wait()
                        return
                if process.returncode:
                    raise RuntimeError(
                        f'Window sequence exited with status {process.returncode}; '
                        f'check {self.run_dir / "log.txt"}.'
                    )
            finally:
                with self.process_lock:
                    self.active_process = None

            for number in range(WINDOW_COUNT):
                if self.stop_event.is_set():
                    return
                if number not in loaded:
                    image_path = self._tile_image(number)
                    self.events.put(('tile', number, str(image_path)))

            self.events.put(('done',))
        except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
            self.events.put(('error', str(exc)))

    def _add_tile(self, number, image_path):
        column, row = window_cell(number)
        with Image.open(image_path) as source:
            tile = source.convert('RGB')
        self.mosaic.paste(tile, (column * TILE_WIDTH, row * TILE_HEIGHT))

        preview = ImageTk.PhotoImage(
            tile.resize((PREVIEW_WIDTH, PREVIEW_HEIGHT), Image.Resampling.LANCZOS),
            master=self.root,
        )
        self.photos[number] = preview
        self.canvas.delete(f'placeholder-{number}')
        self.canvas.create_image(
            column * PREVIEW_WIDTH, row * PREVIEW_HEIGHT,
            anchor='nw', image=preview,
        )
        self.completed += 1
        self.status.set(f'Captured {self.completed}/{WINDOW_COUNT} windows — latest: #{number}')

    def _poll_events(self):
        try:
            while True:
                event = self.events.get_nowait()
                if event[0] == 'status':
                    self.status.set(event[1])
                elif event[0] == 'tile':
                    self._add_tile(event[1], event[2])
                elif event[0] == 'error':
                    self.status.set(f'Capture stopped: {event[1]}')
                elif event[0] == 'done':
                    self.mosaic.save(self.output_file, format='PNG', compress_level=1)
                    self.status.set(f'Complete — saved {self.output_file}')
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
        self.root.destroy()

    def run(self):
        threading.Thread(target=self._capture_worker, daemon=True).start()
        self.root.after(100, self._poll_events)
        self.root.mainloop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='COM3', help='serial port connected to the ESP32')
    parser.add_argument('--baud', type=int, default=2000000)
    parser.add_argument('--seconds', type=float, default=90.0,
                        help='timeout per tile; the board stops listening when capture completes')
    parser.add_argument('--out', default=None,
                        help='output directory (default: ../captures/ov64a40_mosaic)')
    parser.add_argument('--flash', action='store_true',
                        help='flash firmware once before capturing the first tile')
    args = parser.parse_args()
    MosaicCapture(args).run()


if __name__ == '__main__':
    main()
