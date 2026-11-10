"""Tkinter desktop GUI for ROG Ally DSU. No console window required."""
from __future__ import annotations

import argparse
import json
import logging
import multiprocessing as mp
import os
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext
from logging.handlers import QueueHandler

from ally_dsu import DSUServer, DemoSensors, WindowsSensors, LOG
from motion_mapping import (ACCEL, GYRO, OUTPUTS, MappedSensors,
                            defaults, validate_config)

APP_NAME = 'ROG Ally DSU'


def settings_path():
    if os.name == 'nt':
        directory = Path(os.environ.get('APPDATA', Path.home())) / 'ROGAllyDSU'
    else:
        directory = Path.home() / '.config' / 'ROGAllyDSU'
    return directory / 'settings.json'


def read_settings():
    base = {'host': '127.0.0.1', 'port': 26760, 'send_rate': 125,
            'poll_rate': 125, 'demo': False, **defaults()}
    path = settings_path()
    if path.exists():
        try:
            obj = json.loads(path.read_text(encoding='utf-8'))
            if isinstance(obj, dict):
                base.update(obj)
            cfg = validate_config(base)
            base.update(cfg)
            return base
        except (ValueError, TypeError, KeyError, OSError) as exc:
            logging.getLogger('ally_dsu').warning('Settings could not be loaded: %s', exc)
    base.update(defaults())
    return base


class Gui:
    def __init__(self, root, *, demo_override=False):
        self.root = root
        self.root.title('ROG Ally DSU — Motion Mapper')
        self.root.geometry('910x745')
        self.root.minsize(760, 630)
        self.log_queue = mp.get_context('spawn').Queue()
        root_logger = logging.getLogger()
        root_logger.setLevel(logging.INFO)
        root_logger.addHandler(QueueHandler(self.log_queue))
        self.server = None
        self.sensors = None
        self.thread = None
        self.stopping = False
        self.running = False
        self.total_last = 0
        self.last_tick = None

        saved = read_settings()
        if demo_override:
            saved['demo'] = True
        self.global_var = tk.StringVar(value=str(saved['global_sensitivity']))
        self.host_var = tk.StringVar(value=saved['host'])
        self.port_var = tk.StringVar(value=str(saved['port']))
        self.rate_var = tk.StringVar(value=str(saved['send_rate']))
        self.poll_var = tk.StringVar(value=str(saved['poll_rate']))
        self.demo_var = tk.BooleanVar(value=bool(saved['demo']))
        self.status_var = tk.StringVar(value='Stopped')
        self.stats_var = tk.StringVar(value='Clients: 0     Packets sent: 0     Rate: 0/s')
        self.mapping_vars = []
        self._build(saved)
        self.root.protocol('WM_DELETE_WINDOW', self.on_close)
        self.root.after(100, self._poll)
        # Start automatically so launching the EXE provides the DSU endpoint.
        self.root.after(250, self.start)

    def _build(self, saved):
        outer = ttk.Frame(self.root, padding=12)
        outer.pack(fill='both', expand=True)
        top = ttk.Frame(outer)
        top.pack(fill='x')
        ttk.Label(top, text='ROG Ally DSU', font=('Segoe UI', 18, 'bold')).pack(side='left')
        ttk.Label(top, textvariable=self.status_var, font=('Segoe UI', 11)).pack(side='right', padx=8)

        transport = ttk.LabelFrame(outer, text='Server', padding=9)
        transport.pack(fill='x', pady=(9, 6))
        for label, var, width in [('Bind IP', self.host_var, 16), ('UDP Port', self.port_var, 7),
                                  ('Send Hz', self.rate_var, 6), ('Poll Hz', self.poll_var, 6)]:
            ttk.Label(transport, text=label).pack(side='left', padx=(4, 3))
            ttk.Entry(transport, textvariable=var, width=width).pack(side='left', padx=(0, 11))
        ttk.Checkbutton(transport, text='Demo', variable=self.demo_var).pack(side='left')

        mapping_frame = ttk.LabelFrame(outer, text='Input → DSU output mapping', padding=9)
        mapping_frame.pack(fill='x', pady=6)
        ttk.Label(mapping_frame, text='Output', width=15, font=('Segoe UI', 9, 'bold')).grid(row=0, column=0, sticky='w')
        ttk.Label(mapping_frame, text='Input sensor axis', width=21, font=('Segoe UI', 9, 'bold')).grid(row=0, column=1, sticky='w')
        ttk.Label(mapping_frame, text='Reverse', width=12, font=('Segoe UI', 9, 'bold')).grid(row=0, column=2, sticky='w')
        ttk.Label(mapping_frame, text='Axis sensitivity (×)', font=('Segoe UI', 9, 'bold')).grid(row=0, column=3, sticky='w')
        for idx, output in enumerate(OUTPUTS):
            row = saved['mapping'][idx]
            source = tk.StringVar(value=row['source'])
            invert = tk.BooleanVar(value=row['invert'])
            sensitivity = tk.StringVar(value=str(row['sensitivity']))
            self.mapping_vars.append((source, invert, sensitivity))
            ttk.Label(mapping_frame, text=output).grid(row=idx + 1, column=0, sticky='w', pady=4)
            ttk.Combobox(mapping_frame, textvariable=source, width=18,
                         values=ACCEL if idx < 3 else GYRO, state='readonly').grid(
                             row=idx + 1, column=1, sticky='w', pady=4, padx=(0, 12))
            ttk.Checkbutton(mapping_frame, variable=invert).grid(row=idx + 1, column=2, sticky='w')
            ttk.Entry(mapping_frame, textvariable=sensitivity, width=14).grid(
                row=idx + 1, column=3, sticky='w', pady=4)
        ttk.Separator(mapping_frame, orient='horizontal').grid(row=7, column=0, columnspan=4, sticky='ew', pady=7)
        ttk.Label(mapping_frame, text='Overall sensitivity (×)', font=('Segoe UI', 10, 'bold')).grid(
            row=8, column=0, columnspan=2, sticky='w', pady=3)
        ttk.Entry(mapping_frame, textvariable=self.global_var, width=14).grid(row=8, column=3, sticky='w')
        ttk.Label(mapping_frame, text='Each output = selected raw axis × overall sensitivity × axis sensitivity × direction.',
                  foreground='#555555').grid(row=9, column=0, columnspan=4, sticky='w', pady=(8, 0))
        mapping_frame.columnconfigure(3, weight=1)

        buttons = ttk.Frame(outer)
        buttons.pack(fill='x', pady=5)
        self.start_button = ttk.Button(buttons, text='Start server', command=self.start)
        self.start_button.pack(side='left', padx=(0, 6))
        self.stop_button = ttk.Button(buttons, text='Stop server', command=self.stop, state='disabled')
        self.stop_button.pack(side='left', padx=(0, 6))
        ttk.Button(buttons, text='Apply mapping', command=self.apply).pack(side='left', padx=(0, 6))
        ttk.Button(buttons, text='Save settings', command=self.save).pack(side='left', padx=(0, 6))
        ttk.Button(buttons, text='Reset mapping', command=self.reset_mapping).pack(side='left')

        ttk.Label(outer, textvariable=self.stats_var).pack(anchor='w', pady=(3, 3))
        log_frame = ttk.LabelFrame(outer, text='Server log (including sensor worker)', padding=7)
        log_frame.pack(fill='both', expand=True)
        self.log_text = scrolledtext.ScrolledText(log_frame, wrap='word', height=10, state='disabled',
                                                  font=('Consolas', 9))
        self.log_text.pack(fill='both', expand=True)
        ttk.Button(log_frame, text='Clear log', command=self._clear_logs).pack(anchor='e', pady=(4, 0))
        ttk.Label(outer, text='DSU clients: 127.0.0.1:26760, controller slot 0. Network settings take effect on restart.',
                  foreground='#555555').pack(anchor='w', pady=(6, 0))

    def _config(self):
        rows = []
        for source, invert, sensitivity in self.mapping_vars:
            rows.append({'source': source.get(), 'invert': invert.get(),
                         'sensitivity': float(sensitivity.get())})
        return validate_config({'global_sensitivity': float(self.global_var.get()), 'mapping': rows})

    def _settings(self):
        cfg = self._config()
        host = self.host_var.get().strip()
        if not host:
            raise ValueError('Bind IP cannot be empty')
        port = int(self.port_var.get())
        send_rate = int(self.rate_var.get())
        poll_rate = int(self.poll_var.get())
        if not 1 <= port <= 65535:
            raise ValueError('Port must be between 1 and 65535')
        if not 1 <= send_rate <= 500 or not 1 <= poll_rate <= 500:
            raise ValueError('Rates must be between 1 and 500 Hz')
        return {'host': host, 'port': port, 'send_rate': send_rate,
                'poll_rate': poll_rate, 'demo': self.demo_var.get(), **cfg}

    def save(self):
        try:
            data = self._settings()
            path = settings_path()
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(data, indent=2) + '\n', encoding='utf-8')
            LOG.info('Settings saved: %s', path)
        except (ValueError, OSError, TypeError) as exc:
            messagebox.showerror('Settings error', str(exc))

    def apply(self):
        try:
            cfg = self._config()
            if self.sensors:
                self.sensors.configure(cfg)
            LOG.info('Applied mapping and sensitivity (overall ×%g)', cfg['global_sensitivity'])
        except (KeyError, TypeError, ValueError) as exc:
            messagebox.showerror('Invalid mapping', str(exc))

    def reset_mapping(self):
        cfg = defaults()
        self.global_var.set(str(cfg['global_sensitivity']))
        for vars_, row in zip(self.mapping_vars, cfg['mapping']):
            vars_[0].set(row['source'])
            vars_[1].set(row['invert'])
            vars_[2].set(str(row['sensitivity']))
        self.apply()

    def start(self):
        if self.thread and self.thread.is_alive():
            return
        try:
            opts = self._settings()
            raw = DemoSensors() if opts['demo'] else WindowsSensors(
                opts['poll_rate'], accel=True, gyro=True,
                sensitivity=1.0, accel_sensitivity=1.0, axes='direct',
                pitch_sign=1.0, log_queue=self.log_queue)
            sensors = MappedSensors(raw, opts)
            server = DSUServer(sensors, host=opts['host'], port=opts['port'],
                               send_hz=opts['send_rate'], timeout=5.0,
                               status_interval=5.0)
            self.sensors = sensors
            self.server = server
            sensors.start()
            self.thread = threading.Thread(target=self._serve, name='DSUNetwork', daemon=True)
            self.thread.start()
            self.running = True
            self.status_var.set('Running')
            self.start_button.configure(state='disabled')
            self.stop_button.configure(state='normal')
            self.total_last = 0
            self.last_tick = None
        except (RuntimeError, OSError, ValueError, TypeError) as exc:
            LOG.exception('Could not start DSU server')
            if self.server:
                self.server.stop()
            if self.sensors:
                self.sensors.stop()
            self.server = self.sensors = None
            self.status_var.set('Start failed')
            messagebox.showerror('DSU server failed to start', str(exc))

    def _serve(self):
        try:
            self.server.serve()
        except Exception:
            LOG.exception('DSU network server terminated unexpectedly')
        finally:
            LOG.info('DSU network server stopped')

    def stop(self):
        if self.server:
            self.server.stop()
            self.stopping = True
            self.status_var.set('Stopping...')
            self.stop_button.configure(state='disabled')

    def _finish_stop(self):
        if self.sensors:
            self.sensors.stop()
        self.sensors = self.server = self.thread = None
        self.running = self.stopping = False
        self.status_var.set('Stopped')
        self.start_button.configure(state='normal')
        self.stop_button.configure(state='disabled')
        self.stats_var.set('Clients: 0     Packets sent: 0     Rate: 0/s')

    def _clear_logs(self):
        self.log_text.configure(state='normal')
        self.log_text.delete('1.0', 'end')
        self.log_text.configure(state='disabled')

    def _poll(self):
        lines = []
        for _ in range(200):
            try:
                record = self.log_queue.get_nowait()
            except queue.Empty:
                break
            except (OSError, EOFError):
                break
            lines.append(f'{time.strftime("%H:%M:%S", time.localtime(record.created))} '
                         f'{record.levelname} {record.getMessage()}\n')
        if lines:
            self.log_text.configure(state='normal')
            self.log_text.insert('end', ''.join(lines))
            # prevent memory growth if running for days
            if int(self.log_text.index('end-1c').split('.')[0]) > 3000:
                self.log_text.delete('1.0', '1000.0')
            self.log_text.see('end')
            self.log_text.configure(state='disabled')
        if self.server and self.thread:
            if not self.thread.is_alive():
                self._finish_stop()
            else:
                now = time.monotonic()
                sent = self.server._send_count
                rate = 0 if self.last_tick is None else (sent - self.total_last) / max(.001, now - self.last_tick)
                self.total_last, self.last_tick = sent, now
                self.stats_var.set(f'Clients: {len(self.server.clients)}     Packets sent: {sent:,}     Rate: {rate:.0f}/s')
        self.root.after(250, self._poll)

    def on_close(self):
        self.root.protocol('WM_DELETE_WINDOW', lambda: None)
        self.stop()
        self._await_close()

    def _await_close(self):
        if self.thread and self.thread.is_alive():
            self.root.after(100, self._await_close)
        else:
            if self.sensors:
                self.sensors.stop()
            self.root.destroy()


def main():
    mp.freeze_support()  # Before starting the GUI or parsing anything.
    parser = argparse.ArgumentParser(description='ROG Ally DSU GUI')
    parser.add_argument('--demo', action='store_true', help='Use simulated sensors (for testing)')
    args = parser.parse_args()
    root = tk.Tk()
    try:
        ttk.Style().theme_use('vista' if os.name == 'nt' else 'clam')
    except tk.TclError:
        pass
    Gui(root, demo_override=args.demo)
    root.mainloop()


if __name__ == '__main__':
    main()
