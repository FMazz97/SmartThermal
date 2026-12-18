"""
Serial CSV Logger - Tkinter
Reads data lines from an Arduino over a serial port and saves them to a CSV file.

Requirements:  pip install pyserial

Expected format from the board: one line per sample, values separated by
commas (or by the separator set below), terminated by '\n'.
Example:  23.5,512,1

Special lines (optional, used for example by the SmartThermal Benchmark):
  #...            comment: shown in the monitor, not written to the CSV but to
                  <name>_info.txt next to the CSV (while recording)
  #cols:a,b,c     column names declared by the device: with the
                  "Columns from device" option they become the CSV header
"""

import csv
import os
import queue
import threading
import time
from datetime import datetime
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

import serial
import serial.tools.list_ports

# --------------------------------------------------------------------------
# CONFIGURATION (defaults, most of them can be changed from the GUI)
# --------------------------------------------------------------------------
DEFAULT_BAUD = 115200
BAUD_RATES = [9600, 19200, 38400, 57600, 115200, 230400, 250000, 500000]
INPUT_SEPARATOR = ","          # separator used by the board
CSV_DELIMITER = ";"            # ";" suits Excel with a decimal comma locale, "," otherwise
DEFAULT_HEADER = "value1,value2,value3"   # column names (comma separated)
ADD_TIMESTAMP = True           # add a date/time column
ADD_ELAPSED = True             # add a seconds-since-start column
DEVICE_COLUMNS = True          # use the column names sent by the device ("#cols:")
AUTO_START = True              # start recording as soon as the port is open
COMMENT_PREFIX = "#"           # comment lines: not written to the CSV
COLS_PREFIX = "#cols:"         # column declaration from the device
SKIP_FIRST_LINES = 1           # drop the first N lines (often truncated by the reset)
FLUSH_EVERY = 10               # flush to disk every N rows
MAX_LOG_LINES = 500            # lines kept in the on-screen monitor
SERIAL_TIMEOUT = 0.5           # s
DEFAULT_FILENAME = "log_{:%Y%m%d_%H%M%S}.csv"
# --------------------------------------------------------------------------


class SerialReader(threading.Thread):
    """Thread that reads lines from the serial port and puts them in a queue."""

    def __init__(self, port, baud, out_queue):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.q = out_queue
        self._stop_evt = threading.Event()
        self.ser = None

    def run(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=SERIAL_TIMEOUT)
            # Opening the port resets most Arduino boards
            time.sleep(2)
            self.ser.reset_input_buffer()
            self.q.put(("status", f"Connected to {self.port} @ {self.baud}"))
        except serial.SerialException as e:
            self.q.put(("error", f"Cannot open {self.port}: {e}"))
            self.q.put(("closed", None))  # bring the GUI back to "not connected"
            return

        skipped = 0
        while not self._stop_evt.is_set():
            try:
                raw = self.ser.readline()
            except serial.SerialException as e:
                self.q.put(("error", f"Serial error: {e}"))
                break
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue
            if skipped < SKIP_FIRST_LINES:
                skipped += 1
                continue
            self.q.put(("data", line))

        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass
        self.q.put(("closed", None))

    def stop(self):
        self._stop_evt.set()


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Arduino → CSV Logger")
        self.geometry("720x520")
        self.minsize(600, 400)

        self.q = queue.Queue()
        self.reader = None
        self.csv_file = None
        self.csv_writer = None
        self.info_file = None
        self.device_cols = None      # columns received with "#cols:"
        self.header_pending = None   # header waiting for the device columns
        self.logging = False
        self.rows_written = 0
        self.t0 = None

        self._build_ui()
        self._setup_clipboard()
        self.refresh_ports()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(50, self.process_queue)

    # ---------------------------------------------------------------- UI
    def _build_ui(self):
        pad = {"padx": 5, "pady": 4}

        # --- Connection
        conn = ttk.LabelFrame(self, text="Connection")
        conn.pack(fill="x", **pad)

        ttk.Label(conn, text="Port:").grid(row=0, column=0, sticky="w", **pad)
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(conn, textvariable=self.port_var, width=30, state="readonly")
        self.port_cb.grid(row=0, column=1, sticky="w", **pad)
        ttk.Button(conn, text="Refresh", command=self.refresh_ports).grid(row=0, column=2, **pad)

        ttk.Label(conn, text="Baud:").grid(row=0, column=3, sticky="w", **pad)
        self.baud_var = tk.IntVar(value=DEFAULT_BAUD)
        ttk.Combobox(conn, textvariable=self.baud_var, values=BAUD_RATES, width=8).grid(
            row=0, column=4, **pad)

        self.connect_btn = ttk.Button(conn, text="Connect", command=self.toggle_connection)
        self.connect_btn.grid(row=0, column=5, **pad)

        # --- CSV file
        filef = ttk.LabelFrame(self, text="CSV file")
        filef.pack(fill="x", **pad)
        filef.columnconfigure(1, weight=1)

        ttk.Label(filef, text="File:").grid(row=0, column=0, sticky="w", **pad)
        self.file_var = tk.StringVar(
            value=os.path.join(os.getcwd(), DEFAULT_FILENAME.format(datetime.now())))
        self.file_entry = ttk.Entry(filef, textvariable=self.file_var)
        self.file_entry.grid(row=0, column=1, sticky="ew", **pad)
        ttk.Button(filef, text="Browse…", command=self.choose_file).grid(row=0, column=2, **pad)

        ttk.Label(filef, text="Header:").grid(row=1, column=0, sticky="w", **pad)
        self.header_var = tk.StringVar(value=DEFAULT_HEADER)
        self.header_entry = ttk.Entry(filef, textvariable=self.header_var)
        self.header_entry.grid(row=1, column=1, sticky="ew", **pad)

        opts = ttk.Frame(filef)
        opts.grid(row=2, column=0, columnspan=3, sticky="w")
        self.ts_var = tk.BooleanVar(value=ADD_TIMESTAMP)
        self.el_var = tk.BooleanVar(value=ADD_ELAPSED)
        self.append_var = tk.BooleanVar(value=False)
        self.devcols_var = tk.BooleanVar(value=DEVICE_COLUMNS)
        self.autostart_var = tk.BooleanVar(value=AUTO_START)
        # Widgets locked while recording
        self.lock_widgets = [
            ttk.Checkbutton(opts, text="Timestamp", variable=self.ts_var),
            ttk.Checkbutton(opts, text="Elapsed seconds", variable=self.el_var),
            ttk.Checkbutton(opts, text="Append to existing file", variable=self.append_var),
            ttk.Checkbutton(opts, text="Columns from device (#cols:)", variable=self.devcols_var),
            ttk.Checkbutton(opts, text="Record on connect", variable=self.autostart_var),
        ]
        # two rows: on a single row the checkboxes overflow the window
        for i, w in enumerate(self.lock_widgets):
            w.grid(row=i // 3, column=i % 3, sticky="w", **pad)
        self.lock_widgets.append(self.header_entry)

        self.log_btn = ttk.Button(filef, text="▶ Start recording",
                                  command=self.toggle_logging, state="disabled")
        self.log_btn.grid(row=0, column=3, rowspan=3, sticky="ns", **pad)

        # --- Monitor
        mon = ttk.LabelFrame(self, text="Serial monitor")
        mon.pack(fill="both", expand=True, **pad)
        self.text = tk.Text(mon, height=12, state="disabled", font=("Consolas", 10))
        sb = ttk.Scrollbar(mon, command=self.text.yview)
        self.text.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.text.pack(fill="both", expand=True)
        ttk.Button(mon, text="Clear", command=self.clear_monitor).pack(anchor="e", **pad)

        # --- Status bar
        self.status_var = tk.StringVar(value="Not connected")
        ttk.Label(self, textvariable=self.status_var, relief="sunken", anchor="w").pack(
            fill="x", side="bottom")

    # ------------------------------------------------------- Clipboard
    def _setup_clipboard(self):
        # Tk on Windows ignores Ctrl+C/V/X with Caps Lock on: add the upper-case bindings
        self.event_add("<<Copy>>", "<Control-C>")
        self.event_add("<<Paste>>", "<Control-V>")
        self.event_add("<<Cut>>", "<Control-X>")

        # The monitor is "disabled" (read only) and takes no focus by default:
        # without focus Ctrl+C never reaches the widget. Give it focus on click.
        self.text.bind("<Button-1>", lambda e: self.text.focus_set())

        self.ctx_menu = tk.Menu(self, tearoff=0)
        for w in (self.text, self.file_entry, self.header_entry):
            w.bind("<Button-3>", self._show_ctx_menu)
            w.bind("<Control-a>", lambda e: self._select_all(e.widget))
            w.bind("<Control-A>", lambda e: self._select_all(e.widget))

    def _is_editable(self, w):
        return str(w.cget("state")) == "normal" and w is not self.text

    def _show_ctx_menu(self, event):
        w = event.widget
        w.focus_set()
        ed = "normal" if self._is_editable(w) else "disabled"
        m = self.ctx_menu
        m.delete(0, "end")
        m.add_command(label="Cut", state=ed, command=lambda: w.event_generate("<<Cut>>"))
        m.add_command(label="Copy", command=lambda: w.event_generate("<<Copy>>"))
        m.add_command(label="Paste", state=ed, command=lambda: w.event_generate("<<Paste>>"))
        m.add_separator()
        m.add_command(label="Select all", command=lambda: self._select_all(w))
        try:
            m.tk_popup(event.x_root, event.y_root)
        finally:
            m.grab_release()

    def _select_all(self, w):
        if isinstance(w, tk.Text):
            w.tag_add("sel", "1.0", "end-1c")
        else:
            w.select_range(0, "end")
            w.icursor("end")
        return "break"

    # ---------------------------------------------------------- Serial
    def refresh_ports(self):
        ports = serial.tools.list_ports.comports()
        items = [f"{p.device} - {p.description}" for p in ports]
        self.port_cb["values"] = items
        # Prefer a port that looks like an Arduino
        pick = next((i for i in items if any(k in i.lower()
                     for k in ("arduino", "ch340", "usb serial", "cp210", "ftdi"))), None)
        if pick:
            self.port_var.set(pick)
        elif items:
            self.port_var.set(items[0])
        else:
            self.port_var.set("")

    def toggle_connection(self):
        if self.reader and self.reader.is_alive():
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        sel = self.port_var.get()
        if not sel:
            messagebox.showwarning("Port", "No port selected.")
            return
        port = sel.split(" - ")[0]
        self.device_cols = None  # the board resets: the columns will be declared again
        try:
            baud = int(self.baud_var.get())
        except (ValueError, tk.TclError):
            messagebox.showwarning("Baud", "Invalid baud rate.")
            return
        self.status_var.set(f"Opening {port}…")
        self.reader = SerialReader(port, baud, self.q)
        self.reader.start()
        self.connect_btn.config(text="Disconnect")
        self.port_cb.config(state="disabled")

    def disconnect(self):
        if self.logging:
            self.stop_logging()
        if self.reader:
            self.reader.stop()

    # --------------------------------------------------------------- CSV
    def choose_file(self):
        path = filedialog.asksaveasfilename(
            defaultextension=".csv",
            filetypes=[("CSV", "*.csv"), ("All files", "*.*")],
            initialfile=os.path.basename(self.file_var.get()))
        if path:
            self.file_var.set(path)

    def toggle_logging(self):
        if self.logging:
            self.stop_logging()
        else:
            self.start_logging()

    def start_logging(self):
        path = self.file_var.get().strip()
        if not path:
            messagebox.showwarning("File", "Choose a CSV file.")
            return
        append = self.append_var.get() and os.path.exists(path)
        if os.path.exists(path) and not append:
            if not messagebox.askyesno("File exists", f"{path}\nalready exists. Overwrite it?"):
                return
        # Freeze the options: header and rows must use the same columns
        self.log_ts = self.ts_var.get()
        self.log_el = self.el_var.get()
        self.log_devcols = self.devcols_var.get()
        if self.log_devcols and self.device_cols is None:
            header = None  # waiting for "#cols:" from the device
        else:
            header = self._make_header()

        # In append mode check that the existing header is the same
        if append and header is not None:
            try:
                with open(path, newline="", encoding="utf-8") as f:
                    old_header = next(csv.reader(f, delimiter=CSV_DELIMITER), [])
            except OSError:
                old_header = []
            if old_header != header:
                if not messagebox.askyesno(
                        "Different columns",
                        "The header of the existing file differs from the current columns:\n\n"
                        f"file:    {CSV_DELIMITER.join(old_header)}\n"
                        f"current: {CSV_DELIMITER.join(header)}\n\n"
                        "The columns would be misaligned. Continue anyway?"):
                    return

        try:
            self.csv_file = open(path, "a" if append else "w", newline="", encoding="utf-8")
        except OSError as e:
            messagebox.showerror("File error", str(e))
            return

        self.csv_writer = csv.writer(self.csv_file, delimiter=CSV_DELIMITER)
        self.header_pending = None
        if header is None:
            self.header_pending = not append  # written when "#cols:" arrives
        elif not append and header:
            self.csv_writer.writerow(header)

        # Device comments ("#..." lines) go to a text file next to the CSV
        info_path = os.path.splitext(path)[0] + "_info.txt"
        try:
            self.info_file = open(info_path, "a" if append else "w", encoding="utf-8")
        except OSError:
            self.info_file = None

        self.rows_written = 0
        self.t0 = time.monotonic()
        self.logging = True
        for w in self.lock_widgets:
            # "readonly" (not "disabled") on text fields: selecting and copying still work
            w.config(state="readonly" if isinstance(w, ttk.Entry) else "disabled")
        self.log_btn.config(text="■ Stop recording")
        self.status_var.set(f"Recording to {os.path.basename(path)}")

    def _make_header(self):
        header = []
        if self.log_ts:
            header.append("timestamp")
        if self.log_el:
            header.append("t_s")
        if self.log_devcols and self.device_cols is not None:
            header += self.device_cols
        else:
            header += [h.strip() for h in self.header_var.get().split(",") if h.strip()]
        return header

    def stop_logging(self):
        self.logging = False
        for f in (self.csv_file, self.info_file):
            if f:
                try:
                    f.close()
                except OSError:
                    pass
        self.csv_file = None
        self.info_file = None
        self.csv_writer = None
        self.header_pending = None
        for w in self.lock_widgets:
            w.config(state="normal")
        self.log_btn.config(text="▶ Start recording")
        self.status_var.set(f"Recording stopped - {self.rows_written} rows saved")

    def handle_line(self, line):
        """Dispatch a line: columns, comment or data."""
        if line.startswith(COLS_PREFIX):
            self.device_cols = [c.strip() for c in line[len(COLS_PREFIX):].split(INPUT_SEPARATOR)
                                if c.strip()]
            if self.logging and self.header_pending is not None:
                if self.header_pending:
                    self.csv_writer.writerow(self._make_header())
                self.header_pending = None
        if line.startswith(COMMENT_PREFIX):
            if self.logging and self.info_file:
                self.info_file.write(line + "\n")
                self.info_file.flush()
            return
        if self.logging:
            if self.header_pending is not None:
                # data arrived before "#cols:": use the header from the window
                if self.header_pending:
                    self.log_devcols = False
                    self.csv_writer.writerow(self._make_header())
                self.header_pending = None
            self.write_row(line)

    def write_row(self, line):
        values = [v.strip() for v in line.split(INPUT_SEPARATOR)]
        row = []
        if self.log_ts:
            row.append(datetime.now().isoformat(sep=" ", timespec="milliseconds"))
        if self.log_el:
            row.append(f"{time.monotonic() - self.t0:.3f}")
        row += values
        self.csv_writer.writerow(row)
        self.rows_written += 1
        if self.rows_written % FLUSH_EVERY == 0:
            self.csv_file.flush()
        self.status_var.set(f"Recording… {self.rows_written} rows")

    # ------------------------------------------------------------ Queue
    def process_queue(self):
        try:
            while True:
                kind, payload = self.q.get_nowait()
                if kind == "data":
                    self.append_monitor(payload)
                    try:
                        self.handle_line(payload)
                    except OSError as e:
                        self.stop_logging()
                        messagebox.showerror("Write error", str(e))
                elif kind == "status":
                    self.status_var.set(payload)
                    self.log_btn.config(state="normal")
                    if self.autostart_var.get() and not self.logging:
                        # new name on every connection, so the previous run is not overwritten
                        if not self.append_var.get():
                            folder = os.path.dirname(self.file_var.get()) or os.getcwd()
                            self.file_var.set(os.path.join(
                                folder, DEFAULT_FILENAME.format(datetime.now())))
                        self.start_logging()
                elif kind == "error":
                    self.status_var.set(payload)
                    messagebox.showerror("Error", payload)
                elif kind == "closed":
                    if self.logging:
                        self.stop_logging()
                    self.connect_btn.config(text="Connect")
                    self.port_cb.config(state="readonly")
                    self.log_btn.config(state="disabled")
                    self.status_var.set("Disconnected")
        except queue.Empty:
            pass
        self.after(50, self.process_queue)

    def append_monitor(self, line):
        self.text.config(state="normal")
        self.text.insert("end", line + "\n")
        n = int(self.text.index("end-1c").split(".")[0])
        if n > MAX_LOG_LINES:
            self.text.delete("1.0", f"{n - MAX_LOG_LINES}.0")
        self.text.see("end")
        self.text.config(state="disabled")

    def clear_monitor(self):
        self.text.config(state="normal")
        self.text.delete("1.0", "end")
        self.text.config(state="disabled")

    def on_close(self):
        self.disconnect()
        if self.csv_file:
            self.stop_logging()
        self.after(200, self.destroy)


if __name__ == "__main__":
    App().mainloop()
