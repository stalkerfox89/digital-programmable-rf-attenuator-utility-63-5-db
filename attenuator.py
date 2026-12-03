#!/usr/bin/env python3
"""Read and control the CNC attenuator over its serial port."""

import argparse
import re
import sys
import threading
import time
from decimal import Decimal, InvalidOperation

try:
    import serial
    from serial.tools import list_ports
except ModuleNotFoundError:
    print(
        "Missing dependency. Install it with: "
        "python -m pip install -r requirements.txt",
        file=sys.stderr,
    )
    raise SystemExit(2)


LINE_ENDING = b"\r\n"
SERIAL_TIMEOUT = 1.0
READ_POLL_TIMEOUT = 0.025
RESPONSE_IDLE_TIMEOUT = 0.075
WRITE_SETTLE_DELAY = 0.15
STEP = Decimal("0.25")
MAX_ATTENUATION = Decimal("63.5")
ZERO = Decimal("0")


class ProtocolError(Exception):
    pass


class ReadbackMismatch(ProtocolError):
    def __init__(self, response: str, expected: Decimal) -> None:
        self.response = response
        self.expected = expected
        super().__init__(
            f"Device acknowledged the command but reported {response!r}; "
            f"expected ATT = {expected:.2f}."
        )


def open_serial(port: str, baud: int) -> serial.Serial:
    return serial.Serial(
        port=port,
        baudrate=baud,
        timeout=READ_POLL_TIMEOUT,
        write_timeout=SERIAL_TIMEOUT,
    )


def read_response(connection: serial.Serial) -> str:
    deadline = time.monotonic() + SERIAL_TIMEOUT
    response = bytearray()
    last_byte_at = None

    while time.monotonic() < deadline:
        waiting = connection.in_waiting
        chunk = connection.read(waiting if waiting else 1)
        now = time.monotonic()
        if chunk:
            response.extend(chunk)
            if b"\n" in chunk:
                break
            last_byte_at = now
        elif response and last_byte_at is not None:
            if now - last_byte_at >= RESPONSE_IDLE_TIMEOUT:
                break

    text = response.decode("ascii", errors="replace").strip()
    if not text:
        raise TimeoutError("The attenuator did not respond before the timeout.")
    return text


def send_command(connection: serial.Serial, command: str) -> str:
    connection.reset_input_buffer()
    connection.write(command.encode("ascii") + LINE_ENDING)
    connection.flush()
    return read_response(connection)


def parse_readback(response: str) -> Decimal:
    match = re.fullmatch(
        r"ATT\s*=\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+))",
        response,
        re.IGNORECASE,
    )
    if match is None:
        raise ProtocolError(f"Unexpected READ response: {response!r}")
    return Decimal(match.group(1))


def read_attenuation(port: str, baud: int) -> str:
    with open_serial(port, baud) as connection:
        return send_command(connection, "READ")


def format_set_command(value: Decimal) -> str:
    return f"att-{abs(value):06.2f}"


def write_device_value(
    connection: serial.Serial, value: Decimal
) -> tuple[str, str]:
    command = format_set_command(value)
    acknowledgement = send_command(connection, command)
    if acknowledgement.casefold() != "attok":
        raise ProtocolError(
            f"Unexpected response to {command!r}: {acknowledgement!r}"
        )

    time.sleep(WRITE_SETTLE_DELAY)
    response = send_command(connection, "READ")
    actual_value = parse_readback(response)
    if actual_value != value:
        raise ReadbackMismatch(response, value)
    return acknowledgement, response


def step_device_value(
    connection: serial.Serial, increase_magnitude: bool
) -> tuple[bool, str]:
    current_response = send_command(connection, "READ")
    current = parse_readback(current_response)
    if current > ZERO or current < -MAX_ATTENUATION:
        raise ProtocolError(
            f"Current value {current:.2f} is outside 0 to -{MAX_ATTENUATION:.2f} dB."
        )

    target = current - STEP if increase_magnitude else current + STEP
    if increase_magnitude:
        target = max(-MAX_ATTENUATION, target)
    else:
        target = min(ZERO, target)
    if target == current:
        return False, current_response

    _, response = write_device_value(connection, target)
    return True, response


def set_attenuation(port: str, baud: int, magnitude: Decimal) -> tuple[str, str]:
    target = -abs(magnitude)
    with open_serial(port, baud) as connection:
        return write_device_value(connection, target)


def step_attenuation(
    port: str, baud: int, increase_magnitude: bool
) -> tuple[bool, str]:
    with open_serial(port, baud) as connection:
        return step_device_value(connection, increase_magnitude)


class SerialSession:
    def __init__(self) -> None:
        self._connection: serial.Serial | None = None
        self._port: str | None = None
        self._baud: int | None = None
        self._lock = threading.RLock()

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._connection is not None and self._connection.is_open

    def connect(self, port: str, baud: int) -> None:
        with self._lock:
            if (
                self._connection is not None
                and self._connection.is_open
                and self._port == port
                and self._baud == baud
            ):
                return
            self._close_locked()
            self._connection = open_serial(port, baud)
            self._port = port
            self._baud = baud

    def disconnect(self) -> None:
        with self._lock:
            self._close_locked()

    def read(self) -> str:
        with self._lock:
            return send_command(self._require_connection(), "READ")

    def set(self, magnitude: Decimal) -> tuple[str, str]:
        with self._lock:
            return write_device_value(
                self._require_connection(), -abs(magnitude)
            )

    def step(self, increase_magnitude: bool) -> tuple[bool, str]:
        with self._lock:
            return step_device_value(
                self._require_connection(), increase_magnitude
            )

    def _require_connection(self) -> serial.Serial:
        if self._connection is None or not self._connection.is_open:
            raise OSError("Not connected to a serial port.")
        return self._connection

    def _close_locked(self) -> None:
        connection = self._connection
        self._connection = None
        self._port = None
        self._baud = None
        if connection is not None and connection.is_open:
            connection.close()


def parse_value(text: str) -> Decimal:
    try:
        value = Decimal(text.strip().replace(",", "."))
    except InvalidOperation as error:
        raise argparse.ArgumentTypeError("value must be a decimal number") from error

    if not value.is_finite():
        raise argparse.ArgumentTypeError("value must be finite")
    if abs(value) > MAX_ATTENUATION:
        raise argparse.ArgumentTypeError("value must be between 0 and 63.5 dB")
    if value * 4 != (value * 4).to_integral_value():
        raise argparse.ArgumentTypeError("value must use 0.25 dB steps")
    return value


def parse_baud(text: str) -> int:
    try:
        baud = int(text)
    except ValueError as error:
        raise argparse.ArgumentTypeError(
            "baud rate must be a positive integer"
        ) from error
    if baud <= 0:
        raise argparse.ArgumentTypeError("baud rate must be a positive integer")
    return baud


def create_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Read or set attenuation on a CNC attenuator module."
    )
    commands = parser.add_subparsers(dest="action")

    commands.add_parser("gui", help="open the graphical interface")
    commands.add_parser("ports", help="list available serial ports")

    read_parser = commands.add_parser("read", help="read the current attenuation")
    read_parser.add_argument("--port", required=True, help="serial port, for example COM37")
    read_parser.add_argument(
        "--baud",
        type=parse_baud,
        default=9600,
        help="baud rate for TTL serial (default: 9600)",
    )

    set_parser = commands.add_parser("set", help="set attenuation magnitude in dB")
    set_parser.add_argument("value", type=parse_value, help="magnitude from 0 to 63.5 dB")
    set_parser.add_argument("--port", required=True, help="serial port, for example COM37")
    set_parser.add_argument(
        "--baud",
        type=parse_baud,
        default=9600,
        help="baud rate for TTL serial (default: 9600)",
    )
    return parser


def run_gui() -> None:
    import tkinter as tk
    from tkinter import messagebox, ttk

    root = tk.Tk()
    root.title("CNC Attenuator")
    root.resizable(False, False)

    frame = ttk.Frame(root, padding=16)
    frame.grid(row=0, column=0, sticky="nsew")
    frame.columnconfigure(1, weight=1)

    session = SerialSession()
    selected_port = tk.StringVar()
    baud_value = tk.StringVar(value="9600")
    attenuation_value = tk.StringVar()
    current_value = tk.StringVar(value="Текущее значение: не считано")
    connection_value = tk.StringVar(value="Соединение не установлено.")
    status_value = tk.StringVar(value="Выберите COM-порт и нажмите «Подключить».")
    port_choices: dict[str, str] = {}
    busy = False

    ttk.Label(frame, text="COM-порт:").grid(
        row=0, column=0, sticky="w", padx=(0, 8), pady=4
    )
    port_box = ttk.Combobox(
        frame, textvariable=selected_port, state="readonly", width=42
    )
    port_box.grid(row=0, column=1, sticky="ew", pady=4)

    def refresh_ports() -> None:
        ports = list(list_ports.comports())
        previous_port = port_choices.get(selected_port.get())
        port_choices.clear()
        for port in ports:
            port_choices[f"{port.device} — {port.description}"] = port.device
        port_box["values"] = list(port_choices)

        preferred = next(
            (label for label, device in port_choices.items() if device == previous_port),
            None,
        )
        if preferred is None:
            preferred = next(
                (
                    label
                    for label in port_choices
                    if "stmicroelectronics" in label.casefold()
                    or "stm32" in label.casefold()
                ),
                next(iter(port_choices), ""),
            )
        selected_port.set(preferred)
        if not port_choices:
            status_value.set("COM-порты не найдены. Проверьте подключение устройства.")

    refresh_button = ttk.Button(frame, text="Обновить список", command=refresh_ports)
    refresh_button.grid(row=0, column=2, padx=(8, 0), pady=4)

    ttk.Label(frame, text="Скорость (TTL):").grid(
        row=1, column=0, sticky="w", padx=(0, 8), pady=4
    )
    baud_entry = ttk.Entry(frame, textvariable=baud_value, width=12)
    baud_entry.grid(row=1, column=1, sticky="w", pady=4)
    connect_button = ttk.Button(frame, text="Подключить")
    connect_button.grid(row=1, column=2, padx=(8, 4), pady=4)
    disconnect_button = ttk.Button(frame, text="Отключить")
    disconnect_button.grid(row=1, column=3, padx=(4, 0), pady=4)
    ttk.Label(frame, textvariable=connection_value).grid(
        row=2, column=0, columnspan=4, sticky="w", pady=(2, 0)
    )
    ttk.Label(
        frame, text="USB CDC: скорость не важна; TTL: обычно 9600 бод."
    ).grid(row=3, column=0, columnspan=4, sticky="w", pady=(0, 8))

    ttk.Separator(frame).grid(
        row=4, column=0, columnspan=4, sticky="ew", pady=8
    )
    ttk.Label(
        frame, textvariable=current_value, font=("Segoe UI", 11, "bold")
    ).grid(row=5, column=0, columnspan=4, sticky="w", pady=4)
    read_button = ttk.Button(frame, text="Прочитать", width=16)
    read_button.grid(row=6, column=0, sticky="w", pady=8)

    ttk.Label(frame, text="Ослабление, dB (модуль):").grid(
        row=7, column=0, sticky="w", padx=(0, 8), pady=4
    )
    value_entry = ttk.Entry(frame, textvariable=attenuation_value, width=18)
    value_entry.grid(row=7, column=1, sticky="w", pady=4)
    set_button = ttk.Button(frame, text="Установить")
    set_button.grid(row=8, column=0, sticky="w", pady=8)
    ttk.Label(
        frame, text="0..63.5 dB, шаг 0.25; разделитель: точка или запятая."
    ).grid(row=8, column=1, columnspan=3, sticky="w", padx=(0, 4), pady=8)

    plus_button = ttk.Button(frame, text="+", width=8)
    minus_button = ttk.Button(frame, text="-", width=8)
    plus_button.grid(row=9, column=0, sticky="w", pady=4)
    minus_button.grid(row=9, column=1, sticky="w", pady=4)
    ttk.Label(frame, text="Пределы: 0..-63.50 dB").grid(
        row=9, column=2, columnspan=2, sticky="w", padx=(8, 0), pady=4
    )

    ttk.Separator(frame).grid(
        row=10, column=0, columnspan=4, sticky="ew", pady=8
    )
    ttk.Label(frame, textvariable=status_value, wraplength=560).grid(
        row=11, column=0, columnspan=4, sticky="w", pady=(2, 0)
    )

    def update_controls() -> None:
        connected = session.connected
        action_state = "normal" if connected and not busy else "disabled"
        idle_state = "normal" if not connected and not busy else "disabled"
        for button in (read_button, set_button, plus_button, minus_button):
            button.configure(state=action_state)
        refresh_button.configure(state=idle_state)
        connect_button.configure(state=idle_state)
        disconnect_button.configure(
            state="normal" if connected and not busy else "disabled"
        )
        port_box.configure(state="readonly" if not connected and not busy else "disabled")
        baud_entry.configure(state=idle_state)
        value_entry.configure(state=action_state)

    def set_busy(is_busy: bool) -> None:
        nonlocal busy
        busy = is_busy
        update_controls()

    def finish_error(error: Exception) -> None:
        set_busy(False)
        if not session.connected:
            connection_value.set("Соединение не установлено.")
        if isinstance(error, ReadbackMismatch):
            current_value.set(f"Текущее значение: {error.response}")
        status_value.set(f"Ошибка: {error}")

    def finish_success(result, on_success) -> None:
        set_busy(False)
        on_success(result)

    def run_operation(operation, on_success) -> None:
        set_busy(True)
        status_value.set("Связь с устройством...")

        def worker() -> None:
            try:
                result = operation()
            except (OSError, TimeoutError, ProtocolError) as error:
                if isinstance(error, (OSError, TimeoutError)):
                    try:
                        session.disconnect()
                    except OSError as close_error:
                        error = OSError(
                            f"{error}; не удалось закрыть COM-порт: {close_error}"
                        )
                root.after(0, lambda error=error: finish_error(error))
            else:
                root.after(0, lambda result=result: finish_success(result, on_success))

        threading.Thread(target=worker, daemon=True).start()

    def connection_settings() -> tuple[str, int] | None:
        port = port_choices.get(selected_port.get())
        if not port:
            status_value.set("Выберите COM-порт.")
            return None
        try:
            baud = parse_baud(baud_value.get())
        except argparse.ArgumentTypeError as error:
            status_value.set(f"Ошибка: {error}")
            return None
        return port, baud

    def connect_clicked() -> None:
        settings = connection_settings()
        if settings is None:
            return
        port, baud = settings

        def show_connected(_: None) -> None:
            connection_value.set(
                f"Подключено к {port}; COM-порт удерживается открытым."
            )
            status_value.set("Соединение установлено.")

        run_operation(lambda: session.connect(port, baud), show_connected)

    def disconnect_clicked() -> None:
        def show_disconnected(_: None) -> None:
            connection_value.set("Соединение не установлено.")
            status_value.set("COM-порт освобождён.")

        run_operation(session.disconnect, show_disconnected)

    def read_clicked() -> None:
        def show_readback(response: str) -> None:
            current_value.set(f"Текущее значение: {response}")
            status_value.set("Чтение выполнено.")

        run_operation(session.read, show_readback)

    def set_clicked() -> None:
        try:
            magnitude = parse_value(attenuation_value.get())
        except argparse.ArgumentTypeError as error:
            status_value.set(f"Ошибка: {error}")
            return

        def show_set_result(result: tuple[str, str]) -> None:
            acknowledgement, response = result
            current_value.set(f"Текущее значение: {response}")
            status_value.set(f"Установка подтверждена: {acknowledgement}.")

        run_operation(lambda: session.set(magnitude), show_set_result)

    def step_clicked(increase_magnitude: bool) -> None:
        def show_step_result(result: tuple[bool, str]) -> None:
            changed, response = result
            current_value.set(f"Текущее значение: {response}")
            if changed:
                direction = "увеличено" if increase_magnitude else "уменьшено"
                status_value.set(f"Ослабление {direction} на 0.25 dB.")
            else:
                boundary = "-63.50 dB" if increase_magnitude else "0 dB"
                status_value.set(f"Достигнута граница {boundary}.")

        run_operation(
            lambda: session.step(increase_magnitude),
            show_step_result,
        )

    connect_button.configure(command=connect_clicked)
    disconnect_button.configure(command=disconnect_clicked)
    read_button.configure(command=read_clicked)
    set_button.configure(command=set_clicked)
    plus_button.configure(command=lambda: step_clicked(True))
    minus_button.configure(command=lambda: step_clicked(False))

    def close_window() -> None:
        if busy:
            status_value.set("Дождитесь завершения обмена с устройством.")
            return
        try:
            session.disconnect()
        except OSError as error:
            messagebox.showerror("Ошибка отключения", str(error))
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", close_window)
    refresh_ports()
    update_controls()
    root.mainloop()


def main() -> int:
    parser = create_parser()
    args = parser.parse_args()

    if args.action is None or args.action == "gui":
        run_gui()
        return 0

    if args.action == "ports":
        ports = list(list_ports.comports())
        if not ports:
            print("No serial ports found.")
            return 0
        for port in ports:
            print(f"{port.device}: {port.description}")
        return 0

    try:
        if args.action == "read":
            print(read_attenuation(args.port, args.baud))
        else:
            acknowledgement, response = set_attenuation(
                args.port, args.baud, args.value
            )
            print(acknowledgement)
            print(response)
        return 0
    except (OSError, TimeoutError, ProtocolError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
