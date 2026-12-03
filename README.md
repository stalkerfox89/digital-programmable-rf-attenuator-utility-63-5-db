# Digital Programmable RF Attenuator Utility -63.5 dB

Windows utility for reading and setting attenuation on the 2025 CNC programmable RF attenuator module.

## Module specifications

- Frequency range: 9 kHz–8 GHz
- Attenuation range: 0 to -63.5 dB
- Minimum attenuation step: 0.25 dB

![CNC programmable RF attenuator module, 9 kHz–8 GHz](attenuator-module.png)

## Application interface

![CNC Attenuator utility interface](attenuator-interface.png)

## Setup

```powershell
python -m pip install -r requirements.txt
```

## Graphical interface

Run without arguments or specify `gui`:

```powershell
python attenuator.py
python attenuator.py gui
```

Select the module's COM port and click **Подключить**. The application keeps that COM connection open while connected; use **Отключить** or close the window to release it. Click **Прочитать** to query the current value, or enter an attenuation magnitude and click **Установить**. The input range is 0 to 63.5 dB, in 0.25 dB steps; either a dot or comma is accepted. The module reports `ATT` as a negative value.

The `+` button increases attenuation by 0.25 dB (for example, `-20.00` to `-20.25`); the `-` button decreases it by 0.25 dB toward zero. Both buttons read the current value first and update the displayed value after the operation.

Set commands use the protocol's fixed-width `att-xxx.xx` field; for example, input `12` is sent as `att-012.00` and read back as `ATT = -12.00`.

USB CDC does not require a baud rate; TTL serial normally uses 9600 baud.

## Standalone Windows executable

Install the build dependency and create a single-file GUI executable:

```powershell
python -m pip install pyinstaller
python -m PyInstaller --onefile --windowed --name CNC-Attenuator --distpath dist --workpath build --specpath build attenuator.py
```

The prebuilt executable is provided as `CNC-Attenuator.exe` in the repository root; locally built files are written to `dist\CNC-Attenuator.exe`. It opens the graphical interface without a console window or batch file. The COM port remains open until disconnected or the application exits.

## Command line

```powershell
python attenuator.py ports
python attenuator.py read --port COM37
python attenuator.py set 12 --port COM37
```

For TTL serial, pass the baud rate explicitly with `--baud`, for example `--baud 9600`.
