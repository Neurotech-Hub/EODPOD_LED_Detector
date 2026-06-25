# Stage 6 Serial Plotter GUI

PC-side rolling plotter for `stage6_mcp33151_comparator.ino`.

## Run

From PowerShell:

```powershell
cd e:\NeurotechHub\Programming\EOD\EODPOD\serial_plotter
.\.venv\Scripts\python.exe .\stage6_serial_plotter_gui.py
```

Close Arduino Serial Monitor or Serial Plotter before connecting, because the COM port
can usually only be opened by one program at a time.

## First Use

1. Select the Arduino COM port.
2. Keep baud at `115200` unless the Arduino sketch changes.
3. Keep points at `500` for a 500-sample rolling window.
4. Optionally type a command and click **Send**, or press Enter in the command field.
   Examples: `factor 3`, `hyst 0.5`, `rate 10`, `cal`
5. Click **Connect**. Any command in the field is also sent once on connect.

The GUI ignores status lines starting with `#` and reads this CSV format:

```text
time_ms,adc_mV,baseline_mV,threshold_mV,signal_mV,comp_out,sample_us
```
